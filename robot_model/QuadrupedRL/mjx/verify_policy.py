#!/usr/bin/env python3
"""Automated behavioral verification for trained JaQ RL policies.

Runs headless test scenarios and outputs LLM-parseable pass/fail results.

Usage:
    python -m mjx.verify_policy --checkpoint checkpoints_mjx/run/final_model --env direct
"""
import argparse
import sys
from dataclasses import dataclass, field
from typing import List, Tuple

import jax
import jax.numpy as jnp
import numpy as np
from brax.io import model as brax_model

from mjx.jaq_direct_env import JaqDirectEnv, _quat_to_rpy
from mjx.policy_utils import make_policy

sys.stdout.reconfigure(line_buffering=True)


@dataclass
class Criterion:
    name: str
    op: str  # ">" or "<" or "="
    threshold: float
    value: float = 0.0

    @property
    def passed(self) -> bool:
        if self.op == ">":
            return self.value > self.threshold
        elif self.op == "<":
            return self.value < self.threshold
        elif self.op == "=":
            return self.value == self.threshold
        return False

    def format(self) -> str:
        tag = "PASS" if self.passed else "FAIL"
        return f"  [{tag}] {self.name}: {self.value:.3f} {self.op} {self.threshold}"


@dataclass
class TestScenario:
    name: str
    cmd: Tuple[float, float, float]
    criteria_builders: list  # callables that take metrics dict and return Criterion list
    results: dict = field(default_factory=dict)

    @property
    def passed(self) -> bool:
        return all(c.passed for c in self.results.get("criteria", []))


def build_scenarios() -> List[TestScenario]:
    return [
        TestScenario(
            name="walk_forward",
            cmd=(0.4, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("forward_progress", ">", 3.0, m["avg_final_x"]),
                lambda m: Criterion("straightness", "<", 0.5, abs(m["avg_final_y"])),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="walk_backward",
            cmd=(-0.25, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("backward_progress", "<", -1.5, m["avg_final_x"]),
                lambda m: Criterion("straightness", "<", 0.5, abs(m["avg_final_y"])),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="turn_left_in_place",
            cmd=(0.0, 0.0, 0.4),
            criteria_builders=[
                lambda m: Criterion("yaw_change", ">", 1.5, m["avg_yaw_change"]),
                lambda m: Criterion("stay_in_place", "<", 1.0, m["avg_displacement"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="turn_right_in_place",
            cmd=(0.0, 0.0, -0.4),
            criteria_builders=[
                lambda m: Criterion("yaw_change", "<", -1.5, m["avg_yaw_change"]),
                lambda m: Criterion("stay_in_place", "<", 1.0, m["avg_displacement"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        # Circular arc tests: forward/backward + turn → RC-car style circle ~0.5m radius
        # radius = |vx| / |yaw_rate| = 0.25 / 0.5 = 0.5m
        TestScenario(
            name="circle_forward_left",
            cmd=(0.25, 0.0, 0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", ">", 2 * np.pi, m["avg_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", 0.25, m["avg_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", 1.0, m["avg_turn_radius"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="circle_forward_right",
            cmd=(0.25, 0.0, -0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", "<", -2 * np.pi, m["avg_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", 0.25, m["avg_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", 1.0, m["avg_turn_radius"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="circle_backward_left",
            cmd=(-0.25, 0.0, 0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", ">", 2 * np.pi, m["avg_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", 0.25, m["avg_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", 1.0, m["avg_turn_radius"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="circle_backward_right",
            cmd=(-0.25, 0.0, -0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", "<", -2 * np.pi, m["avg_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", 0.25, m["avg_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", 1.0, m["avg_turn_radius"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="stand_still",
            cmd=(0.0, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("minimal_drift", "<", 0.15, m["avg_displacement"]),
                lambda m: Criterion("stability", "<", 0.05, m["avg_pos_std"]),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
        TestScenario(
            name="walk_fast",
            cmd=(0.5, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("fast_forward", ">", 4.0, m["avg_final_x"]),
                lambda m: Criterion("straightness", "<", 0.8, abs(m["avg_final_y"])),
                lambda m: Criterion("survival", "=", 1000, m["avg_survival"]),
            ],
        ),
    ]


def run_episode(env, jit_reset, jit_step, jit_inference, cmd_array, rng, max_steps=1000):
    """Run a single episode with a fixed command, recording trajectory."""
    state = jit_reset(rng)
    # Set command before first step
    state = state.replace(
        info={**state.info, "cmd": cmd_array, "cmd_time": jnp.array(1e10)}
    )

    init_pos = np.array(state.pipeline_state.q[:3])
    init_yaw = float(_quat_to_rpy(state.pipeline_state.q[3:7])[2])

    xs, ys, zs = [float(init_pos[0])], [float(init_pos[1])], [float(init_pos[2])]
    yaws = [init_yaw]
    steps = 0

    for _ in range(max_steps):
        rng, act_rng = jax.random.split(rng)
        action, _ = jit_inference(state.obs, act_rng)
        state = jit_step(state, action)
        state = state.replace(
            info={**state.info, "cmd": cmd_array, "cmd_time": jnp.array(1e10)}
        )
        steps += 1

        pos = state.pipeline_state.q[:3]
        yaw = float(_quat_to_rpy(state.pipeline_state.q[3:7])[2])
        xs.append(float(pos[0]))
        ys.append(float(pos[1]))
        zs.append(float(pos[2]))
        yaws.append(yaw)

        if float(state.done) > 0.5:
            break

    final_x = xs[-1]
    final_y = ys[-1]
    displacement = np.sqrt((final_x - xs[0]) ** 2 + (final_y - ys[0]) ** 2)

    yaw_arr = np.array(yaws)
    yaw_unwrapped = np.unwrap(yaw_arr)
    yaw_change = yaw_unwrapped[-1] - yaw_unwrapped[0]

    xs_arr, ys_arr = np.array(xs), np.array(ys)
    dx = np.diff(xs_arr)
    dy = np.diff(ys_arr)
    path_length = float(np.sum(np.sqrt(dx**2 + dy**2)))

    turn_radius = path_length / abs(yaw_change) if abs(yaw_change) > 0.1 else float('inf')

    tail = min(500, len(xs))
    pos_xy_tail = np.column_stack([xs[-tail:], ys[-tail:]])
    pos_std = float(np.std(pos_xy_tail))

    return {
        "final_x": final_x,
        "final_y": final_y,
        "displacement": displacement,
        "yaw_change": yaw_change,
        "path_length": path_length,
        "turn_radius": turn_radius,
        "survival": steps,
        "pos_std": pos_std,
    }


def run_test(scenario, env, jit_reset, jit_step, jit_inference, episodes, base_seed):
    """Run a test scenario over multiple episodes and compute averaged metrics."""
    cmd_array = jnp.array(scenario.cmd)
    ep_metrics = []

    for ep in range(episodes):
        rng = jax.random.PRNGKey(base_seed + ep)
        metrics = run_episode(env, jit_reset, jit_step, jit_inference, cmd_array, rng)
        ep_metrics.append(metrics)

    # Average across episodes
    avg = {}
    for key in ep_metrics[0]:
        vals = [m[key] for m in ep_metrics]
        avg[f"avg_{key}"] = float(np.mean(vals))

    # Build criteria from averaged metrics
    criteria = [builder(avg) for builder in scenario.criteria_builders]
    scenario.results = {"metrics": avg, "criteria": criteria}
    return scenario


def main():
    parser = argparse.ArgumentParser(description="JaQ Policy Behavioral Verification")
    parser.add_argument("--checkpoint", type=str, required=True, help="Path to model checkpoint")
    parser.add_argument("--env", type=str, default="direct", choices=["direct"],
                        help="Environment type (default: direct)")
    parser.add_argument("--episodes", type=int, default=3, help="Episodes per test (default: 3)")
    parser.add_argument("--seed", type=int, default=42, help="Base random seed (default: 42)")
    parser.add_argument("--normalize-observations", action="store_true",
                        help="Use observation normalization (must match training)")
    parser.add_argument("--terrain", type=str, default="flat",
                        choices=["flat", "wave", "perlin"],
                        help="Terrain type (default: flat)")
    parser.add_argument("--terrain-scale", type=float, default=0.03,
                        help="Max terrain height in meters (default: 0.03)")
    args = parser.parse_args()

    print("=== JaQ Policy Verification ===", flush=True)
    print(f"Checkpoint: {args.checkpoint}", flush=True)
    print(f"Env: {args.env}  Episodes/test: {args.episodes}  Seed: {args.seed}", flush=True)
    if args.terrain != 'flat':
        print(f"Terrain: {args.terrain}  Scale: {args.terrain_scale}m", flush=True)
    print(flush=True)

    env = JaqDirectEnv(
        terrain=args.terrain,
        terrain_scale=args.terrain_scale,
    )
    params = brax_model.load_params(args.checkpoint)
    inference_fn = make_policy(env, params, env_type=args.env,
                               normalize_observations=args.normalize_observations)
    jit_inference = jax.jit(inference_fn)
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    scenarios = build_scenarios()
    passed_count = 0

    for scenario in scenarios:
        print(f"TEST {scenario.name} cmd=({scenario.cmd[0]:.2f}, {scenario.cmd[1]:.2f}, {scenario.cmd[2]:.2f})", flush=True)

        run_test(scenario, env, jit_reset, jit_step, jit_inference, args.episodes, args.seed)

        avg = scenario.results["metrics"]
        print(f"  avg_final_x={avg['avg_final_x']:.3f} avg_final_y={avg['avg_final_y']:.3f} "
              f"avg_displacement={avg['avg_displacement']:.3f} avg_yaw_change={avg['avg_yaw_change']:.3f} "
              f"avg_path_length={avg['avg_path_length']:.3f} avg_turn_radius={avg['avg_turn_radius']:.3f} "
              f"avg_survival={avg['avg_survival']:.0f} avg_pos_std={avg['avg_pos_std']:.4f}", flush=True)

        for criterion in scenario.results["criteria"]:
            print(criterion.format(), flush=True)

        if scenario.passed:
            passed_count += 1
            print(f"  => PASS", flush=True)
        else:
            print(f"  => FAIL", flush=True)
        print(flush=True)

    total = len(scenarios)
    print(f"SUMMARY: {passed_count}/{total} tests passed", flush=True)
    for scenario in scenarios:
        tag = "PASS" if scenario.passed else "FAIL"
        print(f"  {scenario.name}: {tag}", flush=True)
    print(flush=True)

    verdict = "PASS" if passed_count == total else "FAIL"
    print(f"VERDICT: {verdict}", flush=True)

    sys.exit(0 if verdict == "PASS" else 1)


if __name__ == "__main__":
    main()
