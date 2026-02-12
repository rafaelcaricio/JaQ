#!/usr/bin/env python3
"""Automated behavioral verification for trained JaQ RL policies.

Runs headless test scenarios and outputs LLM-parseable pass/fail results.

Usage:
    python -m mjx.verify_policy --checkpoint checkpoints_mjx/run/final_model --env direct
    python -m mjx.verify_policy --policy-source rust-cli --env direct
"""
import argparse
import json
import os
import shlex
import subprocess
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


class RustPolicyClient:
    """Persistent stdin/stdout bridge to an external Rust policy process."""

    def __init__(self, cmd):
        self._cmd = cmd
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )

    def close(self):
        if self._proc is None:
            return
        if self._proc.poll() is None:
            self._proc.terminate()
            try:
                self._proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=2.0)
        self._proc = None

    def _request(self, payload):
        if self._proc is None:
            raise RuntimeError("Rust policy process not running")
        if self._proc.poll() is not None:
            stderr = self._proc.stderr.read() if self._proc.stderr else ""
            raise RuntimeError(
                f"Rust policy process exited with code {self._proc.returncode}: {stderr}"
            )
        if self._proc.stdin is None or self._proc.stdout is None:
            raise RuntimeError("Rust policy process pipes are unavailable")

        self._proc.stdin.write(json.dumps(payload) + "\n")
        self._proc.stdin.flush()
        line = self._proc.stdout.readline()
        if not line:
            stderr = self._proc.stderr.read() if self._proc.stderr else ""
            raise RuntimeError(f"No response from Rust policy process: {stderr}")
        response = json.loads(line)
        if "error" in response:
            raise RuntimeError(f"Rust policy error: {response['error']}")
        return response

    def reset(self, cmd):
        self._request({
            "type": "reset",
            "cmd": np.asarray(cmd, dtype=np.float64).tolist(),
        })

    def act(self, obs_state, cmd, step):
        response = self._request({
            "type": "act",
            "cmd": np.asarray(cmd, dtype=np.float64).tolist(),
            "obs": np.asarray(obs_state, dtype=np.float64).tolist(),
            "step": int(step),
        })
        action = np.asarray(response.get("action", []), dtype=np.float32)
        if action.shape != (12,):
            raise RuntimeError(f"Rust policy returned invalid action shape: {action.shape}")
        if not np.all(np.isfinite(action)):
            raise RuntimeError("Rust policy returned non-finite action")
        return action


def _default_rust_cmd():
    base_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    manifest = os.path.join(base_dir, "rust_analytic_policy", "Cargo.toml")
    return [
        "cargo",
        "run",
        "--quiet",
        "--release",
        "--manifest-path",
        manifest,
    ]


@dataclass
class Criterion:
    name: str
    op: str  # ">", "<", ">=", "<=", "="
    threshold: float
    value: float = 0.0

    @property
    def passed(self) -> bool:
        if np.isnan(self.value):
            return False
        if self.op == ">":
            return self.value > self.threshold
        elif self.op == "<":
            return self.value < self.threshold
        elif self.op == ">=":
            return self.value >= self.threshold
        elif self.op == "<=":
            return self.value <= self.threshold
        elif self.op == "=":
            return np.isclose(self.value, self.threshold)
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


def build_scenarios(
    min_survival_steps: int,
    circle_radius_min: float,
    circle_radius_max: float,
    stand_stability_threshold: float,
    walk_max_cross_track_rms: float,
    walk_max_abs_yaw_change: float,
    walk_min_path_efficiency: float,
    moving_min_leg_clearance_p95: float,
    moving_min_leg_peak_clearance: float,
    moving_min_leg_air_ratio: float,
    moving_min_leg_air_time: float,
    moving_min_leg_swing_arc_ratio: float,
    turn_min_abs_yaw_rate_mean: float,
    turn_max_wrong_dir_ratio: float,
    turn_max_yaw_rate_std: float,
    turn_max_yaw_acc_rms: float,
    turn_max_action_jerk: float,
    turn_max_yaw_rate_rmse: float,
    circle_max_wrong_dir_ratio: float,
    circle_max_yaw_rate_std: float,
    circle_max_yaw_acc_rms: float,
    circle_max_action_jerk: float,
    circle_max_yaw_rate_rmse: float,
) -> List[TestScenario]:
    def walk_straight_builders():
        return [
            lambda m: Criterion(
                "cross_track_rms",
                "<",
                walk_max_cross_track_rms,
                m["p90_cross_track_rms"],
            ),
            lambda m: Criterion(
                "yaw_drift_abs",
                "<",
                walk_max_abs_yaw_change,
                m["p90_abs_yaw_change"],
            ),
            lambda m: Criterion(
                "path_efficiency",
                ">",
                walk_min_path_efficiency,
                m["p10_path_efficiency"],
            ),
        ]

    def moving_leg_builders():
        return [
            lambda m: Criterion(
                "leg_clearance_p95",
                ">",
                moving_min_leg_clearance_p95,
                m["p10_mean_leg_clearance_p95"],
            ),
            lambda m: Criterion(
                "leg_peak_clearance",
                ">",
                moving_min_leg_peak_clearance,
                m["p10_mean_leg_peak_clearance"],
            ),
            lambda m: Criterion(
                "leg_air_ratio",
                ">",
                moving_min_leg_air_ratio,
                m["p10_min_leg_air_ratio"],
            ),
            lambda m: Criterion(
                "leg_air_time",
                ">",
                moving_min_leg_air_time,
                m["p10_min_leg_air_time_mean"],
            ),
            lambda m: Criterion(
                "leg_swing_arc_ratio",
                ">",
                moving_min_leg_swing_arc_ratio,
                m["p10_min_leg_swing_arc_ratio"],
            ),
        ]

    def turn_smooth_builders():
        return [
            lambda m: Criterion(
                "wrong_dir_ratio",
                "<",
                turn_max_wrong_dir_ratio,
                m["p90_yaw_wrong_dir_ratio"],
            ),
            lambda m: Criterion(
                "yaw_rate_std",
                "<",
                turn_max_yaw_rate_std,
                m["p90_yaw_rate_std"],
            ),
            lambda m: Criterion(
                "yaw_acc_rms",
                "<",
                turn_max_yaw_acc_rms,
                m["p90_yaw_acc_rms"],
            ),
            lambda m: Criterion(
                "action_jerk",
                "<",
                turn_max_action_jerk,
                m["p90_action_jerk_mean"],
            ),
            lambda m: Criterion(
                "yaw_rate_rmse",
                "<",
                turn_max_yaw_rate_rmse,
                m["p90_yaw_rate_rmse"],
            ),
        ]

    def circle_smooth_builders():
        return [
            lambda m: Criterion(
                "wrong_dir_ratio",
                "<",
                circle_max_wrong_dir_ratio,
                m["p90_yaw_wrong_dir_ratio"],
            ),
            lambda m: Criterion(
                "yaw_rate_std",
                "<",
                circle_max_yaw_rate_std,
                m["p90_yaw_rate_std"],
            ),
            lambda m: Criterion(
                "yaw_acc_rms",
                "<",
                circle_max_yaw_acc_rms,
                m["p90_yaw_acc_rms"],
            ),
            lambda m: Criterion(
                "action_jerk",
                "<",
                circle_max_action_jerk,
                m["p90_action_jerk_mean"],
            ),
            lambda m: Criterion(
                "yaw_rate_rmse",
                "<",
                circle_max_yaw_rate_rmse,
                m["p90_yaw_rate_rmse"],
            ),
        ]

    return [
        TestScenario(
            name="walk_forward",
            cmd=(0.4, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("forward_progress", ">", 3.0, m["p10_final_x"]),
                lambda m: Criterion("straightness", "<", 0.5, m["p90_final_y_abs"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *walk_straight_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="walk_backward",
            cmd=(-0.25, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("backward_progress", "<", -1.5, m["p90_final_x"]),
                lambda m: Criterion("straightness", "<", 0.5, m["p90_final_y_abs"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *walk_straight_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="turn_left_in_place",
            cmd=(0.0, 0.0, 0.4),
            criteria_builders=[
                lambda m: Criterion("yaw_change", ">", 1.5, m["p10_yaw_change"]),
                lambda m: Criterion("yaw_rate_mean", ">", turn_min_abs_yaw_rate_mean, m["p10_yaw_rate_mean"]),
                lambda m: Criterion("stay_in_place", "<", 1.0, m["p90_displacement"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *turn_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="turn_right_in_place",
            cmd=(0.0, 0.0, -0.4),
            criteria_builders=[
                lambda m: Criterion("yaw_change", "<", -1.5, m["p90_yaw_change"]),
                lambda m: Criterion("yaw_rate_mean", "<", -turn_min_abs_yaw_rate_mean, m["p90_yaw_rate_mean"]),
                lambda m: Criterion("stay_in_place", "<", 1.0, m["p90_displacement"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *turn_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        # Circular arc tests: forward/backward + turn → RC-car style circle ~0.5m radius
        # radius = |vx| / |yaw_rate| = 0.25 / 0.5 = 0.5m
        TestScenario(
            name="circle_forward_left",
            cmd=(0.25, 0.0, 0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", ">", 2 * np.pi, m["p10_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", circle_radius_min, m["p10_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", circle_radius_max, m["p90_turn_radius"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *circle_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="circle_forward_right",
            cmd=(0.25, 0.0, -0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", "<", -2 * np.pi, m["p90_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", circle_radius_min, m["p10_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", circle_radius_max, m["p90_turn_radius"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *circle_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="circle_backward_left",
            cmd=(-0.25, 0.0, 0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", ">", 2 * np.pi, m["p10_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", circle_radius_min, m["p10_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", circle_radius_max, m["p90_turn_radius"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *circle_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="circle_backward_right",
            cmd=(-0.25, 0.0, -0.5),
            criteria_builders=[
                lambda m: Criterion("full_revolution", "<", -2 * np.pi, m["p90_yaw_change"]),
                lambda m: Criterion("radius_lower", ">", circle_radius_min, m["p10_turn_radius"]),
                lambda m: Criterion("radius_upper", "<", circle_radius_max, m["p90_turn_radius"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *circle_smooth_builders(),
                *moving_leg_builders(),
            ],
        ),
        TestScenario(
            name="stand_still",
            cmd=(0.0, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("minimal_drift", "<", 0.15, m["p90_displacement"]),
                lambda m: Criterion("stability", "<", stand_stability_threshold, m["p90_pos_std"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
            ],
        ),
        TestScenario(
            name="walk_fast",
            cmd=(0.5, 0.0, 0.0),
            criteria_builders=[
                lambda m: Criterion("fast_forward", ">", 4.0, m["p10_final_x"]),
                lambda m: Criterion("straightness", "<", 0.8, m["p90_final_y_abs"]),
                lambda m: Criterion("survival", ">=", min_survival_steps, m["min_survival"]),
                *walk_straight_builders(),
                *moving_leg_builders(),
            ],
        ),
    ]


def _apply_fixed_command(env, state, cmd_array):
    info = {**state.info, "cmd": cmd_array, "cmd_time": jnp.array(1e10)}
    obs = env._get_obs(state.pipeline_state, info)
    return state.replace(info=info, obs=obs)


def _nan_percentile(values: np.ndarray, q: float) -> float:
    if values.size == 0 or np.all(np.isnan(values)):
        return float("nan")
    return float(np.nanpercentile(values, q))


def _true_runs(mask: np.ndarray) -> np.ndarray:
    mask = np.asarray(mask, dtype=bool)
    if mask.size == 0:
        return np.empty((0, 2), dtype=np.int32)
    padded = np.pad(mask.astype(np.int8), (1, 1), mode="constant")
    changes = np.diff(padded)
    starts = np.where(changes == 1)[0]
    ends = np.where(changes == -1)[0]
    if starts.size == 0:
        return np.empty((0, 2), dtype=np.int32)
    return np.column_stack([starts, ends]).astype(np.int32)


def _true_run_lengths(mask: np.ndarray) -> np.ndarray:
    runs = _true_runs(mask)
    if runs.size == 0:
        return np.array([], dtype=np.int32)
    return (runs[:, 1] - runs[:, 0]).astype(np.int32)


def _majority_filter_binary(mask: np.ndarray) -> np.ndarray:
    mask = np.asarray(mask, dtype=bool)
    if mask.size < 3:
        return mask
    out = mask.copy()
    unstable = (mask[1:-1] != mask[:-2]) & (mask[1:-1] != mask[2:]) & (mask[:-2] == mask[2:])
    out[1:-1][unstable] = mask[:-2][unstable]
    return out


def run_episode(
    env,
    jit_reset,
    jit_step,
    policy_step_fn,
    cmd_array,
    rng,
    max_steps=1000,
    on_policy_reset=None,
):
    """Run a single episode with a fixed command, recording trajectory."""
    state = jit_reset(rng)
    state = _apply_fixed_command(env, state, cmd_array)
    if on_policy_reset is not None:
        on_policy_reset(state.obs, cmd_array)

    init_pos = np.array(state.pipeline_state.q[:3])
    init_yaw = float(_quat_to_rpy(state.pipeline_state.q[3:7])[2])

    xs, ys, zs = [float(init_pos[0])], [float(init_pos[1])], [float(init_pos[2])]
    yaws = [init_yaw]
    actions = []
    foot_contacts_hist = []
    foot_z_hist = []
    steps = 0

    for _ in range(max_steps):
        rng, act_rng = jax.random.split(rng)
        action = policy_step_fn(state.obs, act_rng, cmd_array, steps)
        action_np = np.asarray(action, dtype=np.float64)
        if action_np.shape != (12,):
            action_np = np.reshape(action_np, (12,))
        actions.append(action_np)

        state = jit_step(state, action)
        state = _apply_fixed_command(env, state, cmd_array)
        steps += 1

        pos = state.pipeline_state.q[:3]
        yaw = float(_quat_to_rpy(state.pipeline_state.q[3:7])[2])
        foot_contacts = np.asarray(state.info.get("foot_contacts"), dtype=np.float64)
        if foot_contacts.shape != (4,):
            foot_contacts = np.asarray(env._get_foot_contacts(state.pipeline_state), dtype=np.float64)
        foot_contacts_hist.append(foot_contacts)
        foot_z = np.array(
            [
                float(state.pipeline_state.sensordata[idx][2])
                for idx in env._sensor_foot_pos_indices
            ],
            dtype=np.float64,
        )
        foot_z_hist.append(foot_z)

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
    path_efficiency = float(abs(final_x - xs[0]) / max(path_length, 1e-6))
    cross_track = ys_arr - ys_arr[0]
    cross_track_rms = float(np.sqrt(np.mean(cross_track ** 2)))

    turn_radius = path_length / abs(yaw_change) if abs(yaw_change) > 0.1 else float('nan')

    tail = min(500, len(xs))
    pos_xy_tail = np.column_stack([xs[-tail:], ys[-tail:]])
    pos_xy_centered = pos_xy_tail - np.mean(pos_xy_tail, axis=0, keepdims=True)
    pos_jitter = np.linalg.norm(pos_xy_centered, axis=1)
    pos_std = float(np.std(pos_jitter))

    cmd_yaw = float(np.asarray(cmd_array, dtype=np.float64)[2])
    if yaw_unwrapped.size > 1:
        yaw_rate_arr = np.diff(yaw_unwrapped) / float(env.dt)
    else:
        yaw_rate_arr = np.array([], dtype=np.float64)
    actions_arr = np.asarray(actions, dtype=np.float64)

    if yaw_rate_arr.size > 0:
        yaw_rate_mean = float(np.mean(yaw_rate_arr))
        yaw_rate_std = float(np.std(yaw_rate_arr))
        yaw_rate_rmse = float(np.sqrt(np.mean((yaw_rate_arr - cmd_yaw) ** 2)))
        if abs(cmd_yaw) > 1e-4:
            wrong_dir = yaw_rate_arr * cmd_yaw < -0.03
            yaw_wrong_dir_ratio = float(np.mean(wrong_dir))
        else:
            yaw_wrong_dir_ratio = float("nan")
    else:
        yaw_rate_mean = float("nan")
        yaw_rate_std = float("nan")
        yaw_rate_rmse = float("nan")
        yaw_wrong_dir_ratio = float("nan")

    if yaw_rate_arr.size > 1:
        yaw_acc = np.diff(yaw_rate_arr) / float(env.dt)
        yaw_acc_rms = float(np.sqrt(np.mean(yaw_acc ** 2)))
    else:
        yaw_acc_rms = float("nan")

    if actions_arr.ndim == 2 and actions_arr.shape[0] > 2:
        action_delta = np.diff(actions_arr, axis=0)
        action_jerk = np.linalg.norm(np.diff(action_delta, axis=0), axis=1)
        action_jerk = action_jerk / np.sqrt(float(actions_arr.shape[1]))
        action_jerk_mean = float(np.mean(action_jerk))
    else:
        action_jerk_mean = float("nan")

    contacts_arr = np.asarray(foot_contacts_hist, dtype=np.float64)
    foot_z_arr = np.asarray(foot_z_hist, dtype=np.float64)
    leg_clearance_p95 = np.zeros(4, dtype=np.float64)
    leg_peak_clearance = np.zeros(4, dtype=np.float64)
    leg_air_ratio = np.zeros(4, dtype=np.float64)
    leg_air_time_mean = np.zeros(4, dtype=np.float64)
    leg_swing_arc_ratio = np.zeros(4, dtype=np.float64)

    if contacts_arr.ndim == 2 and contacts_arr.shape == foot_z_arr.shape and contacts_arr.size > 0:
        for leg in range(4):
            leg_swing = _majority_filter_binary(contacts_arr[:, leg] < 0.5)
            leg_air_ratio[leg] = float(np.mean(leg_swing))
            if np.any(leg_swing):
                leg_floor = _nan_percentile(foot_z_arr[:, leg], 10.0)
                leg_clearance = np.maximum(foot_z_arr[leg_swing, leg] - leg_floor, 0.0)
                leg_clearance_p95[leg] = _nan_percentile(leg_clearance, 95.0)
                run_bounds = _true_runs(leg_swing)
                run_lengths = _true_run_lengths(leg_swing)
                if run_lengths.size > 0:
                    leg_air_time_mean[leg] = float(np.mean(run_lengths) * float(env.dt))

                peaks = []
                arc_valid = 0
                arc_total = 0
                for start, end in run_bounds:
                    if end - start < 4:
                        continue
                    arc_total += 1
                    swing_clear = np.maximum(foot_z_arr[start:end, leg] - leg_floor, 0.0)
                    if swing_clear.size == 0:
                        continue
                    peak_val = float(np.max(swing_clear))
                    peak_idx = int(np.argmax(swing_clear))
                    peaks.append(peak_val)
                    phase = peak_idx / max(1, swing_clear.size - 1)
                    rise = peak_val - float(swing_clear[0])
                    fall = peak_val - float(swing_clear[-1])
                    if rise > 0.004 and fall > 0.004 and 0.15 <= phase <= 0.85:
                        arc_valid += 1

                if peaks:
                    leg_peak_clearance[leg] = _nan_percentile(np.asarray(peaks, dtype=np.float64), 90.0)
                if arc_total > 0:
                    leg_swing_arc_ratio[leg] = float(arc_valid / arc_total)

    return {
        "final_x": final_x,
        "final_y": final_y,
        "displacement": displacement,
        "yaw_change": yaw_change,
        "abs_yaw_change": float(abs(yaw_change)),
        "path_length": path_length,
        "path_efficiency": path_efficiency,
        "cross_track_rms": cross_track_rms,
        "turn_radius": turn_radius,
        "survival": steps,
        "pos_std": pos_std,
        "yaw_wrong_dir_ratio": yaw_wrong_dir_ratio,
        "yaw_rate_mean": yaw_rate_mean,
        "yaw_rate_std": yaw_rate_std,
        "yaw_acc_rms": yaw_acc_rms,
        "action_jerk_mean": action_jerk_mean,
        "yaw_rate_rmse": yaw_rate_rmse,
        "mean_leg_clearance_p95": float(np.mean(leg_clearance_p95)),
        "mean_leg_peak_clearance": float(np.mean(leg_peak_clearance)),
        "min_leg_clearance_p95": float(np.min(leg_clearance_p95)),
        "min_leg_air_ratio": float(np.min(leg_air_ratio)),
        "min_leg_air_time_mean": float(np.min(leg_air_time_mean)),
        "mean_leg_swing_arc_ratio": float(np.mean(leg_swing_arc_ratio)),
        "min_leg_swing_arc_ratio": float(np.min(leg_swing_arc_ratio)),
    }


def run_test(
    scenario,
    env,
    jit_reset,
    jit_step,
    policy_step_fn,
    episodes,
    base_seed,
    max_steps,
    on_policy_reset=None,
):
    """Run a test scenario over multiple episodes and compute robust metrics."""
    cmd_array = jnp.array(scenario.cmd)
    ep_metrics = []

    for ep in range(episodes):
        rng = jax.random.PRNGKey(base_seed + ep)
        metrics = run_episode(
            env,
            jit_reset,
            jit_step,
            policy_step_fn,
            cmd_array,
            rng,
            max_steps=max_steps,
            on_policy_reset=on_policy_reset,
        )
        ep_metrics.append(metrics)

    # Robust aggregation across episodes: mean + quantiles + extrema.
    stats = {}
    for key in ep_metrics[0]:
        vals = np.array([m[key] for m in ep_metrics], dtype=np.float64)
        stats[f"avg_{key}"] = float(np.nanmean(vals)) if not np.all(np.isnan(vals)) else float("nan")
        stats[f"p10_{key}"] = _nan_percentile(vals, 10.0)
        stats[f"p90_{key}"] = _nan_percentile(vals, 90.0)
        stats[f"min_{key}"] = float(np.nanmin(vals)) if not np.all(np.isnan(vals)) else float("nan")
        stats[f"max_{key}"] = float(np.nanmax(vals)) if not np.all(np.isnan(vals)) else float("nan")

    final_y_abs = np.abs(np.array([m["final_y"] for m in ep_metrics], dtype=np.float64))
    stats["avg_final_y_abs"] = float(np.nanmean(final_y_abs))
    stats["p10_final_y_abs"] = _nan_percentile(final_y_abs, 10.0)
    stats["p90_final_y_abs"] = _nan_percentile(final_y_abs, 90.0)
    stats["min_final_y_abs"] = float(np.nanmin(final_y_abs))
    stats["max_final_y_abs"] = float(np.nanmax(final_y_abs))

    criteria = [builder(stats) for builder in scenario.criteria_builders]
    scenario.results = {"metrics": stats, "criteria": criteria}
    return scenario


def main():
    parser = argparse.ArgumentParser(description="JaQ Policy Behavioral Verification")
    parser.add_argument(
        "--policy-source",
        type=str,
        default="checkpoint",
        choices=["checkpoint", "rust-cli"],
        help="Policy backend: trained checkpoint or analytic Rust CLI controller",
    )
    parser.add_argument("--checkpoint", type=str, default=None, help="Path to model checkpoint")
    parser.add_argument(
        "--rust-cli-cmd",
        type=str,
        default=None,
        help=(
            "Command to launch Rust policy server. Default: "
            "cargo run --release for rust_analytic_policy crate"
        ),
    )
    parser.add_argument("--env", type=str, default="direct", choices=["direct"],
                        help="Environment type (default: direct)")
    parser.add_argument("--episodes", type=int, default=3, help="Episodes per test (default: 3)")
    parser.add_argument("--max-steps", type=int, default=1000,
                        help="Max steps per episode (default: 1000)")
    parser.add_argument("--seed", type=int, default=42, help="Base random seed (default: 42)")
    parser.add_argument("--normalize-observations", action="store_true",
                        help="Use observation normalization (must match training)")
    parser.add_argument("--terrain", type=str, default="flat",
                        choices=["flat", "wave", "perlin"],
                        help="Terrain type (default: flat)")
    parser.add_argument("--terrain-scale", type=float, default=0.03,
                        help="Max terrain height in meters (default: 0.03)")
    parser.add_argument("--min-survival-ratio", type=float, default=None,
                        help="Minimum average survival ratio to pass (default: 1.0 flat, 0.7 terrain)")
    parser.add_argument("--circle-radius-min", type=float, default=0.15,
                        help="Minimum average circle radius to pass circle tests (default: 0.15)")
    parser.add_argument("--circle-radius-max", type=float, default=1.1,
                        help="Maximum average circle radius to pass circle tests (default: 1.1)")
    parser.add_argument("--stand-stability-threshold", type=float, default=0.05,
                        help="Max stand-still jitter std to pass (default: 0.05)")
    parser.add_argument("--walk-max-cross-track-rms", type=float, default=0.30,
                        help="Maximum RMS cross-track drift (m) for walk tests")
    parser.add_argument("--walk-max-abs-yaw-change", type=float, default=0.45,
                        help="Maximum absolute yaw drift (rad) for walk tests")
    parser.add_argument("--walk-min-path-efficiency", type=float, default=0.72,
                        help="Minimum path efficiency |dx|/path_length for walk tests")
    parser.add_argument("--moving-min-leg-clearance-p95", type=float, default=0.008,
                        help="Minimum p95 swing-foot clearance for each leg (m)")
    parser.add_argument("--moving-min-leg-peak-clearance", type=float, default=0.016,
                        help="Minimum robust swing peak clearance for moving tests (m)")
    parser.add_argument("--moving-min-leg-air-ratio", type=float, default=0.30,
                        help="Minimum swing ratio for each leg during moving tests")
    parser.add_argument("--moving-min-leg-air-time", type=float, default=0.08,
                        help="Minimum mean swing duration per leg (s)")
    parser.add_argument("--moving-min-leg-swing-arc-ratio", type=float, default=0.45,
                        help="Minimum ratio of valid swing arcs (rise then fall with mid-swing peak)")
    parser.add_argument("--turn-min-abs-yaw-rate-mean", type=float, default=0.28,
                        help="Minimum mean yaw-rate magnitude for in-place turns")
    parser.add_argument("--turn-symmetry-min-ratio", type=float, default=0.65,
                        help="Minimum ratio min(|left|,|right|)/max(|left|,|right|) for turn-rate symmetry")
    parser.add_argument("--turn-max-wrong-dir-ratio", type=float, default=0.10,
                        help="Maximum wrong-direction yaw-rate ratio in in-place turns")
    parser.add_argument("--turn-max-yaw-rate-std", type=float, default=0.50,
                        help="Maximum yaw-rate standard deviation in in-place turns")
    parser.add_argument("--turn-max-yaw-acc-rms", type=float, default=14.0,
                        help="Maximum yaw acceleration RMS in in-place turns")
    parser.add_argument("--turn-max-action-jerk", type=float, default=0.07,
                        help="Maximum mean action-step jerk in in-place turns")
    parser.add_argument("--turn-max-yaw-rate-rmse", type=float, default=0.45,
                        help="Maximum yaw-rate RMSE against commanded yaw in in-place turns")
    parser.add_argument("--circle-max-wrong-dir-ratio", type=float, default=0.15,
                        help="Maximum wrong-direction yaw-rate ratio in circle tests")
    parser.add_argument("--circle-max-yaw-rate-std", type=float, default=0.55,
                        help="Maximum yaw-rate standard deviation in circle tests")
    parser.add_argument("--circle-max-yaw-acc-rms", type=float, default=15.0,
                        help="Maximum yaw acceleration RMS in circle tests")
    parser.add_argument("--circle-max-action-jerk", type=float, default=0.09,
                        help="Maximum mean action-step jerk in circle tests")
    parser.add_argument("--circle-max-yaw-rate-rmse", type=float, default=0.42,
                        help="Maximum yaw-rate RMSE against commanded yaw in circle tests")
    args = parser.parse_args()

    if args.min_survival_ratio is None:
        min_survival_ratio = 1.0 if args.terrain == "flat" else 0.7
    else:
        min_survival_ratio = args.min_survival_ratio
    min_survival_ratio = float(np.clip(min_survival_ratio, 0.0, 1.0))
    min_survival_steps = int(round(args.max_steps * min_survival_ratio))

    if args.policy_source == "checkpoint" and not args.checkpoint:
        parser.error("--checkpoint is required when --policy-source=checkpoint")

    print("=== JaQ Policy Verification ===", flush=True)
    print(f"Policy source: {args.policy_source}", flush=True)
    if args.policy_source == "checkpoint":
        print(f"Checkpoint: {args.checkpoint}", flush=True)
    print(f"Env: {args.env}  Episodes/test: {args.episodes}  Seed: {args.seed}", flush=True)
    if args.terrain != 'flat':
        print(f"Terrain: {args.terrain}  Scale: {args.terrain_scale}m", flush=True)
    print(f"Min survival: {min_survival_steps}/{args.max_steps} steps ({min_survival_ratio:.0%})", flush=True)
    print(f"Circle radius range: [{args.circle_radius_min:.2f}, {args.circle_radius_max:.2f}]", flush=True)
    print(f"Stand stability threshold: {args.stand_stability_threshold:.3f}", flush=True)
    print(
        "Walk straightness thresholds: "
        f"cross_track_rms<{args.walk_max_cross_track_rms:.3f} "
        f"abs_yaw<{args.walk_max_abs_yaw_change:.3f} "
        f"path_eff>{args.walk_min_path_efficiency:.2f}",
        flush=True,
    )
    print(
        "Moving leg thresholds: "
        f"clearance_p95>{args.moving_min_leg_clearance_p95:.3f}m "
        f"peak_clearance>{args.moving_min_leg_peak_clearance:.3f}m "
        f"air_ratio>{args.moving_min_leg_air_ratio:.2f} "
        f"air_time>{args.moving_min_leg_air_time:.3f}s "
        f"arc_ratio>{args.moving_min_leg_swing_arc_ratio:.2f}",
        flush=True,
    )
    print(
        "Turn smoothness thresholds: "
        f"|yaw_mean|>{args.turn_min_abs_yaw_rate_mean:.2f} "
        f"symmetry>{args.turn_symmetry_min_ratio:.2f} "
        f"wrong_dir<{args.turn_max_wrong_dir_ratio:.2f} "
        f"yaw_std<{args.turn_max_yaw_rate_std:.3f} "
        f"yaw_acc_rms<{args.turn_max_yaw_acc_rms:.2f} "
        f"jerk<{args.turn_max_action_jerk:.3f} "
        f"yaw_rmse<{args.turn_max_yaw_rate_rmse:.3f}",
        flush=True,
    )
    print(
        "Circle smoothness thresholds: "
        f"wrong_dir<{args.circle_max_wrong_dir_ratio:.2f} "
        f"yaw_std<{args.circle_max_yaw_rate_std:.3f} "
        f"yaw_acc_rms<{args.circle_max_yaw_acc_rms:.2f} "
        f"jerk<{args.circle_max_action_jerk:.3f} "
        f"yaw_rmse<{args.circle_max_yaw_rate_rmse:.3f}",
        flush=True,
    )
    print(flush=True)

    env = JaqDirectEnv(
        terrain=args.terrain,
        terrain_scale=args.terrain_scale,
    )
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    rust_policy = None
    on_policy_reset = None
    if args.policy_source == "checkpoint":
        params = brax_model.load_params(args.checkpoint)
        inference_fn = make_policy(
            env,
            params,
            env_type=args.env,
            normalize_observations=args.normalize_observations,
        )
        jit_inference = jax.jit(inference_fn)

        def policy_step_fn(obs, act_rng, cmd_array, step_idx):
            action, _ = jit_inference(obs, act_rng)
            return action

    else:
        cmd_tokens = (
            shlex.split(args.rust_cli_cmd)
            if args.rust_cli_cmd
            else _default_rust_cmd()
        )
        print(f"Rust CLI: {' '.join(cmd_tokens)}", flush=True)
        rust_policy = RustPolicyClient(cmd_tokens)

        def policy_step_fn(obs, act_rng, cmd_array, step_idx):
            del act_rng  # external controller is deterministic and stateful
            action = rust_policy.act(obs["state"], cmd_array, step_idx)
            return jnp.array(action, dtype=jnp.float32)

        def on_policy_reset(obs, cmd_array):
            del obs
            rust_policy.reset(cmd_array)

    scenarios = build_scenarios(
        min_survival_steps=min_survival_steps,
        circle_radius_min=args.circle_radius_min,
        circle_radius_max=args.circle_radius_max,
        stand_stability_threshold=args.stand_stability_threshold,
        walk_max_cross_track_rms=args.walk_max_cross_track_rms,
        walk_max_abs_yaw_change=args.walk_max_abs_yaw_change,
        walk_min_path_efficiency=args.walk_min_path_efficiency,
        moving_min_leg_clearance_p95=args.moving_min_leg_clearance_p95,
        moving_min_leg_peak_clearance=args.moving_min_leg_peak_clearance,
        moving_min_leg_air_ratio=args.moving_min_leg_air_ratio,
        moving_min_leg_air_time=args.moving_min_leg_air_time,
        moving_min_leg_swing_arc_ratio=args.moving_min_leg_swing_arc_ratio,
        turn_min_abs_yaw_rate_mean=args.turn_min_abs_yaw_rate_mean,
        turn_max_wrong_dir_ratio=args.turn_max_wrong_dir_ratio,
        turn_max_yaw_rate_std=args.turn_max_yaw_rate_std,
        turn_max_yaw_acc_rms=args.turn_max_yaw_acc_rms,
        turn_max_action_jerk=args.turn_max_action_jerk,
        turn_max_yaw_rate_rmse=args.turn_max_yaw_rate_rmse,
        circle_max_wrong_dir_ratio=args.circle_max_wrong_dir_ratio,
        circle_max_yaw_rate_std=args.circle_max_yaw_rate_std,
        circle_max_yaw_acc_rms=args.circle_max_yaw_acc_rms,
        circle_max_action_jerk=args.circle_max_action_jerk,
        circle_max_yaw_rate_rmse=args.circle_max_yaw_rate_rmse,
    )
    passed_count = 0

    try:
        for scenario in scenarios:
            print(f"TEST {scenario.name} cmd=({scenario.cmd[0]:.2f}, {scenario.cmd[1]:.2f}, {scenario.cmd[2]:.2f})", flush=True)

            run_test(
                scenario,
                env,
                jit_reset,
                jit_step,
                policy_step_fn,
                args.episodes,
                args.seed,
                max_steps=args.max_steps,
                on_policy_reset=on_policy_reset,
            )

            avg = scenario.results["metrics"]
            print(
                f"  avg_final_x={avg['avg_final_x']:.3f} p10_final_x={avg['p10_final_x']:.3f} "
                f"p90_final_y_abs={avg['p90_final_y_abs']:.3f} "
                f"avg_yaw_change={avg['avg_yaw_change']:.3f} "
                f"avg_turn_radius={avg['avg_turn_radius']:.3f} "
                f"min_survival={avg['min_survival']:.0f} avg_pos_std={avg['avg_pos_std']:.4f}",
                flush=True,
            )
            print(
                f"  p90_cross_track_rms={avg['p90_cross_track_rms']:.3f} "
                f"p90_abs_yaw_change={avg['p90_abs_yaw_change']:.3f} "
                f"p10_path_efficiency={avg['p10_path_efficiency']:.3f} "
                f"avg_yaw_rate_mean={avg['avg_yaw_rate_mean']:.3f}",
                flush=True,
            )
            print(
                f"  p90_wrong_dir={avg['p90_yaw_wrong_dir_ratio']:.3f} "
                f"p90_yaw_std={avg['p90_yaw_rate_std']:.3f} "
                f"p90_yaw_acc_rms={avg['p90_yaw_acc_rms']:.3f} "
                f"p90_action_jerk={avg['p90_action_jerk_mean']:.3f} "
                f"p90_yaw_rmse={avg['p90_yaw_rate_rmse']:.3f}",
                flush=True,
            )
            print(
                f"  p10_mean_leg_clearance_p95={avg['p10_mean_leg_clearance_p95']:.3f} "
                f"p10_mean_leg_peak_clearance={avg['p10_mean_leg_peak_clearance']:.3f} "
                f"p10_min_leg_clearance_p95={avg['p10_min_leg_clearance_p95']:.3f} "
                f"p10_min_leg_air_ratio={avg['p10_min_leg_air_ratio']:.3f} "
                f"p10_min_leg_air_time={avg['p10_min_leg_air_time_mean']:.3f} "
                f"p10_min_leg_arc_ratio={avg['p10_min_leg_swing_arc_ratio']:.3f}",
                flush=True,
            )

            for criterion in scenario.results["criteria"]:
                print(criterion.format(), flush=True)

            if scenario.passed:
                passed_count += 1
                print(f"  => PASS", flush=True)
            else:
                print(f"  => FAIL", flush=True)
            print(flush=True)
    finally:
        if rust_policy is not None:
            rust_policy.close()

    total = len(scenarios)
    turn_symmetry_ok = True
    turn_symmetry_ratio = float("nan")
    by_name = {s.name: s for s in scenarios}
    left_scenario = by_name.get("turn_left_in_place")
    right_scenario = by_name.get("turn_right_in_place")
    if left_scenario and right_scenario:
        left_rate = abs(left_scenario.results["metrics"].get("avg_yaw_rate_mean", float("nan")))
        right_rate = abs(right_scenario.results["metrics"].get("avg_yaw_rate_mean", float("nan")))
        denom = max(left_rate, right_rate)
        if np.isfinite(denom) and denom > 1e-6:
            turn_symmetry_ratio = min(left_rate, right_rate) / denom
        turn_symmetry_ok = np.isfinite(turn_symmetry_ratio) and (
            turn_symmetry_ratio >= args.turn_symmetry_min_ratio
        )

    print(f"SUMMARY: {passed_count}/{total} tests passed", flush=True)
    for scenario in scenarios:
        tag = "PASS" if scenario.passed else "FAIL"
        print(f"  {scenario.name}: {tag}", flush=True)
    sym_tag = "PASS" if turn_symmetry_ok else "FAIL"
    print(
        f"  turn_symmetry: {sym_tag} "
        f"(ratio={turn_symmetry_ratio:.3f} >= {args.turn_symmetry_min_ratio:.3f})",
        flush=True,
    )
    print(flush=True)

    verdict = "PASS" if (passed_count == total and turn_symmetry_ok) else "FAIL"
    print(f"VERDICT: {verdict}", flush=True)

    sys.exit(0 if verdict == "PASS" else 1)


if __name__ == "__main__":
    main()
