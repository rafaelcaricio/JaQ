#!/usr/bin/env python3
import argparse
import os
import platform
import sys
import time

import jax
import jax.numpy as jnp
import numpy as np
from brax.io import model as brax_model

from mjx.jaq_env import JaqCPGEnv, REWARD_WEIGHTS as CPG_REWARD_WEIGHTS
from mjx.jaq_direct_env import JaqDirectEnv, REWARD_WEIGHTS as DIRECT_REWARD_WEIGHTS
from mjx.policy_utils import make_policy


def run_headless(args):
    use_direct = args.env == "direct"
    reward_weights = DIRECT_REWARD_WEIGHTS if use_direct else CPG_REWARD_WEIGHTS

    if use_direct:
        env = JaqDirectEnv(
            terrain=args.terrain,
            terrain_scale=args.terrain_scale,
        )
    else:
        env = JaqCPGEnv()

    params = brax_model.load_params(args.checkpoint)
    inference_fn = make_policy(env, params, env_type=args.env,
                               normalize_observations=args.normalize_observations)
    jit_inference = jax.jit(inference_fn)
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    all_returns = []
    all_lengths = []
    all_details = {k: [] for k in reward_weights}

    for ep in range(args.episodes):
        rng = jax.random.PRNGKey(args.seed + ep)
        state = jit_reset(rng)

        if args.cmd is not None:
            cmd = jnp.array(args.cmd)
            state = state.replace(
                info={**state.info, 'cmd': cmd}
            )

        ep_return = 0.0
        ep_details = {k: 0.0 for k in reward_weights}
        steps = 0

        for _ in range(args.max_steps):
            rng, act_rng = jax.random.split(rng)
            action, _ = jit_inference(state.obs, act_rng)
            state = jit_step(state, action)

            ep_return += float(state.reward)
            for k in reward_weights:
                ep_details[k] += float(state.metrics.get(k, 0.0))
            steps += 1

            if float(state.done) > 0.5:
                break

        all_returns.append(ep_return)
        all_lengths.append(steps)
        for k in ep_details:
            all_details[k].append(ep_details[k] / max(steps, 1))

        pos = state.pipeline_state.q[:3]
        print(f"  Episode {ep+1:2d}: return={ep_return:8.4f}, "
              f"steps={steps:5d}, "
              f"pos=({float(pos[0]):6.3f}, {float(pos[1]):6.3f}, {float(pos[2]):6.3f})")

    print(f"\nResults over {args.episodes} episodes:")
    print(f"  Return:  {np.mean(all_returns):8.4f} +/- {np.std(all_returns):8.4f}")
    print(f"  Length:  {np.mean(all_lengths):8.1f} +/- {np.std(all_lengths):8.1f}")
    print(f"\n  Reward breakdown (per-step averages):")
    for k in reward_weights:
        vals = all_details[k]
        w = reward_weights[k]
        print(f"    {k:20s} (w={w:+.2f}): {np.mean(vals):8.4f} +/- {np.std(vals):8.4f}")


def run_viewer(args):
    import mujoco
    import mujoco.viewer

    if args.env == "direct":
        env = JaqDirectEnv(
            terrain=args.terrain,
            terrain_scale=args.terrain_scale,
        )
    else:
        env = JaqCPGEnv()

    params = brax_model.load_params(args.checkpoint)
    inference_fn = make_policy(env, params, env_type=args.env,
                               normalize_observations=args.normalize_observations)
    jit_inference = jax.jit(inference_fn)
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    model_dir = os.path.join(os.path.dirname(__file__), '..', '..')
    if args.terrain == 'flat':
        vis_xml = os.path.join(model_dir, 'scene.xml')
    else:
        vis_xml = os.path.join(model_dir, 'scene_terrain.xml')
    mj_model_vis = mujoco.MjModel.from_xml_path(vis_xml)
    if args.terrain != 'flat':
        from mjx.terrain import (
            apply_terrain_to_model,
            generate_perlin_terrain,
            generate_wave_terrain,
        )
        nrow = mj_model_vis.hfield_nrow[0]
        ncol = mj_model_vis.hfield_ncol[0]
        mj_model_vis.hfield_size[0][2] = args.terrain_scale
        if args.terrain == 'wave':
            data = generate_wave_terrain(nrow, ncol)
        elif args.terrain == 'perlin':
            data = generate_perlin_terrain(nrow, ncol, seed=args.seed)
        else:
            raise ValueError(f"Unknown terrain type: {args.terrain}")
        apply_terrain_to_model(mj_model_vis, data)
    mj_data_vis = mujoco.MjData(mj_model_vis)

    rng = jax.random.PRNGKey(args.seed)
    state = jit_reset(rng)

    if args.cmd is not None:
        cmd = jnp.array(args.cmd)
        state = state.replace(info={**state.info, 'cmd': cmd})

    ep_return = 0.0
    step = 0

    print("Launching MuJoCo viewer...")

    with mujoco.viewer.launch_passive(mj_model_vis, mj_data_vis) as viewer:
        viewer.cam.azimuth = 90
        viewer.cam.elevation = -20
        viewer.cam.distance = 0.8

        while viewer.is_running():
            step_start = time.time()

            rng, act_rng = jax.random.split(rng)
            action, _ = jit_inference(state.obs, act_rng)
            state = jit_step(state, action)

            ep_return += float(state.reward)
            step += 1

            q = np.array(state.pipeline_state.q)
            qd = np.array(state.pipeline_state.qd)
            mj_data_vis.qpos[:] = q
            mj_data_vis.qvel[:] = qd
            mujoco.mj_forward(mj_model_vis, mj_data_vis)

            if float(state.done) > 0.5:
                pos = state.pipeline_state.q[:3]
                print(f"  Episode ended: return={ep_return:.4f}, steps={step}, "
                      f"pos=({float(pos[0]):.3f}, {float(pos[1]):.3f}, {float(pos[2]):.3f})")

                rng, reset_rng = jax.random.split(rng)
                state = jit_reset(reset_rng)
                if args.cmd is not None:
                    state = state.replace(info={**state.info, 'cmd': jnp.array(args.cmd)})
                ep_return = 0.0
                step = 0

            if step % 50 == 0 and step > 0:
                pos = state.pipeline_state.q[:3]
                print(f"  t={step*0.02:.1f}s r={ep_return:.4f} "
                      f"pos=({float(pos[0]):.3f}, {float(pos[1]):.3f}, {float(pos[2]):.3f})")

            viewer.sync()

            elapsed = time.time() - step_start
            sleep_time = 0.02 - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=str, required=True)
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--max-steps", type=int, default=1000)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--cmd", type=float, nargs=3, default=None)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--env", type=str, default="cpg", choices=["cpg", "direct"],
                        help="Environment type: cpg (CPG locomotion) or direct (joint control)")
    parser.add_argument("--normalize-observations", action="store_true",
                        help="Use observation normalization (must match training)")
    parser.add_argument("--terrain", type=str, default="flat",
                        choices=["flat", "wave", "perlin"],
                        help="Terrain type (default: flat)")
    parser.add_argument("--terrain-scale", type=float, default=0.03,
                        help="Max terrain height in meters (default: 0.03)")
    return parser.parse_args()


def ensure_mjpython():
    if platform.system() != "Darwin":
        return
    if os.environ.get("_MJPYTHON"):
        return
    mjpython = os.path.join(os.path.dirname(sys.executable), "mjpython")
    if not os.path.isfile(mjpython):
        raise SystemExit(
            "MuJoCo viewer on macOS requires mjpython but it was not found.\n"
            "Ensure mujoco is installed: uv pip install mujoco"
        )
    os.environ["_MJPYTHON"] = "1"
    os.execv(mjpython, [mjpython] + sys.argv)


def main():
    args = parse_args()

    if args.viewer:
        ensure_mjpython()

    env_label = "Direct Joint Control" if args.env == "direct" else "CPG Locomotion"
    print(f"JaQ MJX Evaluation — {env_label}")
    print(f"=" * 50)
    print(f"  Environment: {args.env}")
    print(f"  Checkpoint:  {args.checkpoint}")
    print(f"  Mode:        {'viewer' if args.viewer else 'headless'}")
    print(f"  Episodes:    {args.episodes}")
    if args.cmd:
        print(f"  Command:    vx={args.cmd[0]}, vy={args.cmd[1]}, yaw={args.cmd[2]}")

    if args.viewer:
        run_viewer(args)
    else:
        run_headless(args)


if __name__ == "__main__":
    main()
