#!/usr/bin/env python3
import argparse
import os
import time

import jax
import jax.numpy as jnp
import numpy as np
from brax.io import model as brax_model
from brax.training.agents.ppo import networks as ppo_networks
from brax.training.acme import running_statistics
from flax import linen

from mjx.jaq_env import JaqCPGEnv, REWARD_WEIGHTS


def make_policy(env, params):
    obs_size = env.observation_size
    action_size = env.action_size

    network = ppo_networks.make_ppo_networks(
        observation_size=obs_size,
        action_size=action_size,
        preprocess_observations_fn=running_statistics.normalize,
        policy_hidden_layer_sizes=(256, 256),
        value_hidden_layer_sizes=(256, 256),
        activation=linen.tanh,
        policy_obs_key='state',
        value_obs_key='privileged_state',
    )

    inference_fn = ppo_networks.make_inference_fn(network)(
        params, deterministic=True
    )
    return inference_fn


def run_headless(args):
    env = JaqCPGEnv()
    params = brax_model.load_params(args.checkpoint)
    inference_fn = make_policy(env, params)
    jit_inference = jax.jit(inference_fn)
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    all_returns = []
    all_lengths = []
    all_details = {k: [] for k in REWARD_WEIGHTS}

    for ep in range(args.episodes):
        rng = jax.random.PRNGKey(args.seed + ep)
        state = jit_reset(rng)

        if args.cmd is not None:
            cmd = jnp.array(args.cmd)
            state = state.replace(
                info={**state.info, 'cmd': cmd}
            )

        ep_return = 0.0
        ep_details = {k: 0.0 for k in REWARD_WEIGHTS}
        steps = 0

        for _ in range(args.max_steps):
            rng, act_rng = jax.random.split(rng)
            action, _ = jit_inference(state.obs, act_rng)
            state = jit_step(state, action)

            ep_return += float(state.reward)
            for k in REWARD_WEIGHTS:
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
    for k in REWARD_WEIGHTS:
        vals = all_details[k]
        w = REWARD_WEIGHTS[k]
        print(f"    {k:15s} (w={w:.2f}): {np.mean(vals):8.4f} +/- {np.std(vals):8.4f}")


def run_viewer(args):
    import mujoco
    import mujoco.viewer

    env = JaqCPGEnv()
    params = brax_model.load_params(args.checkpoint)
    inference_fn = make_policy(env, params)
    jit_inference = jax.jit(inference_fn)
    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)

    scene_xml = os.path.join(
        os.path.dirname(os.path.dirname(__file__)),
        '..', 'scene.xml'
    )
    mj_model_vis = mujoco.MjModel.from_xml_path(scene_xml)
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
    return parser.parse_args()


def main():
    args = parse_args()

    print(f"JaQ MJX Evaluation")
    print(f"=" * 50)
    print(f"  Checkpoint: {args.checkpoint}")
    print(f"  Mode:       {'viewer' if args.viewer else 'headless'}")
    print(f"  Episodes:   {args.episodes}")
    if args.cmd:
        print(f"  Command:    vx={args.cmd[0]}, vy={args.cmd[1]}, yaw={args.cmd[2]}")

    if args.viewer:
        run_viewer(args)
    else:
        run_headless(args)


if __name__ == "__main__":
    main()
