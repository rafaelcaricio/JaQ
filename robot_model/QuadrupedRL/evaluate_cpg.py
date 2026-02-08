#!/usr/bin/env python3
"""
Evaluate a trained CPG locomotion policy.

Modes:
  - headless: Run N episodes, print detailed reward stats
  - viewer:   Visual evaluation with MuJoCo passive viewer (requires mjpython)

Usage:
    cd robot_model/QuadrupedRL

    # Headless evaluation
    PYTHONPATH=./ python evaluate_cpg.py --checkpoint checkpoints/my_run/final.pt

    # Visual evaluation (macOS Apple Silicon needs mjpython)
    PYTHONPATH=./ ../../.venv/bin/mjpython evaluate_cpg.py \\
        --checkpoint checkpoints/my_run/final.pt --viewer

    # Custom velocity command
    PYTHONPATH=./ python evaluate_cpg.py --checkpoint checkpoints/my_run/final.pt \\
        --cmd 0.3 0.0 0.0 --episodes 10
"""
import argparse
import time

import numpy as np
import torch

import qdpgym
qdpgym.sim_engine = qdpgym.Sim.MUJOCO

from qdpgym import sim
from cpg.oscillator import PhaseOscillator
from cpg.trajectory import CPGModule
from tasks import CPGLocomotionTask

ACTOR_OBS_DIM = CPGLocomotionTask.ACTOR_OBS_DIM
CRITIC_OBS_DIM = CPGLocomotionTask.CRITIC_OBS_DIM


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=str, required=True)
    parser.add_argument("--episodes", type=int, default=5)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--cmd", type=float, nargs=3, default=None,
                        help="Fixed velocity command [vx, vy, yaw_rate]")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--deterministic", action="store_true",
                        help="Use mean action (no sampling)")
    parser.add_argument("--device", type=str, default="cpu")
    return parser.parse_args()


def load_agent(checkpoint_path, device):
    from train_cpg import AsymmetricActorCritic, load_config

    ckpt = torch.load(checkpoint_path, map_location=device, weights_only=False)
    cfg = ckpt.get('config', {})
    net_cfg = cfg.get('network', {})

    hidden_sizes = net_cfg.get('hidden_sizes', [256, 256])
    init_log_std = net_cfg.get('init_log_std', -0.5)

    agent = AsymmetricActorCritic(
        actor_obs_dim=ACTOR_OBS_DIM,
        critic_obs_dim=CRITIC_OBS_DIM,
        action_dim=12,
        hidden_sizes=hidden_sizes,
        init_log_std=init_log_std,
    ).to(device)
    agent.load_state_dict(ckpt['agent'])
    agent.eval()

    update = ckpt.get('update', '?')
    global_step = ckpt.get('global_step', '?')
    print(f"Loaded checkpoint: update={update}, global_step={global_step}")

    return agent, cfg


def make_env_and_cpg(cfg):
    cpg_cfg = cfg.get('cpg', {})
    base_freq = cpg_cfg.get('base_freq', 2.0)
    coupling_k = cpg_cfg.get('coupling_strength', 5.0)
    max_freq = cpg_cfg.get('max_freq_offset_scale', np.pi)
    max_stride = cpg_cfg.get('max_stride', 0.06)
    max_height = cpg_cfg.get('max_step_height', 0.08)
    terrain = cfg.get('terrain', 'plain')
    terrain_size = cfg.get('terrain_size', 10)
    time_limit = cfg.get('episode', {}).get('time_limit', 20.0)

    dt_policy = 0.02

    robot = sim.Jaq(500, 'pd', noisy=False)
    task = CPGLocomotionTask(time_limit=time_limit)

    if terrain == 'plain':
        arena = sim.Plain(size=terrain_size)
    elif terrain == 'hills':
        arena = sim.Hills(terrain_size, 0.1, (0.05, 2))
    else:
        raise ValueError(f"Unknown terrain: {terrain}")

    env = sim.QuadrupedEnv(robot, arena, task)

    cpg = CPGModule(
        dt=dt_policy, ik_fn=robot.__class__.inverse_kinematics,
        stance_foot_positions=robot.STANCE_FOOT_POSITIONS,
        base_freq=base_freq, coupling_strength=coupling_k,
        max_freq_offset=max_freq, max_stride=max_stride,
        max_step_height=max_height, output_deltas=False
    )

    return env, task, cpg


def run_headless(agent, cfg, args):
    device = torch.device(args.device)

    all_returns = []
    all_lengths = []
    all_reward_details = {k: [] for k in CPGLocomotionTask.REWARD_WEIGHTS}

    for ep in range(args.episodes):
        env, task, cpg = make_env_and_cpg(cfg)
        cpg.oscillator.reset()
        task.set_cpg_state(cpg.oscillator.phases, np.full(4, cpg.oscillator.omega_base))

        obs, _ = env.reset(seed=args.seed + ep)

        if args.cmd is not None:
            task.cmd = args.cmd

        ep_return = 0.0
        ep_reward_details = {k: 0.0 for k in CPGLocomotionTask.REWARD_WEIGHTS}
        step = 0

        while True:
            obs_t = torch.tensor(obs, dtype=torch.float32, device=device).unsqueeze(0)
            actor_obs = obs_t[:, :ACTOR_OBS_DIM]

            with torch.no_grad():
                if args.deterministic:
                    action = agent.actor_mean(actor_obs)
                else:
                    action, _, _, _ = agent.get_action_and_value(actor_obs, obs_t)

            cpg_action = action.squeeze(0).cpu().numpy()
            cpg_action = np.clip(cpg_action, -1.0, 1.0)

            joint_targets = cpg.step(cpg_action)
            freq_offsets = cpg_action[0:4] * cpg.max_freq_offset
            frequencies = np.full(4, cpg.oscillator.omega_base) + freq_offsets
            task.set_cpg_state(cpg.oscillator.phases, frequencies)

            if args.cmd is not None:
                task.cmd = args.cmd

            obs, reward, terminated, truncated, info = env.step(joint_targets)
            ep_return += reward
            step += 1

            if 'reward_info' in info:
                for k, v in info['reward_info'].items():
                    if k in ep_reward_details:
                        ep_reward_details[k] += v

            if terminated or truncated:
                break

        all_returns.append(ep_return)
        all_lengths.append(step)
        for k in ep_reward_details:
            all_reward_details[k].append(ep_reward_details[k] / max(step, 1))

        pos = task._robot.get_base_pos()
        print(f"  Episode {ep+1:2d}: return={ep_return:8.4f}, "
              f"steps={step:5d}, "
              f"pos=({pos[0]:6.3f}, {pos[1]:6.3f}, {pos[2]:6.3f}), "
              f"{'terminated' if terminated else 'truncated'}")

    print(f"\nResults over {args.episodes} episodes:")
    print(f"  Return:  {np.mean(all_returns):8.4f} +/- {np.std(all_returns):8.4f}")
    print(f"  Length:  {np.mean(all_lengths):8.1f} +/- {np.std(all_lengths):8.1f}")
    print(f"\n  Reward breakdown (per-step averages):")
    for k in CPGLocomotionTask.REWARD_WEIGHTS:
        vals = all_reward_details[k]
        w = CPGLocomotionTask.REWARD_WEIGHTS[k]
        print(f"    {k:15s} (w={w:.2f}): {np.mean(vals):8.4f} +/- {np.std(vals):8.4f}")


def run_viewer(agent, cfg, args):
    import mujoco
    import mujoco.viewer

    device = torch.device(args.device)

    env, task, cpg = make_env_and_cpg(cfg)
    cpg.oscillator.reset()
    task.set_cpg_state(cpg.oscillator.phases, np.full(4, cpg.oscillator.omega_base))

    obs, _ = env.reset(seed=args.seed)

    if args.cmd is not None:
        task.cmd = args.cmd

    physics = env.physics
    mj_model = physics.model.ptr
    mj_data = physics.data.ptr

    print("Launching MuJoCo viewer...")
    print("  Press ESC to exit")

    ep_return = 0.0
    step = 0

    with mujoco.viewer.launch_passive(mj_model, mj_data) as viewer:
        viewer.cam.azimuth = 90
        viewer.cam.elevation = -20
        viewer.cam.distance = 0.8

        while viewer.is_running():
            step_start = time.time()

            obs_t = torch.tensor(obs, dtype=torch.float32, device=device).unsqueeze(0)
            actor_obs = obs_t[:, :ACTOR_OBS_DIM]

            with torch.no_grad():
                if args.deterministic:
                    action = agent.actor_mean(actor_obs)
                else:
                    action, _, _, _ = agent.get_action_and_value(actor_obs, obs_t)

            cpg_action = action.squeeze(0).cpu().numpy()
            cpg_action = np.clip(cpg_action, -1.0, 1.0)

            joint_targets = cpg.step(cpg_action)
            freq_offsets = cpg_action[0:4] * cpg.max_freq_offset
            frequencies = np.full(4, cpg.oscillator.omega_base) + freq_offsets
            task.set_cpg_state(cpg.oscillator.phases, frequencies)

            if args.cmd is not None:
                task.cmd = args.cmd

            obs, reward, terminated, truncated, info = env.step(joint_targets)
            ep_return += reward
            step += 1

            if terminated or truncated:
                pos = task._robot.get_base_pos()
                print(f"  Episode ended: return={ep_return:.4f}, steps={step}, "
                      f"pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})")

                cpg.oscillator.reset()
                task.set_cpg_state(cpg.oscillator.phases, np.full(4, cpg.oscillator.omega_base))
                obs, _ = env.reset(seed=args.seed + step)
                task.set_cpg_state(cpg.oscillator.phases, np.full(4, cpg.oscillator.omega_base))

                if args.cmd is not None:
                    task.cmd = args.cmd

                mj_data = physics.data.ptr
                ep_return = 0.0
                step = 0

            if step % 50 == 0 and step > 0:
                pos = task._robot.get_base_pos()
                phases_deg = np.degrees(cpg.oscillator.phases)
                print(f"  t={step*0.02:.1f}s r={ep_return:.4f} "
                      f"pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) "
                      f"phases=[{phases_deg[0]:.0f},{phases_deg[1]:.0f},"
                      f"{phases_deg[2]:.0f},{phases_deg[3]:.0f}]")

            viewer.sync()

            elapsed = time.time() - step_start
            sleep_time = 0.02 - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

    print("Viewer closed.")


def main():
    args = parse_args()

    print(f"CPG Locomotion Evaluation")
    print(f"=" * 50)
    print(f"  Checkpoint: {args.checkpoint}")
    print(f"  Mode:       {'viewer' if args.viewer else 'headless'}")
    print(f"  Episodes:   {args.episodes}")
    if args.cmd:
        print(f"  Command:    vx={args.cmd[0]}, vy={args.cmd[1]}, yaw={args.cmd[2]}")
    print(f"  Determin.:  {args.deterministic}")

    agent, cfg = load_agent(args.checkpoint, torch.device(args.device))

    if args.viewer:
        run_viewer(agent, cfg, args)
    else:
        run_headless(agent, cfg, args)


if __name__ == "__main__":
    main()
