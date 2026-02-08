#!/usr/bin/env python3
"""
CleanRL-style single-file PPO for JaQ CPG locomotion.

Asymmetric actor-critic:
  - Actor sees obs[:60] (hardware-available sensors + CPG state)
  - Critic sees full obs[:107] (+ privileged sim data)

CPG module sits between the policy and the environment:
  - Policy outputs 12 CPG parameters (freq offsets, strides, step heights)
  - CPG module converts to 12 joint angle targets via IK

Usage:
    cd robot_model/QuadrupedRL
    PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml

    # With custom settings:
    PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml \\
        --num-envs 8 --total-timesteps 8000000 --run-name my_run
"""
import argparse
import os
import random
import time
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
import yaml
from torch.distributions import Normal
from torch.utils.tensorboard import SummaryWriter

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
    parser.add_argument("--config", type=str, required=True)
    parser.add_argument("--run-name", type=str, default=None)
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--num-envs", type=int, default=None)
    parser.add_argument("--total-timesteps", type=int, default=None)
    parser.add_argument("--device", type=str, default=None)
    parser.add_argument("--logdir", type=str, default="runs")
    parser.add_argument("--checkpoint-dir", type=str, default="checkpoints")
    parser.add_argument("--save-interval", type=int, default=10,
                        help="Save checkpoint every N updates")
    parser.add_argument("--resume", type=str, default=None,
                        help="Path to checkpoint to resume from")
    return parser.parse_args()


def load_config(path):
    with open(path) as f:
        return yaml.safe_load(f)


def get_device(requested=None):
    if requested:
        return torch.device(requested)
    if torch.cuda.is_available():
        return torch.device("cuda")
    if torch.backends.mps.is_available() and torch.backends.mps.is_built():
        return torch.device("mps")
    return torch.device("cpu")


def layer_init(layer, std=np.sqrt(2), bias_const=0.0):
    torch.nn.init.orthogonal_(layer.weight, std)
    torch.nn.init.constant_(layer.bias, bias_const)
    return layer


class AsymmetricActorCritic(nn.Module):
    def __init__(self, actor_obs_dim, critic_obs_dim, action_dim,
                 hidden_sizes=(256, 256), init_log_std=-0.5):
        super().__init__()

        self.actor_mean = nn.Sequential(
            layer_init(nn.Linear(actor_obs_dim, hidden_sizes[0])),
            nn.Tanh(),
            layer_init(nn.Linear(hidden_sizes[0], hidden_sizes[1])),
            nn.Tanh(),
            layer_init(nn.Linear(hidden_sizes[1], action_dim), std=0.01),
        )
        self.actor_logstd = nn.Parameter(torch.full((action_dim,), init_log_std))

        self.critic = nn.Sequential(
            layer_init(nn.Linear(critic_obs_dim, hidden_sizes[0])),
            nn.Tanh(),
            layer_init(nn.Linear(hidden_sizes[0], hidden_sizes[1])),
            nn.Tanh(),
            layer_init(nn.Linear(hidden_sizes[1], 1), std=1.0),
        )

    def get_value(self, critic_obs):
        return self.critic(critic_obs)

    def get_action_and_value(self, actor_obs, critic_obs, action=None):
        action_mean = self.actor_mean(actor_obs)
        action_logstd = self.actor_logstd.expand_as(action_mean)
        action_std = torch.exp(action_logstd)
        probs = Normal(action_mean, action_std)

        if action is None:
            action = probs.sample()

        log_prob = probs.log_prob(action).sum(-1)
        entropy = probs.entropy().sum(-1)
        value = self.critic(critic_obs)

        return action, log_prob, entropy, value


class CPGVecEnvWrapper:
    """Wraps multiple qdpgym environments with CPG modules.

    Policy outputs 12 CPG parameters → CPG converts to joint targets → env steps.
    """
    def __init__(self, num_envs, cfg, seed=0):
        self.num_envs = num_envs
        self.envs = []
        self.tasks = []
        self.cpg_modules = []
        self.oscillators = []

        cpg_cfg = cfg.get('cpg', {})
        base_freq = cpg_cfg.get('base_freq', 2.0)
        coupling_k = cpg_cfg.get('coupling_strength', 5.0)
        max_freq = cpg_cfg.get('max_freq_offset_scale', np.pi)
        max_stride = cpg_cfg.get('max_stride', 0.06)
        max_height = cpg_cfg.get('max_step_height', 0.08)
        terrain = cfg.get('terrain', 'plain')
        terrain_size = cfg.get('terrain_size', 10)
        time_limit = cfg.get('episode', {}).get('time_limit', 20.0)

        dt_policy = 0.02  # 50 Hz

        for i in range(num_envs):
            robot = sim.Jaq(500, 'pd', noisy=True)
            task = CPGLocomotionTask(time_limit=time_limit)

            if terrain == 'plain':
                arena = sim.Plain(size=terrain_size)
            elif terrain == 'hills':
                arena = sim.Hills(terrain_size, 0.1, (0.05, 2))
            else:
                raise ValueError(f"Unknown terrain: {terrain}")

            env = sim.QuadrupedEnv(robot, arena, task)

            osc = PhaseOscillator(
                dt=dt_policy, base_freq=base_freq, coupling_strength=coupling_k
            )

            ik_fn = robot.__class__.inverse_kinematics
            stance_foot_pos = robot.STANCE_FOOT_POSITIONS

            cpg = CPGModule(
                dt=dt_policy, ik_fn=ik_fn, stance_foot_positions=stance_foot_pos,
                base_freq=base_freq, coupling_strength=coupling_k,
                max_freq_offset=max_freq, max_stride=max_stride,
                max_step_height=max_height, output_deltas=False
            )

            self.envs.append(env)
            self.tasks.append(task)
            self.cpg_modules.append(cpg)
            self.oscillators.append(osc)

        self.single_observation_space = self.envs[0].observation_space
        self.single_action_space = self.envs[0].action_space

    def reset(self, seed=None):
        obs_list = []
        for i, (env, task, cpg, osc) in enumerate(
            zip(self.envs, self.tasks, self.cpg_modules, self.oscillators)
        ):
            s = seed + i if seed is not None else None
            osc.reset()
            cpg.oscillator.reset()
            task.set_cpg_state(osc.phases, np.full(4, osc.omega_base))
            obs, _ = env.reset(seed=s)
            obs_list.append(obs)
        return np.stack(obs_list)

    def step(self, cpg_actions):
        """Step all environments with CPG parameter actions.

        Args:
            cpg_actions: (num_envs, 12) array of CPG parameters
                [0:4] freq offsets, [4:8] strides, [8:12] step heights

        Returns:
            obs, rewards, terminateds, truncateds, infos
        """
        obs_list = []
        reward_list = []
        terminated_list = []
        truncated_list = []
        info_list = []

        for i in range(self.num_envs):
            cpg_action = cpg_actions[i]
            joint_targets = self.cpg_modules[i].step(cpg_action)

            osc = self.cpg_modules[i].oscillator
            freq_offsets = cpg_action[0:4] * self.cpg_modules[i].max_freq_offset
            frequencies = np.full(4, osc.omega_base) + freq_offsets
            self.tasks[i].set_cpg_state(osc.phases, frequencies)

            obs, reward, terminated, truncated, info = self.envs[i].step(joint_targets)

            if terminated or truncated:
                self.cpg_modules[i].oscillator.reset()
                self.oscillators[i].reset()
                self.tasks[i].set_cpg_state(
                    self.oscillators[i].phases,
                    np.full(4, self.oscillators[i].omega_base)
                )
                final_obs = obs.copy()
                obs, _ = self.envs[i].reset()
                self.tasks[i].set_cpg_state(
                    self.oscillators[i].phases,
                    np.full(4, self.oscillators[i].omega_base)
                )
                info['final_observation'] = final_obs
                if 'reward_info' in info:
                    info['final_reward_info'] = info['reward_info']

            obs_list.append(obs)
            reward_list.append(reward)
            terminated_list.append(terminated)
            truncated_list.append(truncated)
            info_list.append(info)

        return (
            np.stack(obs_list),
            np.array(reward_list),
            np.array(terminated_list),
            np.array(truncated_list),
            info_list,
        )


def main():
    args = parse_args()
    cfg = load_config(args.config)

    train_cfg = cfg.get('training', {})
    net_cfg = cfg.get('network', {})

    seed = args.seed if args.seed is not None else train_cfg.get('seed', 0)
    num_envs = args.num_envs if args.num_envs is not None else train_cfg.get('num_envs', 16)
    total_timesteps = (args.total_timesteps if args.total_timesteps is not None
                       else train_cfg.get('total_timesteps', 16384000))
    device = get_device(args.device)

    num_steps = train_cfg.get('num_steps', 4096)
    num_epochs = train_cfg.get('num_epochs', 10)
    minibatch_size = train_cfg.get('minibatch_size', 512)
    lr = train_cfg.get('learning_rate', 3e-4)
    lr_decay = train_cfg.get('lr_decay', True)
    gamma = train_cfg.get('gamma', 0.99)
    gae_lambda = train_cfg.get('gae_lambda', 0.95)
    clip_coef = train_cfg.get('clip_coef', 0.2)
    vf_coef = train_cfg.get('vf_coef', 0.5)
    ent_coef = train_cfg.get('ent_coef', 0.01)
    max_grad_norm = train_cfg.get('max_grad_norm', 0.5)
    target_kl = train_cfg.get('target_kl', None)
    norm_adv = train_cfg.get('norm_adv', True)

    hidden_sizes = net_cfg.get('hidden_sizes', [256, 256])
    init_log_std = net_cfg.get('init_log_std', -0.5)

    batch_size = num_envs * num_steps
    num_minibatches = batch_size // minibatch_size
    num_updates = total_timesteps // batch_size

    run_name = args.run_name or f"jaq_cpg_{int(time.time())}"
    log_path = os.path.join(args.logdir, run_name)
    ckpt_path = os.path.join(args.checkpoint_dir, run_name)
    os.makedirs(log_path, exist_ok=True)
    os.makedirs(ckpt_path, exist_ok=True)

    print(f"JaQ CPG Locomotion — CleanRL PPO")
    print(f"=" * 50)
    print(f"  Device:           {device}")
    print(f"  Seed:             {seed}")
    print(f"  Num envs:         {num_envs}")
    print(f"  Num steps/collect: {num_steps}")
    print(f"  Batch size:       {batch_size}")
    print(f"  Minibatch size:   {minibatch_size}")
    print(f"  Num minibatches:  {num_minibatches}")
    print(f"  Num updates:      {num_updates}")
    print(f"  Total timesteps:  {total_timesteps}")
    print(f"  Learning rate:    {lr}")
    print(f"  Actor obs dim:    {ACTOR_OBS_DIM}")
    print(f"  Critic obs dim:   {CRITIC_OBS_DIM}")
    print(f"  Network:          {hidden_sizes} Tanh")
    print(f"  Log dir:          {log_path}")
    print(f"  Checkpoint dir:   {ckpt_path}")

    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)

    writer = SummaryWriter(log_path)
    writer.add_text("config", str(cfg))

    print(f"\nCreating {num_envs} environments...")
    envs = CPGVecEnvWrapper(num_envs, cfg, seed=seed)
    print(f"  Observation space: {envs.single_observation_space}")
    print(f"  Action space:      {envs.single_action_space}")

    agent = AsymmetricActorCritic(
        actor_obs_dim=ACTOR_OBS_DIM,
        critic_obs_dim=CRITIC_OBS_DIM,
        action_dim=12,
        hidden_sizes=hidden_sizes,
        init_log_std=init_log_std,
    ).to(device)

    optimizer = optim.Adam(agent.parameters(), lr=lr, eps=1e-5)

    start_update = 0
    if args.resume:
        print(f"\nResuming from {args.resume}")
        ckpt = torch.load(args.resume, map_location=device, weights_only=False)
        agent.load_state_dict(ckpt['agent'])
        optimizer.load_state_dict(ckpt['optimizer'])
        start_update = ckpt.get('update', 0)
        print(f"  Resumed at update {start_update}")

    obs_buf = torch.zeros((num_steps, num_envs, CRITIC_OBS_DIM), device=device)
    actions_buf = torch.zeros((num_steps, num_envs, 12), device=device)
    logprobs_buf = torch.zeros((num_steps, num_envs), device=device)
    rewards_buf = torch.zeros((num_steps, num_envs), device=device)
    dones_buf = torch.zeros((num_steps, num_envs), device=device)
    values_buf = torch.zeros((num_steps, num_envs), device=device)

    global_step = start_update * batch_size
    start_time = time.time()

    obs_np = envs.reset(seed=seed)
    next_obs = torch.tensor(obs_np, dtype=torch.float32, device=device)
    next_done = torch.zeros(num_envs, device=device)

    print(f"\nStarting training...")
    print(f"=" * 50)

    episode_returns = []
    episode_lengths = []

    for update in range(start_update, num_updates):
        if lr_decay:
            frac = 1.0 - update / num_updates
            new_lr = lr * frac
            for pg in optimizer.param_groups:
                pg["lr"] = new_lr

        for step in range(num_steps):
            global_step += num_envs
            obs_buf[step] = next_obs
            dones_buf[step] = next_done

            with torch.no_grad():
                actor_obs = next_obs[:, :ACTOR_OBS_DIM]
                action, logprob, _, value = agent.get_action_and_value(actor_obs, next_obs)
                values_buf[step] = value.flatten()

            actions_buf[step] = action
            logprobs_buf[step] = logprob

            cpg_actions = action.cpu().numpy()
            cpg_actions = np.clip(cpg_actions, -1.0, 1.0)

            obs_np, rewards, terminateds, truncateds, infos = envs.step(cpg_actions)

            rewards_buf[step] = torch.tensor(rewards, dtype=torch.float32, device=device)
            next_obs = torch.tensor(obs_np, dtype=torch.float32, device=device)
            next_done = torch.tensor(
                np.logical_or(terminateds, truncateds), dtype=torch.float32, device=device
            )

            for i, info in enumerate(infos):
                if terminateds[i] or truncateds[i]:
                    if 'final_reward_info' in info:
                        ep_return = sum(
                            info['final_reward_info'].get(k, 0)
                            for k in ['velocity', 'yaw_rate', 'orientation',
                                       'energy', 'foot_slip', 'alive']
                        )
                    else:
                        ep_return = rewards[i]
                    episode_returns.append(ep_return)
                    episode_lengths.append(1)

        with torch.no_grad():
            actor_obs = next_obs[:, :ACTOR_OBS_DIM]
            next_value = agent.get_value(next_obs).reshape(1, -1)
            advantages = torch.zeros_like(rewards_buf, device=device)
            lastgaelam = 0

            for t in reversed(range(num_steps)):
                if t == num_steps - 1:
                    nextnonterminal = 1.0 - next_done
                    nextvalues = next_value
                else:
                    nextnonterminal = 1.0 - dones_buf[t + 1]
                    nextvalues = values_buf[t + 1]
                delta = rewards_buf[t] + gamma * nextvalues * nextnonterminal - values_buf[t]
                advantages[t] = lastgaelam = delta + gamma * gae_lambda * nextnonterminal * lastgaelam

            returns = advantages + values_buf

        b_obs = obs_buf.reshape(-1, CRITIC_OBS_DIM)
        b_actions = actions_buf.reshape(-1, 12)
        b_logprobs = logprobs_buf.reshape(-1)
        b_advantages = advantages.reshape(-1)
        b_returns = returns.reshape(-1)
        b_values = values_buf.reshape(-1)

        b_inds = np.arange(batch_size)
        clipfracs = []

        for epoch in range(num_epochs):
            np.random.shuffle(b_inds)
            for start in range(0, batch_size, minibatch_size):
                end = start + minibatch_size
                mb_inds = b_inds[start:end]

                mb_obs = b_obs[mb_inds]
                mb_actor_obs = mb_obs[:, :ACTOR_OBS_DIM]

                _, newlogprob, entropy, newvalue = agent.get_action_and_value(
                    mb_actor_obs, mb_obs, b_actions[mb_inds]
                )

                logratio = newlogprob - b_logprobs[mb_inds]
                ratio = logratio.exp()

                with torch.no_grad():
                    old_approx_kl = (-logratio).mean()
                    approx_kl = ((ratio - 1) - logratio).mean()
                    clipfracs.append(((ratio - 1.0).abs() > clip_coef).float().mean().item())

                mb_advantages = b_advantages[mb_inds]
                if norm_adv:
                    mb_advantages = (mb_advantages - mb_advantages.mean()) / (mb_advantages.std() + 1e-8)

                pg_loss1 = -mb_advantages * ratio
                pg_loss2 = -mb_advantages * torch.clamp(ratio, 1 - clip_coef, 1 + clip_coef)
                pg_loss = torch.max(pg_loss1, pg_loss2).mean()

                newvalue = newvalue.view(-1)
                v_loss = 0.5 * ((newvalue - b_returns[mb_inds]) ** 2).mean()

                entropy_loss = entropy.mean()

                loss = pg_loss - ent_coef * entropy_loss + vf_coef * v_loss

                optimizer.zero_grad()
                loss.backward()
                nn.utils.clip_grad_norm_(agent.parameters(), max_grad_norm)
                optimizer.step()

            if target_kl is not None and approx_kl > target_kl:
                break

        y_pred, y_true = b_values.cpu().numpy(), b_returns.cpu().numpy()
        var_y = np.var(y_true)
        explained_var = np.nan if var_y == 0 else 1 - np.var(y_true - y_pred) / var_y

        sps = int(global_step / (time.time() - start_time))

        writer.add_scalar("charts/learning_rate", optimizer.param_groups[0]["lr"], global_step)
        writer.add_scalar("losses/value_loss", v_loss.item(), global_step)
        writer.add_scalar("losses/policy_loss", pg_loss.item(), global_step)
        writer.add_scalar("losses/entropy", entropy_loss.item(), global_step)
        writer.add_scalar("losses/approx_kl", approx_kl.item(), global_step)
        writer.add_scalar("losses/clipfrac", np.mean(clipfracs), global_step)
        writer.add_scalar("losses/explained_variance", explained_var, global_step)
        writer.add_scalar("charts/SPS", sps, global_step)
        writer.add_scalar("charts/reward_mean", rewards_buf.mean().item(), global_step)
        writer.add_scalar("charts/reward_std", rewards_buf.std().item(), global_step)

        if episode_returns:
            writer.add_scalar("charts/episodic_return_mean", np.mean(episode_returns[-100:]), global_step)
            writer.add_scalar("charts/episodic_return_std", np.std(episode_returns[-100:]), global_step)

        if (update + 1) % 5 == 0 or update == start_update:
            print(f"  update {update+1:4d}/{num_updates} | "
                  f"step {global_step:>9d} | "
                  f"SPS {sps:>5d} | "
                  f"reward {rewards_buf.mean().item():>8.5f} | "
                  f"v_loss {v_loss.item():>8.5f} | "
                  f"pg_loss {pg_loss.item():>8.5f} | "
                  f"entropy {entropy_loss.item():>6.3f} | "
                  f"kl {approx_kl.item():.4f} | "
                  f"ev {explained_var:.3f}")

        if (update + 1) % args.save_interval == 0:
            save_path = os.path.join(ckpt_path, f"checkpoint_{update+1}.pt")
            torch.save({
                'agent': agent.state_dict(),
                'optimizer': optimizer.state_dict(),
                'update': update + 1,
                'global_step': global_step,
                'config': cfg,
            }, save_path)
            print(f"  >> Saved checkpoint: {save_path}")

    final_path = os.path.join(ckpt_path, "final.pt")
    torch.save({
        'agent': agent.state_dict(),
        'optimizer': optimizer.state_dict(),
        'update': num_updates,
        'global_step': global_step,
        'config': cfg,
    }, final_path)
    print(f"\nTraining complete. Final model: {final_path}")
    print(f"Total timesteps: {global_step}, Wall time: {time.time() - start_time:.1f}s")

    writer.close()


if __name__ == "__main__":
    main()
