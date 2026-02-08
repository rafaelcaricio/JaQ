#!/usr/bin/env python3
import argparse
import functools
import os
import time
from datetime import datetime

import jax
import jax.numpy as jnp
from brax.training.agents.ppo import train as ppo
from brax.training.agents.ppo import networks as ppo_networks
from brax.io import model as brax_model
from flax import linen
from tensorboardX import SummaryWriter

from mjx.jaq_env import JaqCPGEnv


def progress_fn(writer, start_time, num_steps, metrics):
    for k, v in metrics.items():
        writer.add_scalar(f"training/{k}", float(v), num_steps)
    elapsed = time.time() - start_time
    reward = float(metrics.get("eval/episode_reward", 0.0))
    ep_len = float(metrics.get("eval/avg_episode_length", 0.0))
    sps = float(metrics.get("training/sps", 0.0))
    print(f"  step {num_steps:>10d} | reward {reward:>8.3f} | ep_len {ep_len:>6.0f} | sps {sps:>6.0f} | {elapsed:>6.0f}s")


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--num-envs", type=int, default=4)
    parser.add_argument("--num-timesteps", type=int, default=100_000)
    parser.add_argument("--episode-length", type=int, default=1000)
    parser.add_argument("--run-name", type=str, default=None)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--entropy-cost", type=float, default=0.01)
    parser.add_argument("--discounting", type=float, default=0.97)
    parser.add_argument("--unroll-length", type=int, default=20)
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--num-minibatches", type=int, default=4)
    parser.add_argument("--num-updates-per-batch", type=int, default=4)
    parser.add_argument("--normalize-observations", action="store_true")
    parser.add_argument("--num-evals", type=int, default=10)
    parser.add_argument("--checkpoint-dir", type=str, default="checkpoints_mjx")
    parser.add_argument("--logdir", type=str, default="runs_mjx")
    parser.add_argument("--restore", type=str, default=None)
    return parser.parse_args()


def main():
    args = parse_args()

    run_name = args.run_name or f"jaq_mjx_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    log_path = os.path.join(args.logdir, run_name)
    ckpt_path = os.path.join(args.checkpoint_dir, run_name)
    os.makedirs(log_path, exist_ok=True)
    os.makedirs(ckpt_path, exist_ok=True)

    print(f"JaQ MJX CPG Locomotion — Brax PPO")
    print(f"=" * 55)
    print(f"  Backend:          JAX {jax.__version__} ({jax.default_backend()})")
    print(f"  Num envs:         {args.num_envs}")
    print(f"  Num timesteps:    {args.num_timesteps}")
    print(f"  Episode length:   {args.episode_length}")
    print(f"  Seed:             {args.seed}")
    print(f"  Learning rate:    {args.learning_rate}")
    print(f"  Entropy cost:     {args.entropy_cost}")
    print(f"  Discounting:      {args.discounting}")
    print(f"  Unroll length:    {args.unroll_length}")
    print(f"  Batch size:       {args.batch_size}")
    print(f"  Num minibatches:  {args.num_minibatches}")
    print(f"  Normalize obs:    {args.normalize_observations}")
    print(f"  Log dir:          {log_path}")
    print(f"  Checkpoint dir:   {ckpt_path}")
    print()

    env = JaqCPGEnv()

    writer = SummaryWriter(log_path)

    def network_factory(observation_size, action_size, preprocess_observations_fn):
        return ppo_networks.make_ppo_networks(
            observation_size=observation_size,
            action_size=action_size,
            preprocess_observations_fn=preprocess_observations_fn,
            policy_hidden_layer_sizes=(256, 256),
            value_hidden_layer_sizes=(256, 256),
            activation=linen.tanh,
            policy_obs_key='state',
            value_obs_key='privileged_state',
        )

    train_fn = functools.partial(
        ppo.train,
        num_timesteps=args.num_timesteps,
        num_evals=args.num_evals,
        episode_length=args.episode_length,
        num_envs=args.num_envs,
        learning_rate=args.learning_rate,
        entropy_cost=args.entropy_cost,
        discounting=args.discounting,
        unroll_length=args.unroll_length,
        batch_size=args.batch_size,
        num_minibatches=args.num_minibatches,
        num_updates_per_batch=args.num_updates_per_batch,
        normalize_observations=args.normalize_observations,
        seed=args.seed,
        network_factory=network_factory,
        progress_fn=functools.partial(progress_fn, writer, time.time()),
        restore_checkpoint_path=args.restore,
    )

    print("Starting training...")
    start = time.time()
    make_inference_fn, params, metrics = train_fn(environment=env)
    elapsed = time.time() - start

    print(f"\nTraining complete in {elapsed:.1f}s")
    print(f"  Final metrics: {metrics}")

    model_path = os.path.join(ckpt_path, "final_model")
    brax_model.save_params(model_path, params)
    print(f"  Saved params: {model_path}")

    writer.close()


if __name__ == "__main__":
    main()
