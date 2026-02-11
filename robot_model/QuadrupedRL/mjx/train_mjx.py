#!/usr/bin/env python3
import argparse
import functools
import math
import os
import sys
import time
from datetime import datetime

sys.stdout.reconfigure(line_buffering=True)

import jax
from brax.training.agents.ppo import train as ppo
from brax.training.agents.ppo import networks as ppo_networks
from brax.io import model as brax_model
from flax import linen
from tensorboardX import SummaryWriter

from mjx.jaq_env import JaqCPGEnv
from mjx.jaq_direct_env import JaqDirectEnv


def progress_fn(writer, start_time, step_offset, num_steps, metrics):
    global_step = num_steps + step_offset
    for k, v in metrics.items():
        writer.add_scalar(f"training/{k}", float(v), global_step)
    elapsed = time.time() - start_time
    reward = float(metrics.get("eval/episode_reward", 0.0))
    ep_len = float(metrics.get("eval/avg_episode_length", 0.0))
    sps = float(metrics.get("training/sps", 0.0))
    print(
        f"  step {global_step:>10d} | reward {reward:>8.3f} | "
        f"ep_len {ep_len:>6.0f} | sps {sps:>6.0f} | {elapsed:>6.0f}s",
        flush=True,
    )


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--num-envs", type=int, default=4)
    parser.add_argument("--num-timesteps", type=int, default=100_000)
    parser.add_argument("--episode-length", type=int, default=1000)
    parser.add_argument("--run-name", type=str, default=None)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--learning-rate", type=float, default=3e-4)
    parser.add_argument("--entropy-cost", type=float, default=0.01)
    parser.add_argument("--discounting", type=float, default=0.99)
    parser.add_argument("--unroll-length", type=int, default=20)
    parser.add_argument("--batch-size", type=int, default=256)
    parser.add_argument("--num-minibatches", type=int, default=4)
    parser.add_argument("--num-updates-per-batch", type=int, default=4)
    parser.add_argument(
        "--reward-scaling",
        type=float,
        default=1.0,
        help="Reward scaling factor (amplifies advantage signal)",
    )
    parser.add_argument(
        "--max-grad-norm",
        type=float,
        default=None,
        help="Max gradient norm for clipping (None=disabled)",
    )
    parser.add_argument("--normalize-observations", action="store_true")
    parser.add_argument("--num-evals", type=int, default=10)
    parser.add_argument("--checkpoint-dir", type=str, default="checkpoints_mjx")
    parser.add_argument("--logdir", type=str, default="runs_mjx")
    parser.add_argument("--restore", type=str, default=None)
    parser.add_argument("--clipping-epsilon", type=float, default=0.2)
    parser.add_argument(
        "--lr-schedule",
        type=str,
        default="constant",
        choices=["constant", "linear"],
        help="Learning rate schedule: constant or linear decay",
    )
    parser.add_argument(
        "--env",
        type=str,
        default="cpg",
        choices=["cpg", "direct"],
        help="Environment type: cpg (CPG locomotion) or direct (joint control)",
    )
    parser.add_argument(
        "--terrain",
        type=str,
        default="flat",
        choices=["flat", "wave", "perlin"],
        help="Terrain type: flat (default), wave (sinusoidal), perlin (fractal noise)",
    )
    parser.add_argument(
        "--terrain-scale",
        type=float,
        default=0.03,
        help="Max terrain height in meters (default: 0.03 = 3cm)",
    )
    parser.add_argument(
        "--terrain-seed",
        type=int,
        default=0,
        help="Seed for terrain generation (perlin only)",
    )

    # Direct-env robustness and curriculum knobs.
    parser.add_argument(
        "--stop-probability",
        type=float,
        default=0.05,
        help="Probability of zero velocity command samples (default: 0.05)",
    )
    parser.add_argument(
        "--cmd-resample-time",
        type=float,
        default=4.0,
        help="Command resample period in seconds (default: 4.0)",
    )
    parser.add_argument(
        "--curriculum-steps",
        type=int,
        default=4000,
        help="Steps to ramp command/action-delay/perturb difficulty (default: 4000)",
    )
    parser.add_argument(
        "--cmd-curriculum-min-scale",
        type=float,
        default=0.35,
        help="Initial scale for command ranges at curriculum start (default: 0.35)",
    )
    parser.add_argument(
        "--perturb-curriculum-min-scale",
        type=float,
        default=0.2,
        help="Initial scale for perturbation force at curriculum start (default: 0.2)",
    )
    parser.add_argument(
        "--max-action-delay",
        type=int,
        default=2,
        help="Maximum action delay in control steps (default: 2)",
    )
    parser.add_argument(
        "--perturb-max-force",
        type=float,
        default=3.0,
        help="Maximum perturbation force in Newtons (default: 3.0)",
    )
    parser.add_argument(
        "--max-roll-deg",
        type=float,
        default=None,
        help="Termination roll limit in degrees (default: 30 flat, 40 terrain)",
    )
    parser.add_argument(
        "--max-pitch-deg",
        type=float,
        default=None,
        help="Termination pitch limit in degrees (default: 30 flat, 40 terrain)",
    )
    parser.add_argument(
        "--torso-contact-grace-steps",
        type=int,
        default=3,
        help="Terminate after this many consecutive torso-contact steps (default: 3)",
    )

    # Optional second-stage fine-tune.
    parser.add_argument(
        "--stage2-timesteps",
        type=int,
        default=0,
        help="Second-stage fine-tune timesteps (0 disables staged training)",
    )
    parser.add_argument(
        "--stage2-learning-rate",
        type=float,
        default=5e-5,
        help="Second-stage learning rate (default: 5e-5)",
    )
    parser.add_argument(
        "--stage2-entropy-cost",
        type=float,
        default=0.003,
        help="Second-stage entropy cost (default: 0.003)",
    )
    return parser.parse_args()


def main():
    args = parse_args()

    run_name = args.run_name or f"jaq_mjx_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
    log_path = os.path.join(args.logdir, run_name)
    ckpt_path = os.path.join(args.checkpoint_dir, run_name)
    os.makedirs(log_path, exist_ok=True)
    os.makedirs(ckpt_path, exist_ok=True)

    use_direct = args.env == "direct"
    env_label = "Direct Joint Control" if use_direct else "CPG Locomotion"

    if use_direct:
        max_roll_deg = (
            args.max_roll_deg
            if args.max_roll_deg is not None
            else (30.0 if args.terrain == "flat" else 40.0)
        )
        max_pitch_deg = (
            args.max_pitch_deg
            if args.max_pitch_deg is not None
            else (30.0 if args.terrain == "flat" else 40.0)
        )

    print(f"JaQ MJX {env_label} — Brax PPO")
    print("=" * 55)
    print(f"  Environment:      {args.env}")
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
    print(f"  Clipping epsilon: {args.clipping_epsilon}")
    print(f"  Reward scaling:   {args.reward_scaling}")
    print(f"  Max grad norm:    {args.max_grad_norm}")
    print(f"  LR schedule:      {args.lr_schedule}")
    print(f"  Normalize obs:    {args.normalize_observations}")
    if use_direct:
        print(f"  Terrain:          {args.terrain}")
        if args.terrain != "flat":
            print(f"  Terrain scale:    {args.terrain_scale}m")
            if args.terrain == "perlin":
                print(f"  Terrain seed:     {args.terrain_seed}")
        print(f"  Stop probability: {args.stop_probability}")
        print(f"  Cmd resample:     {args.cmd_resample_time}s")
        print(f"  Curriculum steps: {args.curriculum_steps}")
        print(f"  Cmd min scale:    {args.cmd_curriculum_min_scale}")
        print(f"  Perturb min scale:{args.perturb_curriculum_min_scale}")
        print(f"  Max action delay: {args.max_action_delay}")
        print(f"  Perturb max force:{args.perturb_max_force}N")
        print(f"  Max roll/pitch:   {max_roll_deg:.1f}/{max_pitch_deg:.1f} deg")
        print(f"  Torso grace:      {args.torso_contact_grace_steps} steps")
    if args.stage2_timesteps > 0:
        print(f"  Stage2 steps:     {args.stage2_timesteps}")
        print(f"  Stage2 lr:        {args.stage2_learning_rate}")
        print(f"  Stage2 entropy:   {args.stage2_entropy_cost}")
    print(f"  Log dir:          {log_path}")
    print(f"  Checkpoint dir:   {ckpt_path}")
    print()

    if use_direct:
        env = JaqDirectEnv(
            terrain=args.terrain,
            terrain_scale=args.terrain_scale,
            terrain_seed=args.terrain_seed,
            stop_probability=args.stop_probability,
            cmd_resample_time=args.cmd_resample_time,
            max_roll=math.radians(max_roll_deg),
            max_pitch=math.radians(max_pitch_deg),
            torso_contact_grace_steps=args.torso_contact_grace_steps,
            curriculum_steps=args.curriculum_steps,
            cmd_curriculum_min_scale=args.cmd_curriculum_min_scale,
            perturb_curriculum_min_scale=args.perturb_curriculum_min_scale,
            max_action_delay=args.max_action_delay,
            perturb_max_force=args.perturb_max_force,
        )
    else:
        env = JaqCPGEnv()

    writer = SummaryWriter(log_path)

    if use_direct:

        def network_factory(observation_size, action_size, preprocess_observations_fn):
            return ppo_networks.make_ppo_networks(
                observation_size=observation_size,
                action_size=action_size,
                preprocess_observations_fn=preprocess_observations_fn,
                policy_hidden_layer_sizes=(512, 256, 128),
                value_hidden_layer_sizes=(512, 256, 128),
                activation=linen.elu,
                policy_obs_key="state",
                value_obs_key="privileged_state",
            )

    else:

        def network_factory(observation_size, action_size, preprocess_observations_fn):
            return ppo_networks.make_ppo_networks(
                observation_size=observation_size,
                action_size=action_size,
                preprocess_observations_fn=preprocess_observations_fn,
                policy_hidden_layer_sizes=(256, 256),
                value_hidden_layer_sizes=(256, 256),
                activation=linen.tanh,
                policy_obs_key="state",
                value_obs_key="privileged_state",
            )

    if args.lr_schedule == "linear":
        # NOTE: Current Brax PPO (2025+) does jnp.array(learning_rate) for logging,
        # which crashes with optax schedule functions. The learning_rate_schedule param
        # only supports NONE and ADAPTIVE_KL. Linear decay is not natively supported.
        print("  WARNING: --lr-schedule linear not supported by current Brax version.")
        print(f"           Using constant learning rate {args.learning_rate} instead.")
        learning_rate = args.learning_rate
    else:
        learning_rate = args.learning_rate

    restore_params = None
    if args.restore:
        print(f"  Restoring from: {args.restore}", flush=True)
        restore_params = brax_model.load_params(args.restore)

    def run_stage(stage_name, num_timesteps, stage_lr, stage_entropy, stage_restore, stage_seed, step_offset):
        print(f"Starting {stage_name}...", flush=True)
        print(
            f"  timesteps={num_timesteps} lr={stage_lr} entropy={stage_entropy}",
            flush=True,
        )
        train_fn = functools.partial(
            ppo.train,
            num_timesteps=num_timesteps,
            num_evals=args.num_evals,
            episode_length=args.episode_length,
            num_envs=args.num_envs,
            learning_rate=stage_lr,
            entropy_cost=stage_entropy,
            discounting=args.discounting,
            clipping_epsilon=args.clipping_epsilon,
            unroll_length=args.unroll_length,
            batch_size=args.batch_size,
            num_minibatches=args.num_minibatches,
            num_updates_per_batch=args.num_updates_per_batch,
            normalize_observations=args.normalize_observations,
            reward_scaling=args.reward_scaling,
            max_grad_norm=args.max_grad_norm,
            seed=stage_seed,
            network_factory=network_factory,
            progress_fn=functools.partial(progress_fn, writer, time.time(), step_offset),
            restore_params=stage_restore,
        )
        start = time.time()
        _, stage_params, stage_metrics = train_fn(environment=env)
        elapsed = time.time() - start
        print(f"\n{stage_name} complete in {elapsed:.1f}s", flush=True)
        print(f"  {stage_name} metrics: {stage_metrics}", flush=True)
        return stage_params, stage_metrics

    params, metrics = run_stage(
        stage_name="Stage 1",
        num_timesteps=args.num_timesteps,
        stage_lr=learning_rate,
        stage_entropy=args.entropy_cost,
        stage_restore=restore_params,
        stage_seed=args.seed,
        step_offset=0,
    )

    if args.stage2_timesteps > 0:
        stage1_path = os.path.join(ckpt_path, "stage1_model")
        brax_model.save_params(stage1_path, params)
        print(f"  Saved stage1 params: {stage1_path}", flush=True)
        params, metrics = run_stage(
            stage_name="Stage 2",
            num_timesteps=args.stage2_timesteps,
            stage_lr=args.stage2_learning_rate,
            stage_entropy=args.stage2_entropy_cost,
            stage_restore=params,
            stage_seed=args.seed + 1,
            step_offset=args.num_timesteps,
        )

    print(f"\nTraining complete. Final metrics: {metrics}", flush=True)

    model_path = os.path.join(ckpt_path, "final_model")
    brax_model.save_params(model_path, params)
    print(f"  Saved params: {model_path}", flush=True)

    writer.close()


if __name__ == "__main__":
    main()
