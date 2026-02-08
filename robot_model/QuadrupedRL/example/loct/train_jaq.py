#!/usr/bin/env python3
"""
Training script for JaQ quadruped robot using PPO with Tianshou 2.0.

Optimized for Apple Silicon (M1/M2/M3) Macs with MPS GPU acceleration.

Usage:
    cd QuadrupedRL
    PYTHONPATH=./ python example/loct/train_jaq.py \
        --task example/jaq_loct.yaml --run-name jaq_v1

Note: Uses DummyVectorEnv because dm_control physics objects cannot be pickled
for SubprocVectorEnv. Environment simulation runs on CPU while neural network
training runs on MPS GPU.
"""
import argparse
import datetime
import os
import pprint
import platform

import numpy as np
import torch
import yaml
from torch import nn
from torch.distributions import Distribution, Independent, Normal

from tianshou.algorithm import PPO
from tianshou.algorithm.modelfree.reinforce import ProbabilisticActorPolicy
from tianshou.algorithm.optim import AdamOptimizerFactory, LRSchedulerFactoryLinear
from tianshou.data import Collector, CollectStats, ReplayBuffer, VectorReplayBuffer
from tianshou.env import DummyVectorEnv
from tianshou.highlevel.logger import LoggerFactoryDefault
from tianshou.trainer import OnPolicyTrainerParams
from tianshou.utils.net.common import ActorCritic, Net
from tianshou.utils.net.continuous import ContinuousActorProbabilistic, ContinuousCritic


def get_device():
    """Get the best available device for training."""
    if torch.cuda.is_available():
        return "cuda"
    elif torch.backends.mps.is_available() and torch.backends.mps.is_built():
        return "mps"
    return "cpu"


def make_jaq_env(cfg, train=True):
    """Create a JaQ environment with MuJoCo backend."""
    import qdpgym
    qdpgym.sim_engine = qdpgym.Sim.MUJOCO

    from qdpgym import sim
    from qdpgym.tasks import loct

    torch.set_num_threads(1)

    robot = sim.Jaq(500, 'pd', noisy=train)
    task = loct.LocomotionV0()

    if cfg['terrain'] == 'plain':
        arena = sim.Plain(size=10)
    elif cfg['terrain'] == 'hills':
        arena = sim.Hills(10, 0.1, (0.05, 2))
    else:
        raise ValueError(f'Unknown terrain `{cfg["terrain"]}`')

    task.add_hook(loct.RandomRotationCommanderHook())

    for reward, weight in cfg['reward_cfg'].items():
        task.add_reward(reward, weight)

    if 'reward_coeff' in cfg:
        task.set_reward_coeff(cfg['reward_coeff'])

    return sim.QuadrupedEnv(robot, arena, task)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Train JaQ quadruped with PPO (optimized for Apple Silicon)"
    )
    parser.add_argument("--task", type=str, required=True, help="Path to task YAML config")
    parser.add_argument("--seed", type=int, default=0)
    # Larger buffer for M1's 64GB unified memory
    parser.add_argument("--buffer-size", type=int, default=65536)
    parser.add_argument("--lr", type=float, default=3e-4)
    parser.add_argument("--gamma", type=float, default=0.99)
    parser.add_argument("--epoch", type=int, default=100)
    parser.add_argument("--epoch-num-steps", type=int, default=30000)
    # Larger collection steps to amortize environment overhead
    parser.add_argument("--collection-step-num-env-steps", type=int, default=4096)
    parser.add_argument("--update-step-num-repetitions", type=int, default=10)
    # Larger batch size for GPU efficiency
    parser.add_argument("--batch-size", type=int, default=512)
    # More parallel environments (M1 Pro has 8 performance cores)
    parser.add_argument("--training-num", type=int, default=16)
    parser.add_argument("--test-num", type=int, default=4)

    # PPO hyperparameters
    parser.add_argument("--vf-coef", type=float, default=0.25)
    parser.add_argument("--ent-coef", type=float, default=0.0)
    parser.add_argument("--gae-lambda", type=float, default=0.95)
    parser.add_argument("--max-grad-norm", type=float, default=0.5)
    parser.add_argument("--eps-clip", type=float, default=0.2)
    parser.add_argument("--return-scaling", action="store_true", default=True)
    parser.add_argument("--lr-decay", action="store_true", default=True)
    parser.add_argument("--logdir", type=str, default="log")
    # Auto-detect best device (MPS for Apple Silicon)
    parser.add_argument("--device", type=str, default=None)
    parser.add_argument("--run-name", type=str, required=True)
    parser.add_argument("--resume-path", type=str, default=None)
    parser.add_argument("--wandb-project", type=str, default="jaq-loct")
    parser.add_argument("--logger-type", type=str, default="tensorboard", choices=["tensorboard", "wandb"])
    return parser.parse_args()


def main():
    args = parse_args()

    # Auto-detect device if not specified
    if args.device is None:
        args.device = get_device()

    print(f"Platform: {platform.platform()}")
    print(f"PyTorch version: {torch.__version__}")
    print(f"Training device: {args.device}")
    if args.device == "mps":
        print("Using Apple Metal Performance Shaders (MPS) for GPU acceleration")

    with open(args.task, encoding='utf-8') as f:
        task_cfg = yaml.load(f, Loader=yaml.SafeLoader)

    # Create environments
    print(f"Creating {args.training_num} training environments...")
    env = make_jaq_env(task_cfg)

    train_envs = DummyVectorEnv([
        lambda cfg=task_cfg: make_jaq_env(cfg, train=True)
        for _ in range(args.training_num)
    ])
    test_envs = DummyVectorEnv([
        lambda cfg=task_cfg: make_jaq_env(cfg, train=False)
        for _ in range(args.test_num)
    ])
    print(f"Created {len(train_envs)} training + {len(test_envs)} test environments")

    state_shape = env.observation_space.shape
    action_shape = env.action_space.shape
    max_action = env.action_space.high[0]
    print(f"Observations shape: {state_shape}")
    print(f"Actions shape: {action_shape}")
    print(f"Max action: {max_action}")
    print(f"Batch size: {args.batch_size}, Buffer size: {args.buffer_size}")

    # Seed
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)

    # Build networks
    hidden_sizes = [256, 256]

    # Build networks on CPU first for initialization (MPS doesn't support linalg_qr)
    net_a = Net(
        state_shape=state_shape,
        hidden_sizes=hidden_sizes,
        activation=nn.Tanh,
    )
    actor = ContinuousActorProbabilistic(
        preprocess_net=net_a,
        action_shape=action_shape,
        unbounded=True,
    )

    net_c = Net(
        state_shape=state_shape,
        hidden_sizes=hidden_sizes,
        activation=nn.Tanh,
    )
    critic = ContinuousCritic(preprocess_net=net_c)

    actor_critic = ActorCritic(actor, critic)

    # Initialize weights on CPU (orthogonal init uses QR decomposition not available on MPS)
    torch.nn.init.constant_(actor.sigma_param, -0.5)
    for m in actor_critic.modules():
        if isinstance(m, torch.nn.Linear):
            torch.nn.init.orthogonal_(m.weight, gain=np.sqrt(2))
            torch.nn.init.zeros_(m.bias)
    # Policy layer scaling
    for m in actor.mu.modules():
        if isinstance(m, torch.nn.Linear):
            torch.nn.init.zeros_(m.bias)
            m.weight.data.copy_(0.01 * m.weight.data)

    # Move to target device after initialization
    actor = actor.to(args.device)
    critic = critic.to(args.device)

    # Optimizer
    optim = AdamOptimizerFactory(lr=args.lr)
    if args.lr_decay:
        optim.with_lr_scheduler_factory(
            LRSchedulerFactoryLinear(
                max_epochs=args.epoch,
                epoch_num_steps=args.epoch_num_steps,
                collection_step_num_env_steps=args.collection_step_num_env_steps,
            )
        )

    # Distribution function
    def dist_fn(loc_scale: tuple[torch.Tensor, torch.Tensor]) -> Distribution:
        loc, scale = loc_scale
        return Independent(Normal(loc, scale), 1)

    # Create policy
    policy = ProbabilisticActorPolicy(
        actor=actor,
        dist_fn=dist_fn,
        action_scaling=True,
        action_bound_method="clip",
        action_space=env.action_space,
    )

    # Create PPO algorithm
    algorithm = PPO(
        policy=policy,
        critic=critic,
        optim=optim,
        gamma=args.gamma,
        gae_lambda=args.gae_lambda,
        max_grad_norm=args.max_grad_norm,
        vf_coef=args.vf_coef,
        ent_coef=args.ent_coef,
        return_scaling=args.return_scaling,
        eps_clip=args.eps_clip,
        value_clip=True,
        advantage_normalization=False,
        recompute_advantage=True,
    )

    # Load checkpoint if resuming
    if args.resume_path:
        ckpt = torch.load(args.resume_path, map_location=args.device)
        algorithm.load_state_dict(ckpt["model"])
        print(f"Loaded agent from: {args.resume_path}")

    # Create collectors
    buffer: VectorReplayBuffer | ReplayBuffer
    if args.training_num > 1:
        buffer = VectorReplayBuffer(args.buffer_size, len(train_envs))
    else:
        buffer = ReplayBuffer(args.buffer_size)

    training_collector = Collector[CollectStats](
        algorithm, train_envs, buffer, exploration_noise=True
    )
    test_collector = Collector[CollectStats](algorithm, test_envs)

    # Setup logging
    now = datetime.datetime.now().strftime("%y%m%d-%H%M%S")
    log_name = os.path.join("jaq", "ppo", str(args.seed), now)
    log_path = os.path.join(args.logdir, log_name)
    os.makedirs(log_path, exist_ok=True)

    logger_factory = LoggerFactoryDefault()
    if args.logger_type == "wandb":
        logger_factory.logger_type = "wandb"
        logger_factory.wandb_project = args.wandb_project
    else:
        logger_factory.logger_type = "tensorboard"

    logger = logger_factory.create_logger(
        log_dir=log_path,
        experiment_name=args.run_name,
        run_id=None,
        config_dict=vars(args),
    )

    def save_best_fn(policy) -> None:
        state = {"model": policy.state_dict()}
        torch.save(state, os.path.join(log_path, "policy.pth"))
        print(f"Saved best policy to {log_path}/policy.pth")

    # Train
    result = algorithm.run_training(
        OnPolicyTrainerParams(
            training_collector=training_collector,
            test_collector=test_collector,
            max_epochs=args.epoch,
            epoch_num_steps=args.epoch_num_steps,
            update_step_num_repetitions=args.update_step_num_repetitions,
            test_step_num_episodes=args.test_num,
            batch_size=args.batch_size,
            collection_step_num_env_steps=args.collection_step_num_env_steps,
            save_best_fn=save_best_fn,
            logger=logger,
            test_in_training=False,
        )
    )
    pprint.pprint(result)

    # Final evaluation
    test_envs.seed(args.seed)
    test_collector.reset()
    collector_stats = test_collector.collect(n_episode=args.test_num)
    print(f"Final evaluation: {collector_stats}")


if __name__ == "__main__":
    main()
