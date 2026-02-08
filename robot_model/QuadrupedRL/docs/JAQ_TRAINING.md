# JaQ Robot RL Training Guide

Train a locomotion policy for the JaQ quadruped robot using PPO reinforcement learning with MuJoCo simulation.

## Quick Start

```bash
cd /Users/rafaelcaricio/development/JaQ_robotdog/robot_model/QuadrupedRL
source /Users/rafaelcaricio/development/JaQ_robotdog/.venv/bin/activate

PYTHONPATH=./ python example/loct/train_jaq.py \
    --task example/jaq_loct.yaml \
    --run-name jaq_v1
```

## Prerequisites

### 1. Install Dependencies

```bash
cd /Users/rafaelcaricio/development/JaQ_robotdog/robot_model/QuadrupedRL
source /Users/rafaelcaricio/development/JaQ_robotdog/.venv/bin/activate

# Core dependencies
pip install torch numpy scipy

# RL framework - Tianshou 2.0+ REQUIRED (gymnasium API)
pip install "tianshou>=2.0"
pip install gymnasium

# MuJoCo simulation
pip install mujoco dm_control

# Additional dependencies
pip install imageio scikit-learn rtree pyyaml tensorboard
```

**Important**: This codebase requires:
- **Tianshou >= 2.0.0** (old 0.5.x API is not compatible)
- **gymnasium** (replaces the deprecated `gym` package)
- **Python 3.9+**

### 2. Weights & Biases Setup (Optional)

For experiment tracking with W&B:
```bash
pip install wandb
wandb login
```

By default, training uses TensorBoard. To use W&B:
```bash
--logger-type wandb
```

## Training

### Full Training Command

```bash
PYTHONPATH=./ python example/loct/train_jaq.py \
    --task example/jaq_loct.yaml \
    --epoch 100 \
    --epoch-num-steps 30000 \
    --collection-step-num-env-steps 4096 \
    --batch-size 512 \
    --training-num 16 \
    --lr 3e-4 \
    --run-name jaq_v1
```

### Command Line Parameters

| Parameter | Default | Description |
|-----------|---------|-------------|
| `--task` | Required | Path to task YAML config |
| `--run-name` | Required | Name for this training run |
| `--epoch` | 100 | Total training epochs |
| `--epoch-num-steps` | 30000 | Environment steps per epoch |
| `--collection-step-num-env-steps` | 4096 | Steps collected before each update |
| `--update-step-num-repetitions` | 10 | PPO update iterations per collection |
| `--batch-size` | 512 | Mini-batch size for PPO |
| `--buffer-size` | 65536 | Replay buffer size |
| `--training-num` | 16 | Parallel training environments |
| `--test-num` | 4 | Parallel test environments |
| `--lr` | 3e-4 | Learning rate |
| `--gamma` | 0.99 | Discount factor |
| `--gae-lambda` | 0.95 | GAE lambda |
| `--device` | auto | Device: `mps`, `cuda`, or `cpu` (auto-detected) |
| `--logger-type` | tensorboard | Logger: `tensorboard` or `wandb` |
| `--resume-path` | None | Checkpoint path to resume from |

### Resume Training

```bash
PYTHONPATH=./ python example/loct/train_jaq.py \
    --task example/jaq_loct.yaml \
    --run-name jaq_v1_continued \
    --resume-path log/jaq/ppo/0/<timestamp>/policy.pth
```

## Configuration

### Task Configuration (`example/jaq_loct.yaml`)

```yaml
terrain: plain  # Options: plain, hills

reward_coeff: 0.05
reward_cfg:
  LinearVelocityReward: 0.34    # Forward velocity reward
  RotationReward: 0.24          # Turning command reward
  VerticalLinearPenalty: 0.04   # Vertical movement penalty
  RollPitchRatePenalty: 0.04    # Body oscillation penalty
  BodyPosturePenalty: 0.04      # Tilted posture penalty
  FootSlipPenalty: 0.04         # Foot slipping penalty
  BodyCollisionPenalty: 0.04    # Body-ground contact penalty
  JointConstraintPenalty: 0.04  # Joint limit violation penalty
  TorquePenalty: 0.02           # High torque penalty
  JointMotionPenalty: 0.04      # Jerky motion penalty
  ActionSmoothnessReward: 0.04  # Smooth action reward
  ClearanceOverTerrainReward: 0.02  # Foot clearance reward
```

## Output

Training saves checkpoints to:
```
log/jaq/ppo/<seed>/<timestamp>/
├── policy.pth        # Best policy
├── events.out.*      # TensorBoard logs
└── ...
```

View training progress with TensorBoard:
```bash
tensorboard --logdir log/
```

## Visualization

### Test Environment Manually

```python
import qdpgym
qdpgym.sim_engine = qdpgym.Sim.MUJOCO

from qdpgym import sim
from qdpgym.tasks import loct
import numpy as np

# Create environment
robot = sim.Jaq(500, 'pd', noisy=False)
arena = sim.Plain(size=10)
task = loct.LocomotionV0()
task.add_hook(loct.RandomRotationCommanderHook())
task.add_reward('LinearVelocityReward', 0.34)

env = sim.QuadrupedEnv(robot, arena, task)

# Run simulation (gymnasium API)
obs, info = env.reset()
for _ in range(100):
    action = np.zeros(12)  # or your policy
    obs, reward, terminated, truncated, info = env.step(action)
    if terminated or truncated:
        obs, info = env.reset()
```

## JaQ Robot Specs

| Parameter | Value |
|-----------|-------|
| Mass | ~1.23 kg |
| Link Lengths | hip=48mm, thigh=112mm, calf=112mm |
| Stance Height | 200mm |
| Joints | 12 (3 per leg × 4 legs) |
| Joint Limits | hip: ±1.0 rad, thigh: ±1.5 rad, calf: -2.5 to -0.3 rad |
| Torque Limits | ±10 Nm |
| Control Freq | 500 Hz (sim), 50 Hz (policy) |

## Architecture

The training uses **Tianshou 2.0** with the following components:

- **Algorithm**: PPO (Proximal Policy Optimization)
- **Actor Network**: MLP [256, 256] → Gaussian policy
- **Critic Network**: MLP [256, 256] → Value function
- **Environment**: MuJoCo via dm_control with **gymnasium** API
- **Parallelization**: DummyVectorEnv (dm_control doesn't support multiprocessing)
- **Device**: Auto-detected (MPS for Apple Silicon, CUDA for NVIDIA, CPU fallback)

### API Migration Notes (v2025-01)

This codebase has been migrated from the legacy gym API to **gymnasium** and upgraded from Tianshou 0.5.1 to **Tianshou 2.0.0**:

| Component | Old (gym + Tianshou 0.5.1) | New (gymnasium + Tianshou 2.0) |
|-----------|---------------------------|-------------------------------|
| Environment import | `import gym` | `import gymnasium as gym` |
| Step returns | 4-tuple `(obs, reward, done, info)` | 5-tuple `(obs, reward, terminated, truncated, info)` |
| Reset returns | `obs` | `(obs, info)` |
| Policy class | `PPOPolicy` | `algorithm.PPO` |
| Trainer | `onpolicy_trainer` | `algorithm.run_training(OnPolicyTrainerParams(...))` |
| Distribution function | `dist_fn(loc, scale)` | `dist_fn((loc, scale))` - takes tuple |

## Troubleshooting

### GPU Not Being Utilized (Apple Silicon MPS)

**Current Limitation**: While MPS (Metal Performance Shaders) is auto-detected on Apple Silicon, GPU utilization may be low during training. This is because:

1. **DummyVectorEnv runs environments sequentially on CPU** - dm_control physics simulation cannot run on GPU and environments run one at a time
2. **Neural network operations are small** - The forward/backward passes on the actor-critic networks are fast relative to environment stepping
3. **Most time is spent in MuJoCo physics** - This is CPU-bound and cannot easily be GPU-accelerated

**Possible Future Improvements**:
- Migrate to Isaac Lab (NVIDIA) or Isaac Gym for GPU-accelerated physics
- Use a different physics engine that supports GPU simulation
- Implement neural network inference batching more aggressively

To verify device detection, check training startup output:
```
Platform: macOS-15.5-arm64-arm-64bit
PyTorch version: 2.9.1
Training device: mps
Using Apple Metal Performance Shaders (MPS) for GPU acceleration
```

### MPS Initialization Errors

MPS doesn't support `linalg_qr` used in orthogonal initialization. Networks are initialized on CPU first, then moved to MPS. If you see QR-related errors, force CPU:
```bash
--device cpu
```

### Slow Training

Increasing `--training-num` has limited effect due to DummyVectorEnv running sequentially. Try:
```bash
--training-num 32 --batch-size 1024 --collection-step-num-env-steps 8192
```

### Robot Falls Immediately

This is normal for random initial policy. After a few epochs, the robot should learn to stand.

Increase posture penalty if needed:
```yaml
BodyPosturePenalty: 0.08
```

### dm_control Pickling Error

dm_control physics objects cannot be pickled, so SubprocVectorEnv won't work.
The training script uses DummyVectorEnv which runs environments sequentially.
This is a known limitation of dm_control - consider migrating to Isaac Lab for true parallel training.
