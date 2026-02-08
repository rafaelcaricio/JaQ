# MJX GPU Training — Setup & Run Guide

## What This Is

JaQ quadruped robot RL training using MuJoCo MJX (JAX GPU backend) + Brax PPO.
The pipeline is fully built and verified on macOS CPU. This guide is for running
full-scale training on a Linux desktop with an NVIDIA RTX 4060 GPU.

## Current State

- All code is in `robot_model/QuadrupedRL/mjx/`
- 1M-step CPU training verified: reward 3.9 → 13.8, robot balances for full episodes
- Robot does NOT yet walk — needs 10-100M+ GPU steps for velocity reward to dominate
- Stance config: upright posture (thigh=0.15, calf=-0.3), torso ~17cm above floor

## Setup on Linux (NVIDIA GPU)

```bash
# 1. Clone and enter the project
git clone git@github.com:rafaelcaricio/caramelo_robot.git
cd caramelo_robot

# 2. Create Python 3.12 venv (MuJoCo doesn't support 3.13t)
python3.12 -m venv .venv
source .venv/bin/activate

# 3. Install JAX with CUDA support (check https://jax.readthedocs.io for latest)
pip install jax[cuda12]

# 4. Install remaining dependencies
pip install mujoco mujoco-mjx brax ml-collections tensorboardX

# 5. Verify GPU is detected
python -c "import jax; print(jax.devices())"
# Should show: [CudaDevice(id=0)]
```

## Run Training

```bash
cd robot_model/QuadrupedRL

# Full GPU training (target: 100M steps, ~2048 parallel envs)
PYTHONPATH=./ PYTHONUNBUFFERED=1 python mjx/train_mjx.py \
  --num-envs 2048 \
  --num-timesteps 100000000 \
  --episode-length 1000 \
  --batch-size 1024 \
  --unroll-length 20 \
  --num-minibatches 32 \
  --num-updates-per-batch 4 \
  --num-evals 50 \
  --normalize-observations \
  --run-name jaq_gpu_v1

# Monitor with TensorBoard
tensorboard --logdir runs_mjx/
```

### Scaling Notes

- Start with `--num-envs 512` to verify GPU memory fits, then scale to 2048
- `--normalize-observations` is recommended for GPU (JIT compile is ~60s on GPU vs 10+ min on CPU)
- `--batch-size` should be `num-envs * unroll-length / num-minibatches` or close to it
- Expected GPU SPS: 50,000-200,000+ (vs 813 on CPU)
- 100M steps at 100K SPS ≈ 17 minutes

### Hyperparameter Tuning

If the robot learns to stand but not walk after 10M+ steps, try:
- Increase velocity reward weight (currently 0.35) in `robot_model/QuadrupedRL/mjx/jaq_env.py` REWARD_WEIGHTS
- Decrease alive reward weight (currently 0.10) to stop rewarding passive standing
- Increase `--entropy-cost` (currently 0.01) to encourage exploration
- Try `--learning-rate 1e-4` for more stable late-stage learning

## Evaluate

```bash
# Headless evaluation (stats only)
PYTHONPATH=./ python mjx/evaluate_mjx.py \
  --checkpoint checkpoints_mjx/jaq_gpu_v1/final_model \
  --episodes 10 --max-steps 1000

# With viewer (if display available)
PYTHONPATH=./ python mjx/evaluate_mjx.py \
  --checkpoint checkpoints_mjx/jaq_gpu_v1/final_model \
  --viewer

# Test specific velocity command
PYTHONPATH=./ python mjx/evaluate_mjx.py \
  --checkpoint checkpoints_mjx/jaq_gpu_v1/final_model \
  --cmd 0.3 0.0 0.0 --viewer
```

## Architecture Overview

```
Policy (JAX/Flax, 60-dim → 256 → 256 → 12-dim)
    ↓ 12 CPG parameters (freq offsets, strides, step heights)
CPG Module (pure JAX, inside env.step)
    ↓ 12 joint angle targets
MJX Physics (GPU, N parallel envs)
    ↓ sensor data
Observation (60-dim actor / 107-dim critic) + 6-term Reward
    ↓
Brax PPO (asymmetric actor-critic)
```

### Key Files

| File | Purpose |
|------|---------|
| `robot_model/QuadrupedRL/mjx/jaq_env.py` | Brax PipelineEnv: obs, reward, reset, step, CPG integration |
| `robot_model/QuadrupedRL/mjx/cpg_jax.py` | Pure JAX CPG oscillator + trajectory (JIT-compatible) |
| `robot_model/QuadrupedRL/mjx/train_mjx.py` | Brax PPO training entry point |
| `robot_model/QuadrupedRL/mjx/evaluate_mjx.py` | Headless stats + MuJoCo viewer evaluation |
| `robot_model/QuadrupedRL/mjx/xmls/jaq_mjx.xml` | MJX robot model (primitive collision geoms) |
| `robot_model/QuadrupedRL/mjx/xmls/scene_mjx.xml` | Scene: robot + floor + sensors |

### Reward Terms (in robot_model/QuadrupedRL/mjx/jaq_env.py)

| Term | Weight | What It Rewards |
|------|--------|-----------------|
| velocity | 0.35 | Tracking commanded linear velocity |
| yaw_rate | 0.20 | Tracking commanded yaw rate |
| orientation | 0.15 | Staying upright (low roll/pitch) |
| energy | 0.10 | Low actuator torques |
| foot_slip | 0.10 | Feet not sliding during ground contact |
| alive | 0.10 | Not falling over |

Global coefficient: 0.05 (multiplies total reward)

### Observation Space

- **Actor (60-dim)**: cmd(3), projected_gravity(3), gyro(3), velocimeter(3), joint_pos_error(12), joint_vel(12), last_action(12), sin/cos(phases)(8), frequencies(4)
- **Critic (107-dim)**: actor_obs(60) + foot_contacts(4) + foot_forces(12) + height(1) + foot_positions(12) + base_linvel(3) + roll_pitch(2) + torso_contact(1) + torques(12)

## Known Quirks

1. **framequat sensor is wrong**: The `body_quat` framequat sensor returns a 90-deg rotated quaternion (CAD export artifact). Code uses `pipeline_state.q[3:7]` (freejoint quat) instead.

2. **MJX contact buffer**: Pre-allocated with ALL potential pairs. Filter by `contact.dist < 0` for actual contacts. Without this filter, torso always reads as "in contact".

3. **healthy_z_range is (-0.2, 0.35)**: Robot spawns at q[2]=0.25 and settles to ~-0.038. The range must accommodate the initial drop.

4. **mujoco-playground**: NOT available as pip package. We use Brax's `PipelineEnv` directly.

## After Training

Once a good policy is trained (robot walks forward on command):
1. Export the checkpoint
2. Copy to macOS for viewer rendering: `evaluate_mjx.py --checkpoint PATH --viewer`
3. Next milestone: sim-to-real transfer to the physical JaQ robot via the robot-firmware
