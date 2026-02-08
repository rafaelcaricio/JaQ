# Quadruped Locomotion Reinforcement Learning

This is an environment for learning quadrupedal locomotion depending on
either [bullet physics engine](https://github.com/bulletphysics/bullet3)
or [mujoco](https://github.com/deepmind/mujoco) and
[dm_control](https://github.com/deepmind/dm_control), containing

- Interfaces of quadruped states, creating terrain from elevation maps and environmental states
- Motor identification, i.e. Actuator Network
- Curriculum learning on disturbance and terrain
- Abundant command, force, torque, terrain and trajectory visualization

[tianshou](https://github.com/thu-ml/tianshou) is used for training in
the legacy examples. The CPG locomotion pipeline uses a self-contained
CleanRL PPO implementation.

[//]: # (- Imitation Learning from privileged teacher to proprioceptive student)

<div align=center>
<img src="resources/lin.gif" alt="linear" style=" zoom:100%;" />
<img src="resources/rot.gif" alt="rotate" style=" zoom:100%;" />
</div>

## Supported Robots

| Robot | Simulator | Status |
|-------|-----------|--------|
| Aliengo | PyBullet | Supported |
| JaQ | MuJoCo | Supported |

## Requirements

- `python>=3.9`
- `torch>=2.0`
- `numpy`, `scipy`, `pyyaml`
- For MuJoCo: `mujoco`, `dm_control`, `gymnasium`
- For PyBullet: `pybullet>=3.2`
- For TensorBoard logging: `tensorboard`

## CPG Locomotion (JaQ)

The primary training pipeline for JaQ uses a Central Pattern Generator (CPG) combined with PPO reinforcement learning. The policy outputs CPG parameters (frequency offsets, stride amplitudes, step heights), and the CPG module converts these into joint angle targets via analytical IK.

### Architecture

```
Velocity Command (vx, vy, yaw_rate)
        |
        v
+------------------+     +------------------+     +---------------------+
|   RL Policy      | --> |   CPG Module     | --> |  qdpgym Environment |
|   (Actor MLP)    |     |   (Phase Osc.)   |     |  (MuJoCo + JaQ)    |
|  Input: 60 dims  |     |  Input: 12 CPG   |     |  Input: 12 joint   |
|  Output: 12 CPG  |     |    parameters    |     |    angle targets   |
|    parameters    |     |  Output: 12 joint |     |  Output: obs, rew  |
+------------------+     +------------------+     +---------------------+
```

Key design choices:
- **Asymmetric actor-critic**: actor sees 60 dims (hardware-available sensors), critic sees 107 dims (+ privileged sim data like foot contacts, forces, true velocity)
- **CPG oscillators**: 4 coupled phase oscillators with trot coupling matrix ensure rhythmic gaits
- **6-term reward**: velocity tracking (0.35), yaw rate (0.20), orientation (0.15), energy (0.10), foot slip (0.10), alive bonus (0.10)

### Quick Start

```bash
cd robot_model/QuadrupedRL
source ../../.venv/bin/activate

# Train
PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml --run-name jaq_v1

# Evaluate (headless)
PYTHONPATH=./ python evaluate_cpg.py --checkpoint checkpoints/jaq_v1/final.pt

# Evaluate (visual, macOS Apple Silicon)
PYTHONPATH=./ ../../.venv/bin/mjpython evaluate_cpg.py \
    --checkpoint checkpoints/jaq_v1/final.pt --viewer

# CPG demo without RL (from robot_model/ directory)
cd ..
../../.venv/bin/mjpython QuadrupedRL/cpg_demo.py
```

### Training Parameters

All hyperparameters live in `configs/jaq_cpg_flat.yaml`. Key settings:

| Parameter | Default | Description |
|-----------|---------|-------------|
| `num_envs` | 16 | Parallel environments |
| `num_steps` | 4096 | Steps per collection rollout |
| `minibatch_size` | 512 | PPO minibatch size |
| `learning_rate` | 3e-4 | With linear decay |
| `num_epochs` | 10 | PPO update epochs per rollout |
| `gamma` | 0.99 | Discount factor |
| `gae_lambda` | 0.95 | GAE lambda |
| `clip_coef` | 0.2 | PPO clip coefficient |

Override via CLI:
```bash
PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml \
    --num-envs 8 --total-timesteps 8000000
```

### File Structure

```
QuadrupedRL/
    cpg/
        oscillator.py          # Phase oscillator with trot coupling
        trajectory.py          # Phase -> foot offset -> IK -> joint angles
    tasks/
        cpg_locomotion.py      # Asymmetric obs (60/107 dim) + 6-term reward
    configs/
        jaq_cpg_flat.yaml      # All hyperparameters
    train_cpg.py               # CleanRL single-file PPO
    evaluate_cpg.py            # Headless + MuJoCo viewer evaluation
    cpg_demo.py                # Visual CPG oscillator demo (scene.xml)
```

### Outputs

Training saves to:
```
runs/<run-name>/         # TensorBoard logs
checkpoints/<run-name>/  # Model checkpoints
    checkpoint_10.pt     # Periodic saves
    final.pt             # Final model
```

Monitor with TensorBoard:
```bash
tensorboard --logdir runs/
```

Resume from checkpoint:
```bash
PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml \
    --resume checkpoints/jaq_v1/checkpoint_10.pt --run-name jaq_v1_cont
```

## Legacy Training (Tianshou)

### Aliengo (PyBullet)

```bash
PYTHONPATH=./ python example/loct/train.py --task example/lctv0.yaml \
  --batch-size 8192 --repeat-per-collect 8 --step-per-epoch 160000 \
  --norm-adv 1 --run-name example
```

### JaQ Robot (MuJoCo, Tianshou)

```bash
PYTHONPATH=./ python example/loct/train_jaq.py --task example/jaq_loct.yaml \
  --batch-size 4096 --step-per-epoch 80000 --run-name jaq_v1
```

For detailed Tianshou-based JaQ training instructions, see [docs/JAQ_TRAINING.md](docs/JAQ_TRAINING.md).
