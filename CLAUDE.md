# CLAUDE.md

## Project Overview

JaQ (Just another Quadruped) — 12 Feetech SCS225-C006 servos (3/leg × 4 legs). Hardware CAD, control app, physics sim, RL training, firmware.

## Build & Run

```bash
# Tauri Control App
cd control_app && npm install && npm run tauri dev

# MuJoCo Simulation (Python 3.12)
cd robot_model && ../.venv/bin/mjpython run_mujoco_viewer.py

# RL Setup (from robot_model/QuadrupedRL/)
uv pip install -e .          # CPU
uv pip install -e ".[cuda]"  # GPU (CUDA 12)
# Production training baseline GPU: NVIDIA RTX 4060
# Training playbook for scientists/engineers:
# robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md

# RL Training (flat terrain, staged PPO)
jaq-train --env direct --num-envs 512 \
  --num-timesteps 30000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 30000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --curriculum-steps 4000 --run-name v17_flat_staged

# RL Training (wave terrain, fine-tune from flat checkpoint)
jaq-train --env direct --terrain wave --terrain-scale 0.03 --num-envs 512 \
  --num-timesteps 20000000 --learning-rate 1e-4 --entropy-cost 0.008 \
  --stage2-timesteps 20000000 --stage2-learning-rate 5e-5 --stage2-entropy-cost 0.003 \
  --restore checkpoints_mjx/<flat_run>/final_model --run-name v17_wave_staged

# RL Eval
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model            # headless
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model --viewer   # MuJoCo viewer
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model --terrain wave  # terrain eval
jaq-teleop --env direct --checkpoint checkpoints_mjx/<run>/final_model          # PS5 controller
jaq-teleop --env direct --checkpoint checkpoints_mjx/<run>/final_model --terrain wave  # terrain teleop

# Behavioral verification (10 tests; defaults are terrain-aware)
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --episodes 10
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --terrain wave --terrain-scale 0.03 --episodes 10

# Strict legacy verification profile (flat-like strictness)
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --episodes 10 \
  --min-survival-ratio 1.0 --circle-radius-max 1.0

# Robot Firmware (scaffold)
cd robot-firmware && cargo build
```

## Architecture

### Control App (`control_app/`)
Tauri v2: Rust backend (`rustypot` at 1M baud) + React/TS frontend. `invoke("move_servo_to_position", { servoId, targetDegrees })`. Degrees↔radians conversion at command boundary.

### MuJoCo Model (`robot_model/`)
Onshape CAD export via `onshape-to-robot`. 12 revolute joints, position-controlled (kp=200). Joint sign conventions NOT symmetric across legs. Actuator order: RB(0-2), LB(3-5), RF(6-8), FL(9-11) — each hip,thigh,calf.

### MJX RL Pipeline (`robot_model/QuadrupedRL/mjx/`)

**Key files**: `jaq_direct_env.py` (env), `train_mjx.py` (training), `evaluate_teleop.py` (PS5 eval), `evaluate_mjx.py` (headless eval), `verify_policy.py` (behavioral tests), `policy_utils.py` (shared inference), `terrain.py` (heightfield generation), `xmls/jaq_mjx.xml` (robot model), `xmls/scene_mjx_terrain.xml` (terrain scene)

**Direct env** (`JaqDirectEnv`): 12 joint residuals × 0.25 + default pose. Asymmetric actor-critic: actor=48 dims (sim-to-real safe), critic=95 dims (privileged). Network: (512,256,128) ELU. Reward now includes explicit cross-track velocity penalty to reduce lateral drift.

**Reward convention (Rudin et al.)**: Positive rewards have NO dt multiplication; penalties have dt. This is critical — multiplying all terms by dt crushes positive signal 50× and prevents learning.

**MJX model**: Primitive collision geoms, kp=50, forcerange=±1.9Nm (SCS225 stall torque), joint limits: hip ±1.0, thigh ±1.5, calf -2.5 to 0.0 rad. Newton solver required.

**Domain randomization + curriculum**: Obs noise, action delay (up to 2 steps), external perturbations (up to configured max force), initial state noise. Command amplitude, delay, and perturb strength ramp via `--curriculum-steps`.

**Terrain training**: Heightfield (hfield) support via MJX. Wave terrain (sinusoidal, 0.4m wavelength) and Perlin noise terrain. 200×200 grid, 5m half-extent. Use staged fine-tuning (`--stage2-*`) after restore. Terrain defaults relax termination to 40deg roll/pitch with torso-contact grace.

**Verification assumptions**: Suite has 10 tests (forward/backward/turn/circle/stand/fast). Defaults are `min-survival-ratio=1.0` on flat and `0.7` on terrain, `circle-radius-max=1.1`, and stand stability uses centered jitter metric.

**Operational docs**: `robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md` is the canonical experiment guide. `WORK.md` is the short-form command reference.

### Critical Quirks
- `framequat` sensor rotated 90° — use `pipeline_state.q[3:7]` for roll/pitch/yaw
- MJX contact buffer pre-allocated — filter by `contact.dist < 0`
- Brax eval preprocessing MUST match training (`normalize_observations` flag)
- Current Brax PPO path does not support linear LR schedule in this script; use staged training (`--stage2-learning-rate`, `--stage2-entropy-cost`) instead
- Domain randomization RNG: obs noise needs dedicated `rng_obs` key

## Hardware
Protocol: SCServo v1 via `rustypot`, USB serial 1M baud, servo IDs 1-12.

## Current Status
- **Control App**: Complete — 12-servo control with React UI
- **RL Training**: Direct env pipeline with curriculum, cross-track penalty, torso-contact grace, and staged fine-tuning support. Behavioral verification suite has 10 tests with terrain-aware defaults.
- **Firmware**: Scaffold only
- **Next**: Terrain fine-tuning, sim-to-real transfer
