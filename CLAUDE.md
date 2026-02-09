# CLAUDE.md

## Project Overview

JaQ (Just another Quadruped) — 12 Feetech SCS225-C006 servos (3/leg × 4 legs). Hardware CAD, control app, physics sim, RL training, firmware.

## Build & Run

```bash
# Tauri Control App
cd control_app && npm install && npm run tauri dev

# MuJoCo Simulation (Python 3.12)
cd robot_model && ../.venv/bin/mjpython run_mujoco_viewer.py

# RL Training (MJX GPU — primary)
cd robot_model/QuadrupedRL
PYTHONPATH=./ python mjx/train_mjx.py --env direct --num-envs 512 --num-timesteps 100000000 --run-name jaq_direct_v5

# RL Eval (teleop with PS5 controller)
PYTHONPATH=./ python mjx/evaluate_teleop.py --env direct --checkpoint checkpoints_mjx/<run>/final_model

# RL Eval (headless)
PYTHONPATH=./ python mjx/evaluate_mjx.py --env direct --checkpoint checkpoints_mjx/<run>/final_model

# Robot Firmware (scaffold)
cd robot-firmware && cargo build
```

`pip` disabled in venv — use `uv pip install`.

## Architecture

### Control App (`control_app/`)
Tauri v2: Rust backend (`rustypot` at 1M baud) + React/TS frontend. `invoke("move_servo_to_position", { servoId, targetDegrees })`. Degrees↔radians conversion at command boundary.

### MuJoCo Model (`robot_model/`)
Onshape CAD export via `onshape-to-robot`. 12 revolute joints, position-controlled (kp=200). Joint sign conventions NOT symmetric across legs. Actuator order: RB(0-2), LB(3-5), RF(6-8), FL(9-11) — each hip,thigh,calf.

### MJX RL Pipeline (`robot_model/QuadrupedRL/mjx/`)

**Key files**: `jaq_direct_env.py` (env), `train_mjx.py` (training), `evaluate_teleop.py` (PS5 eval), `evaluate_mjx.py` (headless eval), `policy_utils.py` (shared inference), `xmls/jaq_mjx.xml` (robot model)

**Direct env** (`JaqDirectEnv`): 12 joint residuals × 0.25 + default pose. Asymmetric actor-critic: actor=48 dims (sim-to-real safe), critic=95 dims (privileged). Network: (512,256,128) ELU.

**Reward convention (Rudin et al.)**: Positive rewards have NO dt multiplication; penalties have dt. This is critical — multiplying all terms by dt crushes positive signal 50× and prevents learning.

**MJX model**: Primitive collision geoms, kp=50, forcerange=±1.9Nm (SCS225 stall torque), joint limits: hip ±1.0, thigh ±1.5, calf -2.5 to 0.0 rad. Newton solver required.

**Domain randomization**: Obs noise, action delay (0-2 steps), external perturbations (0-3N), initial state noise.

**Training results (v5, 5M steps, RTX 4060)**: Reward 992→1497, robot walks and tracks velocity commands.

### Critical Quirks
- `framequat` sensor rotated 90° — use `pipeline_state.q[3:7]` for roll/pitch/yaw
- MJX contact buffer pre-allocated — filter by `contact.dist < 0`
- Brax eval preprocessing MUST match training (`normalize_observations` flag)
- LR schedule: use `optax.linear_schedule()`, not lambdas
- Domain randomization RNG: obs noise needs dedicated `rng_obs` key

## Hardware
Protocol: SCServo v1 via `rustypot`, USB serial 1M baud, servo IDs 1-12.

## Current Status
- **Control App**: Complete — 12-servo control with React UI
- **RL Training**: Direct env v5 with Rudin-style rewards achieves walking at 5M steps. PS5 teleop eval working.
- **Firmware**: Scaffold only
- **Next**: Full 100M training run, gait quality tuning, sim-to-real transfer
