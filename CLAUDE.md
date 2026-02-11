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

# RL Training (flat terrain)
jaq-train --env direct --num-envs 512 --num-timesteps 100000000 --run-name v10_flat

# RL Training (wave terrain, fine-tune from flat checkpoint)
jaq-train --env direct --terrain wave --terrain-scale 0.03 --num-envs 512 \
  --num-timesteps 100000000 --restore checkpoints_mjx/<flat_run>/final_model --run-name v10_wave

# RL Eval
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model            # headless
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model --viewer   # MuJoCo viewer
jaq-eval --env direct --checkpoint checkpoints_mjx/<run>/final_model --terrain wave  # terrain eval
jaq-teleop --env direct --checkpoint checkpoints_mjx/<run>/final_model          # PS5 controller
jaq-teleop --env direct --checkpoint checkpoints_mjx/<run>/final_model --terrain wave  # terrain teleop

# Behavioral verification (always use --episodes 10)
jaq-verify --env direct --checkpoint checkpoints_mjx/<run>/final_model --episodes 10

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

**Direct env** (`JaqDirectEnv`): 12 joint residuals × 0.25 + default pose. Asymmetric actor-critic: actor=48 dims (sim-to-real safe), critic=95 dims (privileged). Network: (512,256,128) ELU.

**Reward convention (Rudin et al.)**: Positive rewards have NO dt multiplication; penalties have dt. This is critical — multiplying all terms by dt crushes positive signal 50× and prevents learning.

**MJX model**: Primitive collision geoms, kp=50, forcerange=±1.9Nm (SCS225 stall torque), joint limits: hip ±1.0, thigh ±1.5, calf -2.5 to 0.0 rad. Newton solver required.

**Domain randomization**: Obs noise, action delay (0-2 steps), external perturbations (0-3N), initial state noise.

**Terrain training**: Heightfield (hfield) support via MJX. Wave terrain (sinusoidal, 0.4m wavelength) and Perlin noise terrain. 200×200 grid, 5m half-extent. Two-phase pipeline: train flat 100M, then fine-tune on terrain with `--restore`. hfield XLA compilation ~162s (vs ~88s flat), SPS ~5600 (vs ~25000 flat).

**Training results (v10 config, 100M steps)**: CMD_ANG_VEL_SCALE=1.0, angular tracking σ=0.10. Best seed: 4/6 behavioral tests (forward, turns, fast). Seed variance is significant — same config can give 1-4/6. Verification suite now has 10 tests.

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
- **RL Training**: Direct env v10 (Rudin-style rewards, tuned angular tracking). Flat terrain trained, terrain pipeline built (wave + Perlin hfield). Behavioral verification: 10 tests (forward, backward, turn-in-place L/R, circle forward L/R, circle backward L/R, stand still, fast). Teleop supports terrain visualization (wave/perlin).
- **Firmware**: Scaffold only
- **Next**: Terrain fine-tuning, sim-to-real transfer
