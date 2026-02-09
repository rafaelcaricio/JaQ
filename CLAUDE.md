# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

JaQ (Just another Quadruped) is a robotic quadruped dog with 12 Feetech SCS225-C006 servos (3 per leg × 4 legs). The project spans hardware CAD, a modern control app, physics simulation, reinforcement learning, and future embedded firmware.

## Build & Run Commands

### Modern Tauri Control App (primary development target)

```bash
cd control_app
npm install                 # first time setup
npm run tauri dev           # dev with hot reload (frontend + Rust backend)
npm run tauri build         # production build
npm run dev                 # frontend-only dev server
```

Rust backend requires the `rustypot` library at `/Users/rafaelcaricio/development/rustypot` (local path dependency in Cargo.toml).

### Legacy C++ Desktop App

```bash
cd DesktopApp
cmake . && make
./Jaq.app/Contents/MacOS/Jaq    # run on macOS
./servo_diagnostics             # CLI hardware debug tool
```

Requires: `brew install fltk cmake`

### Robot Firmware

```bash
cd robot-firmware
cargo build
cargo run
```

Rust edition 2024. Currently a scaffold — shares `rustypot` dependency with the control app.

### MuJoCo Simulation (robot_model/)

Requires Python 3.12 (MuJoCo doesn't support 3.13t).

```bash
# Setup (from project root)
python3.12 -m venv .venv
source .venv/bin/activate
pip install mujoco pymeshlab

# Run viewer (macOS requires mjpython for Apple Silicon GUI)
cd robot_model
../.venv/bin/mjpython run_mujoco_viewer.py

# IK trot gait with yaw PID heading controller
../.venv/bin/mjpython trot_gait_demo.py

# Headless yaw PID verification (4 scenarios, 60s each)
python test_yaw_pid.py

# Interactive walking controller with keyboard control
../.venv/bin/mjpython walk_controller.py

# Mesh optimization (MuJoCo limit: 200k faces per mesh)
python decimate_simple.py --check    # audit face counts
python decimate_simple.py            # auto-fix exceeding meshes

# Update servo mass after CAD re-export
python3 update_servo_mass.py robot.xml
```

### Reinforcement Learning (robot_model/QuadrupedRL/)

Two training approaches available:

**CPG Locomotion (primary)** — CleanRL single-file PPO with Central Pattern Generator:
```bash
cd robot_model/QuadrupedRL
PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml --run-name jaq_v1

# Evaluate
PYTHONPATH=./ python evaluate_cpg.py --checkpoint checkpoints/jaq_v1/final.pt
PYTHONPATH=./ ../../.venv/bin/mjpython evaluate_cpg.py --checkpoint checkpoints/jaq_v1/final.pt --viewer

# CPG visual demo (no RL, from robot_model/ directory)
cd ..
../../.venv/bin/mjpython QuadrupedRL/cpg_demo.py
```

**MJX GPU-Accelerated Training** — JAX/Brax PPO with MuJoCo MJX backend:
```bash
cd robot_model/QuadrupedRL
# Install MJX dependencies
pip install mujoco-mjx jax jaxlib brax ml-collections tensorboardX pygame

# CPG env: smoke test on macOS CPU (4 envs, 100K steps)
PYTHONPATH=./ python mjx/train_mjx.py --env cpg --num-envs 4 --num-timesteps 100000

# Direct env: GPU training (512 envs, 100M steps, linear LR decay)
PYTHONPATH=./ python mjx/train_mjx.py --env direct --num-envs 512 --num-timesteps 100000000 --lr-schedule linear --run-name jaq_direct_v3

# Evaluate (headless)
PYTHONPATH=./ python mjx/evaluate_mjx.py --env direct --checkpoint checkpoints_mjx/jaq_direct_v1/final_model

# Evaluate (viewer, requires mjpython on macOS)
PYTHONPATH=./ ../../.venv/bin/mjpython mjx/evaluate_mjx.py --env direct --checkpoint checkpoints_mjx/jaq_direct_v1/final_model --viewer

# Evaluate with PS5 DualSense controller
PYTHONPATH=./ python mjx/evaluate_teleop.py --env direct --checkpoint checkpoints_mjx/jaq_direct_v1/final_model
```

**Legacy Tianshou** — uses qdpgym framework with PyBullet and MuJoCo backends. Training and visualization scripts in `example/`.

## Architecture

### Control App (control_app/)

Tauri v2 app: Rust backend + React/TypeScript frontend.

**Backend** (`src-tauri/src/`):
- `lib.rs` — App entry, logging init, Tauri command registration. Servo controller state is `Arc<Mutex<ServoController>>` managed by Tauri.
- `hardware/servo_controller.rs` — Hardware abstraction over `rustypot`. Opens serial port at 1M baud, wraps `Scs225C006Controller` for position read/write, torque control, and servo scanning.
- `commands/servo_commands.rs` — `#[tauri::command]` handlers that bridge frontend invocations to `ServoController`. All commands acquire the shared mutex, perform the operation, and return serialized results.

**Frontend** (`src/`): React 18 + Tailwind CSS v4 + Vite. Components for individual servo sliders, 12-servo grid, and bulk operations.

**Key pattern**: Frontend calls Tauri commands by name (e.g., `invoke("move_servo_to_position", { servoId, targetDegrees })`). The Rust side converts degrees↔radians at the command boundary; the hardware layer works in radians.

### Legacy C++ App (DesktopApp/)

Class hierarchy: `JQBot` → `JQLeg[4]` → `JQServo[3]` with `JQServoController` for coordination and `SCServo`/`SCSProtocol` for wire protocol. GUI generated from `JaqUI.fl` via FLTK Fluid. Platform-specific serial implementations: `SCSerial.darwin.cpp`, `SCSerial.linux.cpp`.

### MuJoCo Model (robot_model/)

Exported from Onshape CAD using `onshape-to-robot`. `scene.xml` loads `robot.xml` which defines 12 revolute joints, 14 bodies, 12 position-controlled actuators (kp=200, dampratio=1), and simulated IMU sensors (gyro + framequat on the torso). Mesh STLs live in `assets/`.

**Important model quirks** (from empirical probing):
- At zero joint angles the legs extend **sideways**, not downward. The robot settles into a standing pose dynamically via gravity + PD controllers.
- The body frame origin sits at z=0.25 but the actual geometry is centered ~z=0.46. After settling, the torso frame drops to z≈-0.015.
- Joint sign conventions are **not symmetric** across legs. Per-leg thigh forward signs: RB=-1, LB=+1, RF=-1, FL=-1 (LB is the odd one out due to CAD export). Hip left signs: RB=+1, LB=+1, RF=-1, FL=-1.
- Actuator order in `ctrl[]`: RB(0-2), LB(3-5), RF(6-8), FL(9-11). Each group is hip, thigh, calf.
- Foot tracking uses feetball geom IDs [48, 74, 100, 126] for [RB, LB, RF, FL].

**IK trot gait demo** (`trot_gait_demo.py`):
- Iterative Jacobian-based IK pre-computes foot trajectories into lookup tables (40 samples/cycle).
- Yaw PID heading controller reads IMU gyro + freejoint quaternion to dynamically correct drift via front hip offsets.
- Optional lateral position correction (cascaded outer loop) steers robot back to original path: 2.0% drift ratio, or 4.0% under 0.5N lateral disturbance.
- PID gains (Kp=0.4, Kd=0.05, Ki=0.02) tuned via headless sweeps. Kd=0.05 is a sharp optimum — the gyro z-component correctly tracks world-frame yaw rate.
- Correction applied to front legs only: `[0, 0, -corr, +corr]` for `[RB, LB, RF, FL]`. Back-leg correction disrupts trot diagonal symmetry.
- Yaw extracted via `get_yaw()` abstraction — uses `qpos[3:7]` in simulation, designed to swap for BNO055 fused orientation on real hardware.
- The `framequat` sensor is NOT suitable for yaw (body frame rotated ~90deg due to CAD export). Pure gyro integration drifts due to gait-induced tilt bias.

**Walking controller** (`walk_controller.py`):
- Phase-based gait scheduler with configurable duty factor, cycle time, and per-leg phase offsets.
- Gaits: trot (diagonal pairs, 50% duty, 0.4s cycle), walk (sequential, 75% duty, 1.0s cycle), pace (lateral pairs, 50% duty, 0.5s cycle).
- Yaw PID heading controller shared with trot gait demo. Turn commands (,/.) adjust PID target heading at 0.3 rad/s.
- Keyboard control: G=go/stop, Z/X/V=trot/walk/pace, =/- speed, ,/. turn, \`=reset.
- Smooth cosine interpolation during swing, linear push during stance, exponential smoothing for transitions.

## Hardware Communication

- **Protocol**: SCServo v1 via `rustypot` library
- **Connection**: USB serial, typically `/dev/cu.usbmodem*` on macOS
- **Baud rate**: 1,000,000
- **Servo IDs**: 1–12 (3 per leg: hip, thigh/knee, calf/ankle)
- **Key registers**: goal position (42/43), goal time (44/45), goal speed (46/47), present position (56/57), torque enable (40)

### CPG Locomotion Architecture (robot_model/QuadrupedRL/)

Pipeline: RL Policy → CPG Module → qdpgym Environment

**CPG Module** (`cpg/`):
- `oscillator.py` — 4 coupled phase oscillators with trot coupling matrix. Equation: `dphi_i/dt = omega_base + delta_omega_i + K * sum(sin(phi_j - phi_i - psi_ij))`. Base freq 2.0 Hz, coupling K=5.0.
- `trajectory.py` — Maps phase to foot offset (swing: parabolic lift, stance: linear push), then analytical IK to joint angles. `CPGModule.step(action)` takes 12 CPG params and returns 12 joint targets.

**Task** (`tasks/cpg_locomotion.py`):
- Asymmetric actor-critic: actor obs = 60 dims (cmd, gravity, gyro, velocimeter, joint pos/vel, last action, CPG phases/freqs), critic obs = 107 dims (actor + foot contacts, forces, height, foot pos, true velocity, rpy, torso contact, torques).
- 6-term reward with global coeff 0.05: velocity(0.35), yaw_rate(0.20), orientation(0.15), energy(0.10), foot_slip(0.10), alive(0.10).
- Observation returned as flat 107-dim array; training script slices `obs[:60]` for actor.
- CPG state set externally via `task.set_cpg_state(phases, frequencies)`.

**Training** (`train_cpg.py`):
- CleanRL-style single-file PPO. `AsymmetricActorCritic` network: separate actor (60→[256,256]→12) and critic (107→[256,256]→1) with Tanh activations, orthogonal init.
- `CPGVecEnvWrapper`: manages N environments + N CPG modules. Policy outputs CPG params, wrapper converts to joint targets.
- Config in `configs/jaq_cpg_flat.yaml`: 16 envs, 4096 steps/collect, 512 minibatch, 10 epochs, lr=3e-4 with decay.

**Evaluation** (`evaluate_cpg.py`):
- Headless mode: N episodes with reward breakdown per term.
- Viewer mode: MuJoCo passive viewer with real-time policy execution.
- Supports fixed velocity commands (`--cmd vx vy yaw`), deterministic mode, checkpoint loading.

### MJX Training Pipeline (robot_model/QuadrupedRL/mjx/)

GPU-accelerated version of the CPG locomotion pipeline using MuJoCo MJX + JAX + Brax PPO.

**Key files**:
- `xmls/jaq_mjx.xml` — MJX-optimized robot model with primitive collision geoms, joint limits, and actuator force limits
- `xmls/scene_mjx.xml` — Scene with floor, IMU sensors, and foot position/velocity sensors
- `cpg_jax.py` — Pure JAX CPG module (oscillator + trajectory), JIT-compatible port of `cpg/oscillator.py` + `cpg/trajectory.py`
- `jaq_env.py` — `JaqCPGEnv(PipelineEnv)`: Brax environment with asymmetric actor-critic obs (60-dim actor, 107-dim critic), 9-term reward, CPG integration
- `jaq_direct_env.py` — `JaqDirectEnv(PipelineEnv)`: Direct joint control (no CPG), asymmetric actor-critic (48-dim actor, 95-dim critic), 13-term reward, domain randomization
- `train_mjx.py` — Training entry point using Brax PPO, supports `--env cpg` (default) and `--env direct`
- `evaluate_mjx.py` — Headless stats + MuJoCo viewer evaluation, uses shared `policy_utils.make_policy`
- `evaluate_teleop.py` — PS5 DualSense controller evaluation via pygame, uses shared `policy_utils.make_policy`
- `policy_utils.py` — Shared `make_policy` function for both eval scripts (avoids duplication)

**MJX model differences from robot.xml**:
- All mesh geoms replaced with primitive collision geoms (boxes, capsules, spheres)
- Collision filtering: torso=contype 4, legs=contype 2, floor conaffinity=7 (prevents internal body collisions)
- Newton solver required by MJX: `solver="Newton" iterations="4" ls_iterations="8"`
- PD gains: kp=50 (lower than robot.xml kp=200 to match real servo response)
- **Joint limits enforced**: hip ±1.0 rad, thigh ±1.5 rad, calf -2.5 to 0.0 rad (matches SCS225-C006 physical range)
- **Actuator force limits**: forcerange=±1.9 Nm on all 12 actuators (matches SCS225-C006 stall torque of 1.863 Nm at 7.4V)
- **Actuator ctrlrange** matches joint ranges (prevents commanding unreachable positions)
- Stance config: thigh=0.15, calf=-0.3 (upright posture, torso ~17cm above floor)
- Robot stands from keyframe at q[2]=0.25, target height=0.25
- Foot sphere geoms kept identical to original

**Brax PPO integration**:
- Both CPG and Direct envs use asymmetric actor-critic with dict observations: `{'state': actor_obs, 'privileged_state': critic_obs}`
- Brax natively supports `policy_obs_key`/`value_obs_key` for asymmetric actor-critic
- CPG env network: (256, 256) Tanh for both policy and value
- Direct env network: (512, 256, 128) ELU for both policy and value
- Default hyperparameters: γ=0.99, clip ε=0.2, entropy=0.01, lr=3e-4
- Supports `--lr-schedule linear` for cosine LR decay via `optax.linear_schedule`

**Direct joint control env** (`jaq_direct_env.py`):
- Action: 12 joint angle residuals × 0.25 + default standing pose (STANCE_CONFIG)
- **Asymmetric actor-critic observations**:
  - Actor (48 dims, sim-to-real safe): gyro(3)×0.25 + gravity(3) + commands(3) + velocimeter(3) + joint_pos(12) + joint_vel(12) + last_action(12)
  - Critic (95 dims, privileged sim-only): actor(48) + foot_contacts(4) + foot_forces(12) + height(1) + foot_positions(12) + base_linvel(3) + rpy(2) + torso_contact(1) + torques(12)
- **13-term reward** (all × dt): tracking_lin_vel(+1.5, exp), tracking_ang_vel(+0.8, exp), stand_still(+2.0), orientation(+1.0), foot_contact_pattern(+0.5), foot_air_time(+0.4), foot_clearance(+0.3), lin_vel_z(-2.0), base_height(-2.0), action_rate(-0.05), torque(-0.001), joint_vel(-0.01), foot_slip(-0.5), similar_to_default(-0.05)
- Termination: roll/pitch > 30deg OR torso floor contact
- Commands: vx[-0.3,0.5], vy[-0.2,0.2], yaw[-0.5,0.5], resample every 4s, 10% zero-velocity
- **Domain randomization** (for sim-to-real transfer):
  - Observation noise: gyro σ=0.05, joint_pos σ=0.01, joint_vel σ=0.1
  - Action delay: 0-2 step ring buffer (simulates servo communication latency)
  - External perturbations: random 0-3N forces every ~80-120 steps (jittered interval), lasting 5-15 steps
  - Initial state noise: ±0.05 rad joint pos, ±0.1 rad/s joint vel
- Target height derived from keyframe q[2] = 0.25

**Critical MJX/JAX quirks** (hard-won lessons):
- **framequat sensor rotated 90deg**: The `body_quat` framequat sensor reports a 90-degree rotated quaternion due to CAD export body frame orientation. Always use `pipeline_state.q[3:7]` (freejoint quat) for roll/pitch/yaw — NOT the framequat sensor.
- **MJX contact buffer pre-allocated**: MJX allocates a fixed-size contact buffer with ALL potential contact pairs. Entries with `contact.dist > 0` are separated (no actual contact). Always filter by `contact.dist < 0` before checking foot/torso contacts.
- **CPU JAX JIT compilation**: First call to Brax PPO train compiles the entire XLA graph. With `normalize_observations=True`, compilation can take 10+ minutes on CPU. Without normalization, ~60s. Use `PYTHONUNBUFFERED=1` for background training runs.
- **CPU training performance**: ~813 SPS with 4 envs on M1 Pro (19x faster than PyTorch CPU pipeline). 1M steps completes in ~28 minutes.
- **CRITICAL: Brax eval preprocessing must match training.** When `normalize_observations=False` (default), Brax uses `lambda x, y: x` as `preprocess_observations_fn`. Using `running_statistics.normalize` in eval creates a different network structure, silently loading params into wrong weights — the policy appears to fail completely (robot falls in ~20 steps). The eval scripts accept `--normalize-observations` to match training. Always omit this flag unless training used it too.
- **LR schedule must use `optax.linear_schedule`**: Brax PPO passes `learning_rate` directly to `optax.adam()`. Do NOT use a lambda — optax expects an `optax.Schedule` object (callable with `.init`/`.update` protocol), not a bare function. Use `optax.linear_schedule(init_value, end_value, transition_steps)`.
- **Domain randomization RNG splits**: Observation noise must use a dedicated RNG key (`rng_obs`) split separately from the step RNG to avoid correlation with perturbation/command RNG. Both `reset()` and `step()` split dedicated keys.

**Training results (CPG env)** (1M steps, CPU, 4 envs):
- Reward: 3.9 → 13.8 (robot learns to balance upright for full episodes)
- Episode length: 167 → 496 out of 500 max steps
- Robot stands stably but doesn't yet locomote (needs 10-100M+ steps on GPU for velocity reward to dominate)

**Training results (Direct env, pre-v3)** (100M steps, RTX 4060, 512 envs):
- 25,600 SPS on GPU, ~68 minutes total training time
- Reward: -0.8 → +4.9, episode length: 25 → 954/1000
- Eval: reward 6.27 +/- 0.16, 1000/1000 steps (100% survival, robot locomotes)
- **Note**: Pre-v3 checkpoints are incompatible with the current env (obs dims changed from 45 to 48/95, reward structure changed). Retrain required.

## Current Status

- **Control App**: Stage 3 complete — full 12-servo control with React UI
- **MuJoCo Simulation**: IK trot gait with yaw+lateral PID heading controller (2.0% drift), interactive walking controller with PID-based steering and trot/walk/pace gaits
- **Reinforcement Learning**: Two MJX environments with Brax PPO: (1) CPG (asymmetric 60/107, 9-term reward), (2) Direct joint control (asymmetric 48/95, 13-term reward, domain randomization for sim-to-real). Direct env previously achieved stable locomotion at 100M steps (6.27 reward, 100% survival) — needs retraining with new obs/reward structure. PS5 DualSense teleop evaluation via pygame. MJCF model hardened with physical servo limits (joint ranges, force limits matching SCS225-C006 specs). Also legacy CleanRL PyTorch + qdpgym CPU pipeline.
- **Robot Firmware**: Scaffold only
- **Next milestone**: Retrain Direct env with new asymmetric obs + domain randomization, tune reward weights, sim-to-real transfer
