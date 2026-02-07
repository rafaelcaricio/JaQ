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

Uses qdpgym framework with PyBullet and MuJoCo backends. Training and visualization scripts in `example/`.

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

## Current Status

- **Control App**: Stage 3 complete — full 12-servo control with React UI
- **MuJoCo Simulation**: IK trot gait with yaw+lateral PID heading controller (2.0% drift), interactive walking controller with PID-based steering and trot/walk/pace gaits
- **Robot Firmware**: Scaffold only
- **Next milestone**: Port kinematics from C++ to Rust, implement forward/inverse kinematics
