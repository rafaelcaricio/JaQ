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

# Trot gait walking demo
../.venv/bin/mjpython trot_gait_demo.py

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

Exported from Onshape CAD using `onshape-to-robot`. `scene.xml` loads `robot.xml` which defines 12 revolute joints (`dof_{fl,fr,bl,br}_{hip,thigh,calf}`), 14 bodies, and 12 position-controlled actuators. Mesh STLs live in `assets/`.

## Hardware Communication

- **Protocol**: SCServo v1 via `rustypot` library
- **Connection**: USB serial, typically `/dev/cu.usbmodem*` on macOS
- **Baud rate**: 1,000,000
- **Servo IDs**: 1–12 (3 per leg: hip, thigh/knee, calf/ankle)
- **Key registers**: goal position (42/43), goal time (44/45), goal speed (46/47), present position (56/57), torque enable (40)

## Current Status

- **Control App**: Stage 3 complete — full 12-servo control with React UI
- **MuJoCo Simulation**: Working with trot gait demo
- **Robot Firmware**: Scaffold only
- **Next milestone**: Port kinematics from C++ to Rust, implement forward/inverse kinematics
