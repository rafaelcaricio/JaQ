
# JaQ - Just another Quadruped

JaQ is a robotic quadruped dog with 12 Feetech SCS225-C006 servos (3 per leg x 4 legs). The project spans 3D-printable CAD, a modern Tauri control app, MuJoCo physics simulation with autonomous walking gaits, and embedded firmware.

![Test Assembly](html/JaQ_TestAssembly.jpg)
![Deck Assembly](html/JaQ_Deck.jpg)
![Parts Overview](html/JaQ_Parts.jpg)

## Project Structure

```
JaQ_robotdog/
├── control_app/        # Tauri v2 control app (Rust + React/TypeScript)
├── robot_model/        # MuJoCo simulation, gaits, and IK
│   └── QuadrupedRL/    # Reinforcement learning (MJX direct PPO + legacy CPG)
├── robot-firmware/     # Embedded Rust firmware (scaffold)
├── DesktopApp/         # Legacy C++ desktop app (FLTK)
├── CADFiles/           # 3D printable STL files and FreeCAD source
└── html/               # Project images and documentation assets
```

## Hardware Overview

- **12 Servos**: Feetech SCS225-C006, 3 per leg (hip, thigh, calf)
- **4 Legs**: Right Back (RB), Left Back (LB), Right Front (RF), Front Left (FL)
- **Communication**: SCServo v1 protocol over USB serial at 1M baud
- **Servo IDs**: 1-12, typically on `/dev/cu.usbmodem*` (macOS)

## Control App (Tauri v2)

The primary control interface. Rust backend + React/TypeScript frontend.

### Setup & Run

```bash
cd control_app
npm install                 # first time
npm run tauri dev           # dev with hot reload
npm run tauri build         # production build
```

Requires the [`rustypot`](https://github.com/pollen-robotics/rustypot) library as a local path dependency.

### Features

- Individual servo position control with sliders
- 12-servo grid for full robot control
- Servo scanning and torque enable/disable
- Degree-based UI with radian conversion at the hardware boundary

## MuJoCo Simulation

Physics simulation using the CAD-accurate robot model exported from Onshape. Includes autonomous walking gaits with a yaw PID heading controller.

### Setup

```bash
# Requires Python 3.12 (MuJoCo doesn't support 3.13t)
python3.12 -m venv .venv
source .venv/bin/activate
pip install mujoco pymeshlab
```

### Running

```bash
cd robot_model

# IK trot gait with yaw PID heading controller
../.venv/bin/mjpython trot_gait_demo.py

# Interactive walking controller with keyboard steering
../.venv/bin/mjpython walk_controller.py

# Headless yaw PID verification (4 scenarios, 60s each)
python test_yaw_pid.py

# Plain model viewer
../.venv/bin/mjpython run_mujoco_viewer.py
```

macOS requires `mjpython` for Apple Silicon GUI rendering.

## Reinforcement Learning

The active training stack for JaQ is the MJX direct-policy pipeline in
`robot_model/QuadrupedRL/mjx/` (Brax PPO + MuJoCo MJX).
Production training currently runs on NVIDIA RTX 4060 hardware.

Primary docs for training scientists and engineers:
- `robot_model/QuadrupedRL/docs/MJX_TRAINING_PLAYBOOK.md` (full experiment playbook)
- `WORK.md` (quick operational guide)
- `robot_model/QuadrupedRL/README.md` (pipeline details and commands)

The CPG pipeline remains available as a legacy baseline.

### Legacy CPG Setup

```bash
source .venv/bin/activate
pip install torch gymnasium pyyaml tensorboard
```

### Legacy CPG Training

```bash
cd robot_model/QuadrupedRL
PYTHONPATH=./ python train_cpg.py --config configs/jaq_cpg_flat.yaml --run-name jaq_v1
```

### Legacy CPG Evaluation

```bash
# Headless (reward stats)
PYTHONPATH=./ python evaluate_cpg.py --checkpoint checkpoints/jaq_v1/final.pt

# Visual (MuJoCo viewer)
PYTHONPATH=./ ../../.venv/bin/mjpython evaluate_cpg.py \
    --checkpoint checkpoints/jaq_v1/final.pt --viewer

# CPG demo without RL (visual validation of oscillator)
cd ..
../../.venv/bin/mjpython QuadrupedRL/cpg_demo.py
```

Uses asymmetric actor-critic: the actor sees 60 hardware-available dims, the critic sees 107 dims including privileged simulation data. See [robot_model/QuadrupedRL/README.md](robot_model/QuadrupedRL/README.md) for full details.

### Walking Controller Keyboard Controls

| Key | Action |
|-----|--------|
| G | Go / stop walking |
| Z / X / V | Trot / Walk / Pace gait |
| = / - | Speed up / down |
| , / . | Turn left / right |
| \` | Reset position |
| ESC | Quit |

### Yaw PID Heading Controller

The trot gait uses a PID controller reading simulated IMU data to dynamically correct heading drift via front hip joint offsets, replacing a previously hand-tuned static bias.

- **Gains**: Kp=0.4, Kd=0.05, Ki=0.02 (tuned via headless parameter sweeps)
- **Correction**: Front legs only `[0, 0, -corr, +corr]` for `[RB, LB, RF, FL]`
- **Lateral correction**: Optional cascaded outer loop on y-displacement
- **Results**: 2.0% drift ratio (was 65.9% with static bias, 111.8% uncorrected)

The `get_yaw()` method provides an abstraction point for swapping in a real BNO055 IMU on hardware.

### Mesh Optimization

MuJoCo has a 200k face limit per mesh. After CAD re-export:

```bash
cd robot_model
python decimate_simple.py --check    # audit face counts
python decimate_simple.py            # auto-fix exceeding meshes
python3 update_servo_mass.py robot.xml  # update servo masses
```

## Robot Firmware

Rust embedded firmware (edition 2024). Currently a scaffold sharing the `rustypot` dependency with the control app.

```bash
cd robot-firmware
cargo build
cargo run
```

## Legacy C++ Desktop App

The original control application, superseded by the Tauri app.

```bash
cd DesktopApp
brew install fltk cmake
cmake . && make
./Jaq.app/Contents/MacOS/Jaq
```

## Hardware Assembly

### 3D Printing

- Print parts from `CADFiles/`
- Recommended: PLA or PETG, 0.2mm layer height
- Support material needed for overhangs

### Servo Installation

- Mount servos according to CAD assembly
- Assign unique IDs 1-12 to each servo
- Connect in series using RS485 protocol
- Provide 6-7.4V, 10A+ power supply

### Key Servo Registers

| Register | Address | Description |
|----------|---------|-------------|
| Goal Position | 42/43 | Target position |
| Goal Time | 44/45 | Movement duration |
| Goal Speed | 46/47 | Movement speed |
| Present Position | 56/57 | Current position readback |
| Torque Enable | 40 | Enable/disable servo |

## Current Status

- **Control App**: Full 12-servo control with React UI
- **MuJoCo Simulation**: IK trot gait with yaw+lateral PID heading controller (2.0% drift), interactive walking controller with PID-based steering and trot/walk/pace gaits
- **Reinforcement Learning**: MJX direct-policy pipeline is active for training, with staged flat->wave workflow and 10-test behavioral verification. Legacy CPG pipeline remains for baseline experiments.
- **Robot Firmware**: Scaffold only
- **Next milestone**: Train locomotion policy, sim-to-real transfer

## License

This project is open source. Please respect the original design and contribute improvements back to the community.
