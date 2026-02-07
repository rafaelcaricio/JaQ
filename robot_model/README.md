# JaQ Robot MuJoCo Model

This directory contains the MuJoCo physics simulation model for the JaQ quadruped robot, exported from Onshape CAD using the `onshape-to-robot` tool.

## Overview

The model includes:
- **12 servo motors** (3 per leg: hip, thigh, calf)
- **4 legs** with full kinematics (front-left, front-right, back-left, back-right)
- **Physics-ready meshes** optimized for MuJoCo (face count < 200k per mesh)
- **Complete scene** with floor and lighting for simulation

## Quick Start

### 1. Set up Python Environment

**Requirements:** Python 3.12 (MuJoCo doesn't support Python 3.13t yet)

```bash
# From project root directory
cd /path/to/JaQ_robotdog

# Create virtual environment with Python 3.12
python3.12 -m venv .venv

# Activate the virtual environment
source .venv/bin/activate

# Install dependencies
pip install mujoco pymeshlab
```

### 2. Run the Simulation

```bash
cd robot_model

# On macOS, use mjpython (required for GUI on Apple Silicon)
../.venv/bin/mjpython run_mujoco_viewer.py

# On Linux, regular python works
../.venv/bin/python run_mujoco_viewer.py
```

### Viewer Controls
- **Left mouse**: Rotate view
- **Right mouse**: Zoom
- **Middle mouse**: Pan view
- **Spacebar**: Pause/resume simulation
- **Esc**: Exit viewer

## Prerequisites (for re-exporting from Onshape)

### Onshape API Setup
1. Create Onshape API credentials at [dev.onshape.com](https://dev.onshape.com)
2. Set environment variables:
   ```bash
   export ONSHAPE_ACCESS_KEY="your_access_key"
   export ONSHAPE_SECRET_KEY="your_secret_key"
   ```

### Additional Tools
```bash
pip install onshape-to-robot
```

## Files Structure

```
robot_model/
├── config.json                 # Onshape export configuration
├── robot.xml                   # MuJoCo robot definition
├── scene.xml                   # Complete scene with robot, floor, lighting
├── robot.urdf                  # URDF version (legacy)
├── assets/                     # 3D mesh files
│   ├── main_body.stl           # Robot body (decimated to 150k faces)
│   ├── calf.stl                # Leg calf segments
│   ├── thigh_*.stl             # Leg thigh segments
│   └── ...                     # Other robot components
├── run_mujoco_viewer.py        # MuJoCo simulation launcher
├── walk_controller.py          # Interactive walking controller (trot/walk/pace + keyboard)
├── trot_gait_demo.py           # Simple trot gait demo (autonomous, sinusoidal)
├── decimate_simple.py          # Mesh optimization script
├── update_servo_mass.py        # Script to update servo mass to 56g
└── README.md                   # This file
```

## Usage

### Running the Simulation

From the `robot_model` directory:

```bash
# Activate virtual environment (if not already active)
source ../.venv/bin/activate

# Run simulation with MuJoCo viewer (macOS)
mjpython run_mujoco_viewer.py

# Or using explicit path
../.venv/bin/mjpython run_mujoco_viewer.py
```

### Interactive Walking Controller

The main walking simulation with keyboard control and multiple gaits:

```bash
cd robot_model
../.venv/bin/mjpython walk_controller.py
```

**Keyboard controls** (chosen to avoid MuJoCo viewer conflicts):

| Key | Action |
|-----|--------|
| `G` | Go / stop walking |
| `Z` | Trot gait (diagonal pairs) |
| `X` | Walk gait (one leg at a time) |
| `V` | Pace gait (lateral pairs) |
| `=`/`+` | Speed up |
| `-`/`_` | Speed down |
| `,` | Turn left |
| `.` | Turn right |
| `` ` `` | Reset robot position |

**Available gaits:**
- **Trot**: Diagonal pairs (RB+FL and LB+RF) alternate. 50% duty cycle, 0.4s cycle. Most stable gait.
- **Walk**: Legs move one at a time in sequence. 75% duty cycle, 1.0s cycle. Slower but smoother.
- **Pace**: Lateral pairs (RB+RF and LB+FL) alternate. 50% duty cycle, 0.5s cycle. Less stable.

### Simple Trot Demo (Autonomous)

A simpler autonomous trot demonstration without keyboard control:

```bash
cd robot_model
../.venv/bin/mjpython trot_gait_demo.py
```

The robot stands for 2 seconds then trots forward automatically. Uses sinusoidal joint oscillation at 0.5 Hz.

### Export from Onshape (if needed)

If you need to re-export the model from Onshape:

```bash
# Export robot model
onshape-to-robot config.json
```

**Important**: The `config.json` must have `"output_format": "mujoco"` for MuJoCo export.

### Mesh Optimization (after Onshape export)

MuJoCo has a **200,000 face limit** per mesh. After exporting from Onshape, some meshes
(especially `main_body.stl`) may exceed this limit. Use the decimation script to fix:

```bash
cd robot_model

# Check all meshes and show face counts
python decimate_simple.py --check

# Example output:
# File                                         Faces Status
# ----------------------------------------------------------------------
# main_body.stl                              203,552 EXCEEDS LIMIT!
# calf.stl                                    85,942 OK
# ...

# Automatically fix all meshes exceeding the limit
python decimate_simple.py

# Or decimate a specific file
python decimate_simple.py --file assets/main_body.stl

# Specify custom target face count (default: 150,000)
python decimate_simple.py --target 100000
```

The script automatically:
- Scans all STL files in `assets/`
- Creates backups (`*_original.stl`) before modifying
- Decimates to 150,000 faces (safe margin under 200k limit)
- Uses quadric edge collapse for quality preservation

### 4. Update Servo Mass Properties

If you need to update the servo mass (e.g., after re-exporting from Onshape):

```bash
# Set all e19_sts3215 servo parts to 56g (0.056 kg)
python3 update_servo_mass.py robot.xml

# Or specify a custom mass in kg
python3 update_servo_mass.py robot.xml --mass 0.050
```

The script:
- Automatically creates a backup (`robot.xml.backup`)
- Updates all 12 servo parts (24 geom elements: visual + collision)
- Sets mass to 56g (0.056 kg) to match real Feetech SCS225-C006 servos
- Can be re-run after URDF regeneration from CAD

## Robot Configuration

### Joint Configuration
The robot has 12 degrees of freedom:

| ctrl[] | Joint | Leg | Description |
|--------|-------|-----|-------------|
| 0 | `rb_hip` | Right-back | Hip abduction/adduction |
| 1 | `rb_thigh` | Right-back | Thigh flexion/extension |
| 2 | `rb_calf` | Right-back | Calf (knee) flexion |
| 3 | `lb_hip` | Left-back | Hip abduction/adduction |
| 4 | `lb_thigh` | Left-back | Thigh flexion/extension |
| 5 | `lb_calf` | Left-back | Calf (knee) flexion |
| 6 | `rf_hip` | Right-front | Hip abduction/adduction |
| 7 | `fr_thigh` | Right-front | Thigh flexion/extension |
| 8 | `fr_calf` | Right-front | Calf (knee) flexion |
| 9 | `fl_hip` | Front-left | Hip abduction/adduction |
| 10 | `fl_thigh` | Front-left | Thigh flexion/extension |
| 11 | `fl_calf` | Front-left | Calf (knee) flexion |

All joints are revolute (hinge) with `axis="0 0 1"` in their local frame. Position-controlled actuators with `kp=50`, `dampratio=1`.

### Physical Properties
- **Total bodies**: 14 (world + body + 12 leg segments)
- **Total mass**: ~1.35 kg (including 12 servos at 56g each)
- **Servo model**: Feetech STS3215 (56g each)
- **Degrees of freedom**: 18 (6 floating base + 12 joints)
- **Actuators**: 12 position-controlled joints
- **Communication**: SCServo protocol via USB serial
- **Real hardware baud rate**: 1,000,000 (1M baud)

## Troubleshooting

### Common Issues

**Error: "ModuleNotFoundError: No module named 'mujoco'"**
```bash
# Solution: Ensure virtual environment is activated and mujoco is installed
source ../.venv/bin/activate
pip install mujoco
```

**Error: "MUJOCO_PATH environment variable is not set" (Python 3.13t)**
```bash
# Solution: Use Python 3.12 instead of Python 3.13t (free-threading)
# MuJoCo doesn't have pre-built wheels for Python 3.13t
python3.12 -m venv .venv
source .venv/bin/activate
pip install mujoco
```

**Error: "No such file or directory: './scene.xml'"**
```bash
# Solution: Run from robot_model directory
cd robot_model
../.venv/bin/mjpython run_mujoco_viewer.py
```

**Error: "number of faces should be between 1 and 200000"**
```bash
# Solution: Check which meshes exceed the limit and decimate them
cd robot_model
source ../.venv/bin/activate

# Check all meshes
python decimate_simple.py --check

# Fix all meshes that exceed the limit
python decimate_simple.py
```

**Error: "launch_passive requires mjpython on macOS"**
```bash
# Solution: Use mjpython instead of python (required on Apple Silicon)
../.venv/bin/mjpython run_mujoco_viewer.py
```

### Onshape Export Issues

If export fails:
1. Check Onshape API credentials are set
2. Verify document URL in `config.json`
3. Ensure assembly follows onshape-to-robot conventions:
   - Use `dof_` prefix for joint mate connectors
   - Top-level assembly structure
   - Proper part naming

### Performance Optimization

For better simulation performance:
- Use decimated meshes (run `decimate_simple.py`)
- Adjust simulation timestep in MuJoCo
- Reduce visual complexity if needed

## Development

### Modifying the Model

1. **Edit in Onshape**: Make changes to the CAD model
2. **Re-export**: Run `onshape-to-robot config.json`
3. **Optimize meshes**: Run `decimate_simple.py` if needed
4. **Test simulation**: Run `mjpython run_mujoco_viewer.py`

### Integration with Control Software

This MuJoCo model can be integrated with:
- **Tauri Control App** (`../control_app/`) - Modern React/Rust interface
- **Legacy C++ App** (`../DesktopApp/`) - Original FLTK interface
- **Robot Firmware** (`../robot-firmware/`) - Embedded Rust control

## Related Documentation

- **Project Overview**: `../README.md`
- **Development Guide**: `../CLAUDE.md`
- **Control Application**: `../control_app/README.md`
- **onshape-to-robot docs**: [onshape-to-robot.readthedocs.io](https://onshape-to-robot.readthedocs.io/)
- **MuJoCo documentation**: [mujoco.readthedocs.io](https://mujoco.readthedocs.io/)