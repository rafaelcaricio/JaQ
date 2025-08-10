# JaQ Robot MuJoCo Model

This directory contains the MuJoCo physics simulation model for the JaQ quadruped robot, exported from Onshape CAD using the `onshape-to-robot` tool.

## Overview

The model includes:
- **12 servo motors** (3 per leg: hip, thigh, calf)
- **4 legs** with full kinematics (front-left, front-right, back-left, back-right)
- **Physics-ready meshes** optimized for MuJoCo (face count < 200k per mesh)
- **Complete scene** with floor and lighting for simulation

## Prerequisites

### Required Software
```bash
# Install onshape-to-robot
pip install onshape-to-robot

# Install MuJoCo Python bindings
pip install mujoco

# Install mesh processing tools (for mesh optimization)
pip install pymeshlab
```

### Onshape API Setup
1. Create Onshape API credentials at [dev.onshape.com](https://dev.onshape.com)
2. Set environment variables:
   ```bash
   export ONSHAPE_ACCESS_KEY="your_access_key"
   export ONSHAPE_SECRET_KEY="your_secret_key"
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
├── decimate_simple.py          # Mesh optimization script
├── update_servo_mass.py        # Script to update servo mass to 56g
└── README.md                   # This file
```

## Usage

### 1. Export from Onshape (if needed)

If you need to re-export the model from Onshape:

```bash
# Export robot model
onshape-to-robot config.json
```

**Important**: The `config.json` must have `"output_format": "mujoco"` for MuJoCo export.

### 2. Run MuJoCo Simulation

```bash
# Launch MuJoCo viewer with physics simulation
mjpython run_mujoco_viewer.py
```

**Viewer Controls:**
- **Left mouse**: Rotate view
- **Right mouse**: Zoom
- **Middle mouse**: Pan view
- **Spacebar**: Pause/resume simulation
- **Esc**: Exit viewer

### 3. Mesh Optimization (if needed)

If you get face count errors, use the mesh decimation script:

```bash
# Reduce mesh complexity for MuJoCo compatibility
python3 decimate_simple.py
```

This script automatically:
- Identifies STL files with >200k faces
- Creates backups of original files  
- Decimates meshes to ~150k faces
- Maintains mesh quality while ensuring MuJoCo compatibility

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

| Joint | Type | Range | Description |
|-------|------|-------|-------------|
| `dof_fl_hip` | Revolute | Unlimited | Front-left hip |
| `dof_fl_thigh` | Revolute | Unlimited | Front-left thigh |
| `dof_fl_calf` | Revolute | Unlimited | Front-left calf |
| `dof_fr_hip` | Revolute | Unlimited | Front-right hip |
| `dof_fr_thigh` | Revolute | Unlimited | Front-right thigh |
| `dof_fr_calf` | Revolute | Unlimited | Front-right calf |
| `dof_bl_hip` | Revolute | Unlimited | Back-left hip |
| `dof_bl_thigh` | Revolute | Unlimited | Back-left thigh |
| `dof_bl_calf` | Revolute | Unlimited | Back-left calf |
| `dof_br_hip` | Revolute | Unlimited | Back-right hip |
| `dof_br_thigh` | Revolute | Unlimited | Back-right thigh |
| `dof_br_calf` | Revolute | Unlimited | Back-right calf |

### Physical Properties
- **Total bodies**: 13 (body + 12 leg segments)
- **Servo model**: Feetech SCS225-C006
- **Communication**: SCServo protocol via USB serial
- **Real hardware baud rate**: 1,000,000 (1M baud)

## Troubleshooting

### Common Issues

**Error: "No such file or directory: './scene.xml'"**
```bash
# Solution: Re-export with correct format
# Ensure config.json has "output_format": "mujoco"
onshape-to-robot config.json
```

**Error: "number of faces should be between 1 and 200000"**
```bash
# Solution: Decimate oversized meshes
python3 decimate_simple.py
```

**Error: "launch_passive requires mjpython on macOS"**
```bash
# Solution: Use mjpython instead of python3
mjpython run_mujoco_viewer.py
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