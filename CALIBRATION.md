# JaQ Robot Calibration System

## Overview

The JaQ robot now includes a comprehensive calibration system that allows you to:
- Save servo trim offsets and directions
- Define servo movement limits
- Capture and restore the robot's standing position
- Persist calibration data between sessions

## How to Use

### 1. Initial Setup

1. Launch the JaQ application
2. Connect to the robot using the serial port controls
3. Navigate to the **Calibration** tab

### 2. Calibration Workflow

#### Capturing Standing Position

1. Use the RAW, Angles, or Position controls to manually position your robot in the desired standing pose
2. Click **"Capture Standing Position"** to save the current servo positions
3. Click **"Save Calibration"** to write the configuration to disk

#### Testing Calibration

1. Move the robot to a different position using the controls
2. Click **"Move to Standing Position"** to verify the saved pose
3. The robot should return to the exact position you captured

#### Loading Saved Calibration

- The application automatically loads `jaq_calibration.txt` on startup
- Click **"Load Calibration"** to manually reload from the file
- This is useful after manually editing the calibration file

#### Resetting to Defaults

- Click **"Reset to Factory Defaults"** to revert all calibration data
- This uses the hardcoded trim values from the original servo configuration
- Remember to save after resetting if you want to keep the factory defaults

## Calibration File Format

The calibration data is stored in `jaq_calibration.txt` in a simple text format:

```
# JaQ Robot Calibration File
# Format: ServoID TrimOffset TrimDirection MinLimit MaxLimit StandingPosition
FL_HIP 1240 1 100 3995 2048
FL_KNEE 2839 -1 100 3995 1024
FL_ANKLE 2885 -1 100 3995 3072
...
```

### Fields Explained

- **ServoID**: Identifies which servo (FL_HIP, FL_KNEE, etc.)
- **TrimOffset**: Raw offset value for servo centering (0-4095)
- **TrimDirection**: Direction multiplier (1 or -1)
- **MinLimit**: Minimum safe servo position (typically 100)
- **MaxLimit**: Maximum safe servo position (typically 3995)
- **StandingPosition**: Raw servo position for standing pose (0-4095)

## Advanced Usage

### Manual Editing

You can manually edit `jaq_calibration.txt` to fine-tune calibration:

1. Open the file in a text editor
2. Modify the trim offsets or standing positions
3. Save the file
4. Click "Load Calibration" in the application
5. Test the new configuration

### Backup Calibration

It's recommended to backup your calibration file after getting the robot properly configured:

```bash
cp jaq_calibration.txt jaq_calibration.backup
```

### Factory Defaults

The factory default values are hardcoded in the application based on the original servo configuration. These are:

- Hip servos: 90° default angle
- Knee servos: -45° default angle
- Ankle servos: 90° default angle

## Technical Details

### Servo Coordinate System

- Raw servo values range from 0 to 4095 (12-bit)
- The trim offset centers the servo at the mechanical zero point
- The trim direction accounts for reversed servo mounting
- Angles are converted: `angle_rad = ((raw - offset) * direction) / 2048 * π`

### Standing Position Storage

The standing position stores raw servo values for all 12 servos:
- 3 servos per leg (Hip, Knee, Ankle)
- 4 legs (Front-Left, Front-Right, Back-Left, Back-Right)
- Total: 12 servo positions

## Troubleshooting

### Calibration Not Persisting

- Ensure you clicked "Save Calibration" after capturing the standing position
- Check that the application has write permissions in its directory
- Verify `jaq_calibration.txt` exists and contains 12 servo entries

### Robot Doesn't Move to Standing Position

- Ensure the serial connection is active
- Check that all servos are responding (use the Test button)
- Verify servo power is enabled
- Check the terminal output for error messages

### Servos Move in Wrong Direction

- The trim direction might be incorrect (-1 vs 1)
- Manually edit the calibration file to flip the direction
- Reload and test

### Servo Limits

Currently, the limits are stored but not actively enforced in the UI. This feature is reserved for future safety improvements.

## Future Enhancements

Planned improvements to the calibration system:

- Active limit enforcement to prevent servo damage
- Per-servo calibration wizard with step-by-step guidance
- Multiple pose storage (sitting, standing, walking start, etc.)
- Visual feedback showing current vs. target positions
- Undo/redo for calibration changes
