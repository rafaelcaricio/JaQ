# JaQ Robot Animation System

## Overview

The JaQ robot features a comprehensive keyframe-based animation system that allows you to:
- Create custom animations with multiple keyframes
- Play back animations with smooth interpolation
- Use predefined animations (Walk Cycle, Stand, Sit)
- Save and load animations from files
- Control playback speed and looping
- Capture current robot poses as keyframes

## Quick Start

### 1. Load the Walk Cycle Animation

1. Navigate to the **Animation** tab
2. Click **Walk Cycle** button to load the predefined walking animation
3. Click **Play** to start the walking motion
4. Adjust speed with the **Speed** slider (0.1x to 3.0x)

### 2. Using Preset Poses

**Standing Pose:**
- Click **Stand** to move the robot to a standing position
- This applies the pose immediately

**Sitting Pose:**
- Click **Sit** to move the robot to a sitting position
- Front legs extended, back legs folded

## Animation Concepts

### Keyframes

A **keyframe** is a snapshot of all 12 servo positions at a specific time. Each keyframe stores:
- **Time**: When this pose should occur (in seconds)
- **Servo Angles**: The angle for each of the 12 servos (in radians internally)

### Interpolation

The animation system automatically interpolates (smoothly transitions) between keyframes using linear interpolation. This creates smooth motion without requiring you to define every intermediate position.

### Animation Properties

- **Name**: Human-readable identifier for the animation
- **Duration**: Total length based on the last keyframe's time
- **Loop**: Whether the animation repeats when it reaches the end
- **Keyframe Count**: Number of poses in the animation

## Creating Custom Animations

### Method 1: Capture Keyframes

1. **Load or create a starting animation**
   - Click a preset button (Walk/Stand/Sit), or
   - Start with an empty animation by capturing your first keyframe

2. **Position the robot**
   - Use RAW, Angles, or Position tabs to move servos
   - Create the desired pose

3. **Capture the keyframe**
   - Click **Capture Keyframe**
   - Enter the time (in seconds) when this pose should occur
   - Click OK

4. **Repeat for additional poses**
   - Create the next pose
   - Capture at a later time
   - Build up your animation sequence

5. **Save your work**
   - Click **Save Animation** to write to `jaq_animation.txt`

### Method 2: Edit Animation Files

Animation files are human-readable text format:

```
# JaQ Animation File
# Name: My Custom Animation
NAME My Custom Animation
LOOP 1
KEYFRAMES 3
0.0 0.0 -0.785 1.57 0.0 -0.785 1.57 0.0 -0.785 1.57 0.0 -0.785 1.57
0.5 0.349 -0.349 1.22 -0.349 -1.047 1.75 -0.349 -1.047 1.75 0.349 -0.349 1.22
1.0 0.0 -0.785 1.57 0.0 -0.785 1.57 0.0 -0.785 1.57 0.0 -0.785 1.57
```

**Format:**
- `NAME`: Animation name
- `LOOP`: 1 for looping, 0 for one-shot
- `KEYFRAMES`: Number of keyframes
- Each data line: `time servo0_rad servo1_rad ... servo11_rad`

## Walk Cycle Animation Explained

The predefined walk cycle uses a **trot gait** - a common quadruped walking pattern where diagonal legs move together:

### Phase 1 (0.0s - 0.25s)
- **FL (Front-Left) & BR (Back-Right)**: Lift and move forward
- **FR (Front-Right) & BL (Back-Left)**: Plant on ground, push body forward

### Phase 2 (0.25s - 0.5s)
- All four legs planted
- Body moves forward

### Phase 3 (0.5s - 0.75s)
- **FR & BL**: Lift and move forward
- **FL & BR**: Plant on ground, push body forward

### Phase 4 (0.75s - 1.0s)
- Return to starting position
- Animation loops back to Phase 1

### Gait Parameters

```cpp
Hip swing: ±20° forward/backward
Knee lift: -20° (lifted) to -60° (planted)
Ankle adjustment: 70° (up) to 100° (down)
Total cycle duration: 1.0 second
```

## Playback Controls

### Play Button (Green)
- Starts animation playback
- Sends servo commands to hardware
- Updates UI in real-time
- If paused, resumes from current position

### Pause Button (Yellow)
- Pauses playback at current frame
- Maintains current time position
- Click Play to resume

### Stop Button (Red)
- Stops playback
- Resets time to 0.0 seconds
- Returns to first keyframe pose

### Speed Slider
- Range: 0.1x to 3.0x
- 1.0x = Normal speed (real-time)
- 0.5x = Half speed (slower, smoother)
- 2.0x = Double speed (faster movement)

## File Operations

### Saving Animations

1. Create or modify an animation
2. Click **Save Animation**
3. Animation saved to: `jaq_animation.txt`
4. File can be backed up or shared

### Loading Animations

1. Ensure `jaq_animation.txt` exists in the application directory
2. Click **Load Animation**
3. Animation replaces current loaded animation
4. Review in Animation Status display

## Animation Status Display

Shows real-time information:

```
Animation: Walk Cycle
Duration: 1.00s
Keyframes: 5
Loop: Yes
Current Time: 0.42s
Speed: 1.00x
Status: PLAYING
```

## Technical Details

### Servo Ordering

The 12 servos are ordered as:
```
0:  FL_HIP    (Front-Left Hip)
1:  FL_KNEE   (Front-Left Knee)
2:  FL_ANKLE  (Front-Left Ankle)
3:  FR_HIP    (Front-Right Hip)
4:  FR_KNEE   (Front-Right Knee)
5:  FR_ANKLE  (Front-Right Ankle)
6:  BL_HIP    (Back-Left Hip)
7:  BL_KNEE   (Back-Left Knee)
8:  BL_ANKLE  (Back-Left Ankle)
9:  BR_HIP    (Back-Right Hip)
10: BR_KNEE   (Back-Right Knee)
11: BR_ANKLE  (Back-Right Ankle)
```

### Coordinate Systems

**Internal Storage**: Radians (-π to π)
**UI Display**: Degrees (-180° to 180°)
**Servo Hardware**: Raw values (0-4095)

Conversions are automatic based on calibration.

### Update Rate

- Animation timer: 30 FPS (33.3ms per frame)
- Smooth interpolation between keyframes
- UI updates synchronized with playback

### Memory Management

- Animations stored in memory during playback
- File I/O only on save/load operations
- Single active animation at a time

## Best Practices

### Creating Smooth Animations

1. **Start and End Aligned**: For looping animations, make sure first and last keyframes are similar
2. **Gradual Changes**: Don't make extreme angle changes between adjacent keyframes
3. **Test at Slow Speed**: Use 0.5x speed to check for jerky motion
4. **Even Timing**: Space keyframes evenly for consistent motion

### Safety Considerations

1. **Test Without Power**: Verify animations in the UI before connecting hardware
2. **Start Slow**: Test new animations at 0.5x speed first
3. **Check Range**: Ensure servo angles are within safe limits
4. **Emergency Stop**: Keep the Power Off button accessible

### Performance Tips

1. **Keyframe Count**: 3-10 keyframes per second of animation is typical
2. **File Size**: More keyframes = larger files but smoother motion
3. **Loop Duration**: Keep loops to 1-3 seconds for repeating motions
4. **Speed Range**: Most animations work best at 0.5x to 2.0x speed

## Example Workflows

### Creating a Wave Animation

1. Load Standing pose
2. Position: Move one leg's ankle up
3. Capture keyframe at 0.0s
4. Move ankle higher
5. Capture at 0.3s
6. Return ankle to neutral
7. Capture at 0.6s
8. Save animation
9. Set loop = true in file
10. Load and play!

### Creating a Dance Sequence

1. Create standing keyframe at 0.0s
2. Create lean left keyframe at 0.5s
3. Create lean right keyframe at 1.0s
4. Create spin keyframe at 1.5s
5. Return to standing at 2.0s
6. Save and test
7. Adjust timing for rhythm
8. Add more keyframes for complexity

## Troubleshooting

### Animation Won't Play

**Problem**: Clicking Play does nothing
**Solution**:
- Check that an animation is loaded (check Animation Status)
- Load a preset or animation file first

### Jerky Motion

**Problem**: Robot moves in jumps, not smoothly
**Solution**:
- Add more keyframes between existing ones
- Reduce speed to check if it's an interpolation issue
- Ensure serial connection is stable

### Animation Doesn't Loop

**Problem**: Animation plays once then stops
**Solution**:
- Check Loop status in Animation Status display
- Edit animation file: change `LOOP 0` to `LOOP 1`
- Reload the animation

### Servos Don't Move During Playback

**Problem**: UI updates but servos don't move
**Solution**:
- Check serial connection (must be open)
- Verify servos are powered (click Power button)
- Test individual servos in RAW/Angles tab first

### Wrong Poses

**Problem**: Robot moves to unexpected positions
**Solution**:
- Check calibration is loaded correctly
- Verify trim offsets in `jaq_calibration.txt`
- Load Standing pose to reset to known good state

## Advanced Topics

### Creating Gaits

Different quadruped gaits for different speeds:

- **Walk**: One leg at a time, very stable
- **Trot**: Diagonal pairs (default), good balance of speed and stability
- **Pace**: Same-side pairs, less stable but faster
- **Gallop**: All legs off ground briefly, fastest but requires tuning

### Dynamic Balance

Future enhancements could include:
- Center of mass calculation
- Stability margin checking
- Adaptive gait based on terrain
- IMU integration for balance feedback

### Procedural Animation

Instead of keyframes, generate animations programmatically:
- Sine waves for oscillating motion
- Bezier curves for smooth paths
- Physics-based motion
- Sensor-reactive behaviors

## File Format Specification

### Header Section
```
# JaQ Animation File
# (Comments start with #)
NAME <animation_name>
LOOP <0_or_1>
KEYFRAMES <count>
```

### Data Section
```
<time> <s0> <s1> <s2> <s3> <s4> <s5> <s6> <s7> <s8> <s9> <s10> <s11>
```

- `time`: Float, seconds from start
- `s0-s11`: Float, angles in radians
- Each keyframe on one line
- Keyframes should be in chronological order

### Example Complete File

```
# JaQ Animation File
# Name: Simple Stand
# Format: Time Servo0 Servo1 ... Servo11 (angles in radians)

NAME Simple Stand
LOOP 0
KEYFRAMES 1
0.0 0.0 -0.785398 1.5708 0.0 -0.785398 1.5708 0.0 -0.785398 1.5708 0.0 -0.785398 1.5708
```

## Future Enhancements

Planned improvements:
- [ ] Timeline editor with visual keyframe editing
- [ ] Multiple animation sequences
- [ ] Blend between animations
- [ ] Animation layers (e.g., walk + look around)
- [ ] Import/export to standard animation formats
- [ ] Inverse kinematics constraint-based animation
- [ ] Motion capture import
- [ ] Real-time animation recording from manual control
