#!/usr/bin/env python3
"""
Interactive walking controller for JaQ robot in MuJoCo.

Uses the CAD-accurate model (scene.xml) with predefined gaits,
a yaw PID heading controller for drift correction, and keyboard control.

Controls (keys chosen to avoid MuJoCo viewer conflicts):
    G      - Go / stop walking
    Z      - Trot gait (diagonal pairs)
    X      - Walk gait (one leg at a time)
    V      - Pace gait (lateral pairs)
    =/+    - Speed up
    -/_    - Speed down
    ,/<    - Turn left (adjusts PID target heading)
    ./>    - Turn right (adjusts PID target heading)
    `      - Reset robot position
    ESC    - Quit

Usage:
    cd robot_model
    ../.venv/bin/mjpython walk_controller.py
"""

import mujoco
import mujoco.viewer
import numpy as np
import time
import sys
from pathlib import Path
from trot_gait_demo import YawPIDController

RB, LB, RF, FL = 0, 1, 2, 3
LEG_NAMES = ["RB", "LB", "RF", "FL"]
LEG_SLICES = [slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12)]

FOOT_GEOM_IDS = [48, 74, 100, 126]

# Per-leg joint signs derived from kinematic probing of the CAD model.
# Each array is [RB, LB, RF, FL].
#
# THIGH_FWD_SIGN: multiplier so that (positive_value * sign) moves the foot FORWARD.
# Empirical probe results (thigh +0.15 → foot dx):
#   RB: dx=-0.023 (backward) → forward = -1
#   LB: dx=+0.024 (forward)  → forward = +1
#   RF: dx=-0.028 (backward) → forward = -1
#   FL: dx=-0.019 (backward) → forward = -1
THIGH_FWD_SIGN = np.array([-1.0, +1.0, -1.0, -1.0])

# HIP_LEFT_SIGN: multiplier so that (positive_value * sign) moves foot to the LEFT.
# Probe (hip +0.15 → foot dy):
#   RB: dy=+0.008 → left = +1
#   LB: dy=+0.027 → left = +1
#   RF: dy=-0.026 → left = -1
#   FL: dy=-0.006 → left = -1
HIP_LEFT_SIGN = np.array([+1.0, +1.0, -1.0, -1.0])


class GaitScheduler:
    GAITS = {
        "trot": {
            # Diagonal pairs: (RB+FL) and (LB+RF)
            "phase_offsets": [0.0, 0.5, 0.5, 0.0],
            "duty_factor": 0.5,
            "cycle_time": 0.4,
        },
        "walk": {
            # Sequence: RB, RF, LB, FL with 75% duty
            "phase_offsets": [0.0, 0.5, 0.25, 0.75],
            "duty_factor": 0.75,
            "cycle_time": 1.0,
        },
        "pace": {
            # Lateral pairs: (RB+RF) and (LB+FL)
            "phase_offsets": [0.0, 0.5, 0.0, 0.5],
            "duty_factor": 0.5,
            "cycle_time": 0.5,
        },
    }

    def __init__(self, gait_type="trot"):
        self.phase = 0.0
        self.set_gait(gait_type)

    def set_gait(self, gait_type):
        self.gait_type = gait_type
        g = self.GAITS[gait_type]
        self.phase_offsets = g["phase_offsets"]
        self.duty_factor = g["duty_factor"]
        self.cycle_time = g["cycle_time"]

    def advance(self, dt):
        self.phase = (self.phase + dt / self.cycle_time) % 1.0

    def get_leg_state(self, leg):
        leg_phase = (self.phase + self.phase_offsets[leg]) % 1.0
        swing_duration = 1.0 - self.duty_factor

        if leg_phase < swing_duration:
            return leg_phase / swing_duration, True
        else:
            return (leg_phase - swing_duration) / self.duty_factor, False


class TrajectoryGenerator:
    def __init__(self):
        self.stride_length = 0.15
        self.step_height = 0.08

    def get_leg_targets(self, leg, phase, is_swing):
        fwd = THIGH_FWD_SIGN[leg]

        if is_swing:
            t = phase
            interp = 0.5 * (1.0 - np.cos(np.pi * t))
            thigh = fwd * self.stride_length * (2.0 * interp - 1.0)
            calf = -self.step_height * np.sin(np.pi * t)
            hip = 0.0
        else:
            t = phase
            thigh = fwd * self.stride_length * (1.0 - 2.0 * t)
            calf = 0.0
            hip = 0.0

        return np.array([hip, thigh, calf])


class WalkingController:
    TURN_RATE = 0.3

    def __init__(self, yaw_pid):
        self.scheduler = GaitScheduler("trot")
        self.trajectory = TrajectoryGenerator()
        self.yaw_pid = yaw_pid
        self.walking = False
        self.speed_scale = 1.0
        self.turn_direction = 0
        self._prev_ctrl = np.zeros(12)

    def set_gait(self, gait_type):
        self.scheduler.set_gait(gait_type)

    def set_speed(self, scale):
        self.speed_scale = np.clip(scale, 0.2, 2.0)
        self.trajectory.stride_length = 0.15 * self.speed_scale
        self.trajectory.step_height = 0.08 * self.speed_scale

    def update(self, data, dt):
        if self.yaw_pid.target_yaw is not None and self.turn_direction != 0:
            self.yaw_pid.target_yaw += self.turn_direction * self.TURN_RATE * dt

        if not self.walking:
            self._prev_ctrl *= 0.95
            return self._prev_ctrl.copy()

        hip_corrections = self.yaw_pid.update(data, dt)

        self.scheduler.advance(dt * self.speed_scale)

        ctrl = np.zeros(12)
        for leg in range(4):
            phase, is_swing = self.scheduler.get_leg_state(leg)
            targets = self.trajectory.get_leg_targets(leg, phase, is_swing)
            targets[0] += hip_corrections[leg]
            ctrl[LEG_SLICES[leg]] = targets

        alpha = 0.4
        smoothed = alpha * ctrl + (1.0 - alpha) * self._prev_ctrl
        self._prev_ctrl = smoothed.copy()
        return smoothed


def main():
    scene_path = Path("scene.xml")
    if not scene_path.exists():
        print("Error: scene.xml not found!")
        print("Run from the robot_model directory.")
        return 1

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    print("JaQ Robot Walking Controller")
    print("=" * 40)
    print(f"Model: {model.nbody} bodies, {model.nu} actuators")
    print(f"Timestep: {model.opt.timestep}s ({1/model.opt.timestep:.0f} Hz)")

    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    yaw_pid = YawPIDController(model)
    controller = WalkingController(yaw_pid)

    def key_callback(key):
        if key == 71:  # G - go/stop
            controller.walking = not controller.walking
            status = "WALKING" if controller.walking else "STOPPED"
            print(f"\n>> {status} ({controller.scheduler.gait_type})")
        elif key == 90:  # Z - trot
            controller.set_gait("trot")
            print("\n>> Gait: TROT")
        elif key == 88:  # X - walk
            controller.set_gait("walk")
            print("\n>> Gait: WALK")
        elif key == 86:  # V - pace
            controller.set_gait("pace")
            print("\n>> Gait: PACE")
        elif key == 61:  # = / + speed up
            controller.set_speed(controller.speed_scale + 0.1)
            print(f"\n>> Speed: {controller.speed_scale:.1f}x")
        elif key == 45:  # - / _ speed down
            controller.set_speed(controller.speed_scale - 0.1)
            print(f"\n>> Speed: {controller.speed_scale:.1f}x")
        elif key == 44:  # , turn left
            controller.turn_direction = min(controller.turn_direction + 1, 1)
            if controller.turn_direction == 0:
                print("\n>> Turn: STRAIGHT")
            else:
                print(f"\n>> Turn: {'LEFT' if controller.turn_direction > 0 else 'RIGHT'}")
        elif key == 46:  # . turn right
            controller.turn_direction = max(controller.turn_direction - 1, -1)
            if controller.turn_direction == 0:
                print("\n>> Turn: STRAIGHT")
            else:
                print(f"\n>> Turn: {'LEFT' if controller.turn_direction > 0 else 'RIGHT'}")
        elif key == 96:  # ` reset
            mujoco.mj_resetData(model, data)
            mujoco.mj_forward(model, data)
            controller.walking = False
            controller._prev_ctrl[:] = 0
            controller.scheduler.phase = 0.0
            controller.turn_direction = 0
            yaw_pid.target_yaw = None
            yaw_pid.integral = 0.0
            print("\n>> RESET")

    print("\nControls:")
    print("  G      - Go / stop walking")
    print("  Z/X/V  - Trot / Walk / Pace")
    print("  =/+    - Faster")
    print("  -/_    - Slower")
    print("  ,      - Turn left")
    print("  .      - Turn right")
    print("  `      - Reset position")
    print("  ESC    - Quit")
    print("\nStarting simulation... Press G to walk.\n")

    with mujoco.viewer.launch_passive(
        model, data, key_callback=key_callback
    ) as viewer:
        viewer.cam.azimuth = 135
        viewer.cam.elevation = -20
        viewer.cam.distance = 0.7
        viewer.cam.lookat[:] = [0, 0, 0.15]

        step = 0
        last_print = 0

        while viewer.is_running():
            step_start = time.time()

            data.ctrl[:] = controller.update(data, model.opt.timestep)
            mujoco.mj_step(model, data)
            step += 1

            elapsed = time.time() - step_start
            sleep_time = model.opt.timestep - elapsed
            if sleep_time > 0:
                time.sleep(sleep_time)

            if step % 10 == 0:
                viewer.sync()

            if step % 50 == 0:
                body_pos = data.qpos[0:3]
                viewer.cam.lookat[:] = body_pos

            now = time.time()
            if controller.walking and now - last_print > 3.0:
                pos = data.qpos[0:3]
                yaw = yaw_pid.get_yaw(data, model.opt.timestep)
                yaw_err = 0.0
                if yaw_pid.target_yaw is not None:
                    yaw_err = yaw_pid.target_yaw - yaw
                    yaw_err = (yaw_err + np.pi) % (2 * np.pi) - np.pi
                print(
                    f"  pos=[{pos[0]:+.3f}, {pos[1]:+.3f}, {pos[2]:.3f}] "
                    f"yaw={np.degrees(yaw):+.1f}deg err={np.degrees(yaw_err):+.1f}deg "
                    f"gait={controller.scheduler.gait_type} "
                    f"speed={controller.speed_scale:.1f}x"
                )
                last_print = now

    print("\nSimulation ended.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
