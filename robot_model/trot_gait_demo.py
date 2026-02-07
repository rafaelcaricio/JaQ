#!/usr/bin/env python3
"""
Trot gait walking demonstration for JaQ robot in MuJoCo.

This script demonstrates an autonomous trot gait where diagonal leg pairs
(RF+LB and FL+RB) move together with 180-degree phase offset.

Usage:
    cd robot_model
    mjpython trot_gait_demo.py
"""

import mujoco
import mujoco.viewer
import numpy as np
import time
import sys
from pathlib import Path


class TrotGaitController:
    """
    Trot gait controller for the JaQ quadruped robot.

    Diagonal leg pairs move together:
    - Pair A: RF (Right Front) + LB (Left Back)
    - Pair B: FL (Front Left) + RB (Right Back)

    The pairs alternate with a 180-degree phase offset.

    Actuator mapping (ctrl array indices):
    - RB (Right Back):  [0]=rb_hip, [1]=rb_thigh, [2]=rb_calf
    - LB (Left Back):   [3]=lb_hip, [4]=lb_thigh, [5]=lb_calf
    - RF (Right Front): [6]=rf_hip, [7]=fr_thigh, [8]=fr_calf
    - FL (Front Left):  [9]=fl_hip, [10]=fl_thigh, [11]=fl_calf
    """

    def __init__(self):
        # Gait parameters - conservative values for stability
        self.frequency = 0.5         # Hz (slow gait cycle)
        self.hip_amplitude = 0.15    # rad (hip swing for forward motion)
        self.thigh_amplitude = 0.2   # rad (thigh swing amplitude)
        self.calf_amplitude = 0.25   # rad (calf swing amplitude)

    def get_standing_ctrl(self):
        """Returns control values for neutral standing pose (all zeros)."""
        return np.zeros(12)

    def get_walking_ctrl(self, t):
        """
        Returns control values for trot gait at time t.

        Args:
            t: Current simulation time in seconds

        Returns:
            numpy array of 12 control values
        """
        phase = 2 * np.pi * self.frequency * t

        # Sinusoidal motion for diagonal pairs
        # Pair A: RF + LB move together
        # Pair B: FL + RB move together (180° out of phase)
        sin_a = np.sin(phase)              # RF + LB pair
        sin_b = np.sin(phase + np.pi)      # FL + RB pair

        ctrl = np.zeros(12)

        # RB (Right Back) - ctrl indices [0, 1, 2] - paired with FL (pair B)
        ctrl[0] = self.hip_amplitude * sin_b       # hip
        ctrl[1] = self.thigh_amplitude * sin_b     # thigh
        ctrl[2] = self.calf_amplitude * sin_b      # calf

        # LB (Left Back) - ctrl indices [3, 4, 5] - paired with RF (pair A)
        # Left side geometry is mirrored - all joints need sign inversion
        ctrl[3] = -self.hip_amplitude * sin_a      # hip
        ctrl[4] = -self.thigh_amplitude * sin_a    # thigh (inverted)
        ctrl[5] = -self.calf_amplitude * sin_a     # calf (inverted)

        # RF (Right Front) - ctrl indices [6, 7, 8] - paired with LB (pair A)
        ctrl[6] = self.hip_amplitude * sin_a       # hip
        ctrl[7] = self.thigh_amplitude * sin_a     # thigh
        ctrl[8] = self.calf_amplitude * sin_a      # calf

        # FL (Front Left) - ctrl indices [9, 10, 11] - paired with RB (pair B)
        # Left side geometry is mirrored - all joints need sign inversion
        ctrl[9] = -self.hip_amplitude * sin_b      # hip
        ctrl[10] = -self.thigh_amplitude * sin_b   # thigh (inverted)
        ctrl[11] = -self.calf_amplitude * sin_b    # calf (inverted)

        return ctrl


def initialize_robot(model, data):
    """
    Initialize robot in standing pose.

    The model already loads in the correct standing position with
    legs pointing down. All joint angles at 0 = standing pose.
    """
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)


def main():
    """Main entry point for trot gait demonstration."""
    scene_path = Path("scene.xml")
    if not scene_path.exists():
        print("Error: scene.xml not found!")
        print("Make sure you're running this from the robot_model directory.")
        return 1

    try:
        print("Loading MuJoCo model from scene.xml...")
        model = mujoco.MjModel.from_xml_path(str(scene_path))
        data = mujoco.MjData(model)

        print("JaQ Robot Trot Gait Demo")
        print("=" * 40)
        print(f"Model: {model.nbody} bodies, {model.nu} actuators")
        print(f"Timestep: {model.opt.timestep}s")

        # Initialize gait controller
        gait = TrotGaitController()
        print(f"Gait frequency: {gait.frequency} Hz")

        # Initialize robot
        initialize_robot(model, data)

        # Demo parameters
        stand_duration = 2.0  # seconds to stand before walking

        print("\nStarting simulation...")
        print("- Standing phase: 2 seconds")
        print("- Walking phase: continuous")
        print("- Press ESC to exit")

        with mujoco.viewer.launch_passive(model, data) as viewer:
            start_time = time.time()
            walk_start_time = None
            step = 0

            while viewer.is_running():
                step_start = time.time()
                elapsed = step_start - start_time

                # Phase control
                if elapsed < stand_duration:
                    # Standing phase
                    data.ctrl[:] = gait.get_standing_ctrl()
                else:
                    # Walking phase
                    if walk_start_time is None:
                        walk_start_time = elapsed
                        print("\nWalking started!")

                    walk_time = elapsed - walk_start_time
                    data.ctrl[:] = gait.get_walking_ctrl(walk_time)

                # Step simulation
                mujoco.mj_step(model, data)
                step += 1

                # Real-time sync
                time_until_next = model.opt.timestep - (time.time() - step_start)
                if time_until_next > 0:
                    time.sleep(time_until_next)

                # Update viewer
                if step % 10 == 0:
                    viewer.sync()

                # Print progress every 5 seconds of walking
                if walk_start_time and step % 2500 == 0:
                    walk_elapsed = elapsed - walk_start_time
                    pos = data.qpos[0:3]
                    print(f"Walk time: {walk_elapsed:.1f}s, Position: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}]")

        print("\nSimulation ended.")
        return 0

    except Exception as e:
        print(f"Error running simulation: {e}")
        import traceback
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    sys.exit(main())
