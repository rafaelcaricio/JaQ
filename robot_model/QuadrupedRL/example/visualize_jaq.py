#!/usr/bin/env python3
"""
MuJoCo visualization script for the JaQ quadruped robot.

This script loads the JaQ robot model and visualizes it with MuJoCo's
interactive viewer. You can control the robot with keyboard commands.

Usage:
    PYTHONPATH=./ python example/visualize_jaq.py
    PYTHONPATH=./ python example/visualize_jaq.py --gait trot
    PYTHONPATH=./ python example/visualize_jaq.py --gait stand --duration 30

Keyboard Controls:
    TAB     - Cycle through cameras
    SPACE   - Pause/resume simulation
    S/F     - Slower/Faster simulation
    D       - Toggle render every frame
    T       - Capture screenshot
    C       - Toggle contact forces
    H       - Hide/show menu
    ESC     - Quit
"""

import argparse
import os
import sys
import time
import math
import numpy as np

# Ensure we can import qdpgym
script_dir = os.path.dirname(os.path.abspath(__file__))
project_root = os.path.dirname(os.path.dirname(script_dir))
if project_root not in sys.path:
    sys.path.insert(0, project_root)

try:
    import mujoco
    import mujoco.viewer
except ImportError:
    print("Error: mujoco package not found. Install with: pip install mujoco")
    sys.exit(1)


# Joint order for JaQ robot
# Each leg has 3 joints: hip abduction (x-axis), hip flexion (y-axis), knee flexion (y-axis)
# Order: FR_hip, FR_thigh, FR_calf, FL_hip, FL_thigh, FL_calf,
#        RR_hip, RR_thigh, RR_calf, RL_hip, RL_thigh, RL_calf
JOINT_NAMES = [
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
]

# Stance pose (standing position)
STANCE_POSE = np.array([0.0, 0.5, -1.0] * 4)

# Joint limits from the model
JOINT_LIMITS = [
    (-1.0, 1.0),    # FR_hip
    (-1.5, 1.5),    # FR_thigh
    (-2.5, -0.3),   # FR_calf
    (-1.0, 1.0),    # FL_hip
    (-1.5, 1.5),    # FL_thigh
    (-2.5, -0.3),   # FL_calf
    (-1.0, 1.0),    # RR_hip
    (-1.5, 1.5),    # RR_thigh
    (-2.5, -0.3),   # RR_calf
    (-1.0, 1.0),    # RL_hip
    (-1.5, 1.5),    # RL_thigh
    (-2.5, -0.3),   # RL_calf
]


def get_model_path():
    """Get the path to the JaQ MuJoCo XML model."""
    script_dir = os.path.dirname(os.path.abspath(__file__))
    model_path = os.path.join(script_dir, '..', 'qdpgym', 'sim', 'resources', 'jaq', 'model', 'jaq.xml')
    if not os.path.exists(model_path):
        raise FileNotFoundError(f"Model file not found: {model_path}")
    return model_path


def clamp_joints(angles):
    """Clamp joint angles to within limits."""
    clamped = np.zeros_like(angles)
    for i, (angle, (lower, upper)) in enumerate(zip(angles, JOINT_LIMITS)):
        clamped[i] = np.clip(angle, lower, upper)
    return clamped


class TrotGaitGenerator:
    """Generate a trot gait pattern for the quadruped."""

    def __init__(self, period=1.0, amplitude=0.3):
        """
        Args:
            period: Time for one complete gait cycle (seconds)
            amplitude: Maximum joint angle deviation from stance
        """
        self.period = period
        self.amplitude = amplitude
        self.phase_offset = np.array([0, np.pi, 0, np.pi])  # FR, FL, RR, RL phase offsets

    def get_joint_angles(self, t):
        """Get joint angles at time t."""
        # Phase for each leg
        phases = 2 * np.pi * t / self.period + self.phase_offset

        # Hip abduction (minimal motion)
        hip_angles = 0.1 * np.sin(phases)

        # Hip flexion (main swinging motion)
        thigh_angles = STANCE_POSE[1::3] + self.amplitude * np.sin(phases)

        # Knee flexion (coordinated with thigh)
        calf_angles = STANCE_POSE[2::3] + self.amplitude * 0.8 * np.cos(phases)

        # Interleave joints for all legs
        angles = np.zeros(12)
        for i in range(4):
            angles[i*3 + 0] = hip_angles[i]
            angles[i*3 + 1] = thigh_angles[i]
            angles[i*3 + 2] = calf_angles[i]

        return clamp_joints(angles)


class StandPoseController:
    """Hold a stable standing pose."""

    def __init__(self, target_pose=STANCE_POSE, kp=50.0, kd=2.0):
        """
        Args:
            target_pose: Desired joint angles
            kp: Proportional gain
            kd: Derivative gain
        """
        self.target_pose = target_pose.copy()
        self.kp = kp
        self.kd = kd

    def get_torques(self, model, data):
        """Compute PD control torques."""
        qpos = np.array([data.joint(j).qpos for j in range(model.njnt)])
        qvel = np.array([data.joint(j).qvel for j in range(model.njnt)])

        # PD control
        error = self.target_pose - qpos
        torques = self.kp * error - self.kd * qvel

        # Clamp to torque limits
        torque_limits = 10.0
        torques = np.clip(torques, -torque_limits, torque_limits)

        return torques


def main():
    parser = argparse.ArgumentParser(description='Visualize JaQ robot in MuJoCo')
    parser.add_argument('--gait', type=str, default='stand',
                        choices=['stand', 'trot', 'sit'],
                        help='Gait pattern to execute')
    parser.add_argument('--duration', type=float, default=60,
                        help='Simulation duration in seconds')
    parser.add_argument('--timestep', type=float, default=0.002,
                        help='Physics timestep (default: 0.002 = 500Hz)')
    parser.add_argument('--no-gui', action='store_true',
                        help='Run without GUI (headless mode)')
    args = parser.parse_args()

    # Load the MuJoCo model
    model_path = get_model_path()
    print(f"Loading model from: {model_path}")

    model = mujoco.MjModel.from_xml_path(model_path)
    model.opt.timestep = args.timestep
    data = mujoco.MjData(model)

    # Print model info
    print(f"\nJaQ Robot Model Info:")
    print(f"  Joints: {model.njnt}")
    print(f"  Actuators: {model.nu}")
    print(f"  Bodies: {model.nbody}")
    print(f"  Geoms: {model.ngeom}")
    print(f"  Cameras: {model.ncam}")
    print(f"  Timestep: {model.opt.timestep * 1000:.1f}ms ({1/model.opt.timestep:.0f} Hz)")

    # Print camera names
    print(f"\nAvailable cameras:")
    for i in range(model.ncam):
        print(f"  [{i}] {model.camera(i).name}")

    # Initialize to stance pose
    for i, (jname, target_angle) in enumerate(zip(JOINT_NAMES, STANCE_POSE)):
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
        if joint_id >= 0:
            data.joint(joint_id).qpos = target_angle

    # Create controller
    if args.gait == 'trot':
        controller = TrotGaitGenerator(period=1.0, amplitude=0.3)
        print(f"\nGait: trot (period=1.0s)")
    elif args.gait == 'sit':
        # Sitting pose: legs folded under
        sit_pose = np.array([0.0, 1.0, -1.8] * 4)
        controller = StandPoseController(target_pose=sit_pose)
        print(f"\nGait: sit")
    else:  # stand
        controller = StandPoseController(target_pose=STANCE_POSE)
        print(f"\nGait: stand")

    print(f"\nControls: TAB=camera, SPACE=pause, S/F=slower/faster, H=hide menu, ESC=quit")
    print(f"Starting simulation...\n")

    # Simulation loop
    start_time = time.time()
    sim_time = 0.0
    step_count = 0

    if args.no_gui:
        # Headless mode
        print("Running in headless mode (no GUI)")
        while sim_time < args.duration:
            # Compute control
            if isinstance(controller, TrotGaitGenerator):
                # Position control for trot
                target_pos = controller.get_joint_angles(sim_time)
                for i, jname in enumerate(JOINT_NAMES):
                    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                    if joint_id >= 0:
                        j = data.joint(joint_id)
                        kp, kd = 50.0, 2.0
                        error = target_pos[i] - j.qpos
                        torque = kp * error - kd * j.qvel
                        actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname.replace('_joint', ''))
                        if actuator_id >= 0:
                            data.actuator(actuator_id).ctrl = np.clip(torque, -10, 10)
            else:
                # Torque control for stand/sit
                torques = controller.get_torques(model, data)
                for i, jname in enumerate(JOINT_NAMES):
                    actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname.replace('_joint', ''))
                    if actuator_id >= 0:
                        data.actuator(actuator_id).ctrl = torques[i]

            # Step physics
            mujoco.mj_step(model, data)
            sim_time += model.opt.timestep
            step_count += 1

            # Print status every second of sim time
            if step_count % int(1.0 / model.opt.timestep) == 0:
                base_pos = data.xpos[1]  # Torso position
                base_height = base_pos[2]
                print(f"Sim time: {sim_time:.1f}s | Base height: {base_height:.3f}m")

    else:
        # Interactive GUI mode
        with mujoco.viewer.launch_passive(model, data) as viewer:
            # Set camera to side view initially
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -20
            viewer.cam.distance = 0.8
            viewer.cam.lookat[:] = [0, 0, 0.15]

            # Close the viewer window after duration
            viewer.user_scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False

            while viewer.is_running() and sim_time < args.duration:
                # Compute control
                if isinstance(controller, TrotGaitGenerator):
                    # Position control for trot
                    target_pos = controller.get_joint_angles(sim_time)
                    for i, jname in enumerate(JOINT_NAMES):
                        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jname)
                        if joint_id >= 0:
                            j = data.joint(joint_id)
                            kp, kd = 50.0, 2.0
                            error = target_pos[i] - j.qpos
                            torque = kp * error - kd * j.qvel
                            actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname.replace('_joint', ''))
                            if actuator_id >= 0:
                                data.actuator(actuator_id).ctrl = np.clip(torque, -10, 10)
                else:
                    # Torque control for stand/sit
                    torques = controller.get_torques(model, data)
                    for i, jname in enumerate(JOINT_NAMES):
                        actuator_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, jname.replace('_joint', ''))
                        if actuator_id >= 0:
                            data.actuator(actuator_id).ctrl = torques[i]

                # Step physics
                mujoco.mj_step(model, data)
                sim_time += model.opt.timestep
                step_count += 1

                # Sync viewer
                viewer.sync()

                # Print status occasionally
                if step_count % int(0.5 / model.opt.timestep) == 0:
                    base_pos = data.xpos[1]  # Torso position
                    print(f"Sim time: {sim_time:.1f}s | Base: ({base_pos[0]:.2f}, {base_pos[1]:.2f}, {base_pos[2]:.3f})")

    print(f"\nSimulation ended after {sim_time:.1f}s ({step_count} steps)")


if __name__ == '__main__':
    main()
