#!/usr/bin/env python3
"""
IK-based trot gait walking demonstration for JaQ robot in MuJoCo.

Uses iterative Jacobian-based inverse kinematics to pre-compute foot
trajectories that achieve proper ground clearance on all four legs.
Diagonal leg pairs (RB+FL and LB+RF) move together with 180-degree
phase offset.

A yaw PID controller reads simulated IMU data (gyro + quaternion) to
dynamically correct heading drift via hip joint offsets, replacing the
previous static HIP_BIAS approach.

Usage:
    cd robot_model
    ../.venv/bin/mjpython trot_gait_demo.py
"""

import mujoco
import mujoco.viewer
import numpy as np
import time
import sys
from pathlib import Path

RB, LB, RF, FL = 0, 1, 2, 3
LEG_NAMES = ["RB", "LB", "RF", "FL"]
FOOT_GEOM_NAMES = ["rb_foot", "lb_foot", "rf_foot", "fl_foot"]
CTRL_SLICES = [slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12)]
QPOS_INDICES = [[7, 8, 9], [10, 11, 12], [13, 14, 15], [16, 17, 18]]

PHASE_OFFSETS = np.array([0.5, 0.0, 0.0, 0.5])
STEP_HEIGHTS = np.array([0.040, 0.040, 0.035, 0.035])
STRIDE = 0.015
FREQUENCY = 1.2

N_SAMPLES = 40
IK_ITERATIONS = 8
IK_DELTA = 1e-4


def compute_jacobian(model, data, leg_idx, foot_geom_id):
    qpos_ids = QPOS_INDICES[leg_idx]
    saved_qpos = data.qpos.copy()
    jac = np.zeros((3, 3))

    for j, qid in enumerate(qpos_ids):
        data.qpos[:] = saved_qpos
        data.qpos[qid] += IK_DELTA
        mujoco.mj_kinematics(model, data)
        pos_plus = data.geom_xpos[foot_geom_id].copy()

        data.qpos[:] = saved_qpos
        data.qpos[qid] -= IK_DELTA
        mujoco.mj_kinematics(model, data)
        pos_minus = data.geom_xpos[foot_geom_id].copy()

        jac[:, j] = (pos_plus - pos_minus) / (2 * IK_DELTA)

    data.qpos[:] = saved_qpos
    mujoco.mj_kinematics(model, data)
    return jac


def iterative_ik(model, data, leg_idx, foot_geom_id, target_displacement):
    qpos_ids = QPOS_INDICES[leg_idx]
    saved_qpos = data.qpos.copy()

    mujoco.mj_kinematics(model, data)
    initial_foot_pos = data.geom_xpos[foot_geom_id].copy()
    target_pos = initial_foot_pos + target_displacement

    for _ in range(IK_ITERATIONS):
        jac = compute_jacobian(model, data, leg_idx, foot_geom_id)
        current_pos = data.geom_xpos[foot_geom_id].copy()
        error = target_pos - current_pos

        try:
            dq = np.linalg.lstsq(jac, error, rcond=None)[0]
        except np.linalg.LinAlgError:
            break

        dq = np.clip(dq, -0.3, 0.3)
        for i, qid in enumerate(qpos_ids):
            data.qpos[qid] += dq[i]
        mujoco.mj_kinematics(model, data)

    result = np.array([data.qpos[qid] - saved_qpos[qid] for qid in qpos_ids])

    data.qpos[:] = saved_qpos
    mujoco.mj_kinematics(model, data)
    return result


def precompute_ik_tables(model, data):
    foot_geom_ids = []
    for name in FOOT_GEOM_NAMES:
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        if gid < 0:
            print(f"Error: foot geom '{name}' not found in model")
            sys.exit(1)
        foot_geom_ids.append(gid)

    ik_tables = np.zeros((4, N_SAMPLES, 3))

    for leg in range(4):
        for i in range(N_SAMPLES):
            phase = i / N_SAMPLES

            if phase < 0.5:
                swing_phase = phase / 0.5
                dx = -STRIDE * np.cos(np.pi * swing_phase)
                dz = STEP_HEIGHTS[leg] * np.sin(np.pi * swing_phase)
            else:
                stance_phase = (phase - 0.5) / 0.5
                dx = STRIDE * np.cos(np.pi * stance_phase)
                dz = 0.0

            target = np.array([dx, 0.0, dz])
            angles = iterative_ik(model, data, leg, foot_geom_ids[leg], target)
            ik_tables[leg, i] = angles

    return ik_tables


class YawPIDController:
    def __init__(self, model, lateral_correction=False):
        self.kp = 0.4
        self.kd = 0.05
        self.ki = 0.02
        self.integral = 0.0
        self.max_integral = 0.5
        self.max_correction = 0.12
        self.target_yaw = None

        self.lateral_correction = lateral_correction
        self.lateral_kp = 0.5
        self.max_yaw_offset = 0.15
        self.initial_pos = None
        self.base_target_yaw = None

        self.gyro_adr = model.sensor_adr[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")]

    @staticmethod
    def extract_yaw(quat):
        w, x, y, z = quat
        return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def get_yaw(self, data, dt):
        return self.extract_yaw(data.qpos[3:7])

    def update(self, data, dt):
        yaw = self.get_yaw(data, dt)

        if self.target_yaw is None:
            self.target_yaw = yaw
            self.base_target_yaw = yaw
            self.initial_pos = data.qpos[0:2].copy()
            return np.zeros(4)

        if self.lateral_correction and self.initial_pos is not None:
            dx = data.qpos[0] - self.initial_pos[0]
            dy = data.qpos[1] - self.initial_pos[1]
            cos_h = np.cos(self.base_target_yaw)
            sin_h = np.sin(self.base_target_yaw)
            lateral_error = -sin_h * dx + cos_h * dy
            yaw_offset = -self.lateral_kp * lateral_error
            yaw_offset = np.clip(yaw_offset, -self.max_yaw_offset, self.max_yaw_offset)
            self.target_yaw = self.base_target_yaw + yaw_offset

        error = self.target_yaw - yaw
        error = (error + np.pi) % (2 * np.pi) - np.pi

        self.integral = np.clip(self.integral + error * dt,
                                -self.max_integral, self.max_integral)

        yaw_rate = data.sensordata[self.gyro_adr + 2]

        correction = self.kp * error - self.kd * yaw_rate + self.ki * self.integral
        correction = np.clip(correction, -self.max_correction, self.max_correction)

        return np.array([0.0, 0.0, -correction, +correction])


class IKTrotGaitController:
    def __init__(self, ik_tables):
        self.ik_tables = ik_tables
        self.frequency = FREQUENCY

    def get_walking_ctrl(self, t, hip_corrections=None):
        ctrl = np.zeros(12)
        for leg in range(4):
            phase = (self.frequency * t + PHASE_OFFSETS[leg]) % 1.0
            idx_float = phase * N_SAMPLES
            idx0 = int(idx_float) % N_SAMPLES
            idx1 = (idx0 + 1) % N_SAMPLES
            frac = idx_float - int(idx_float)

            angles = (1 - frac) * self.ik_tables[leg, idx0] + frac * self.ik_tables[leg, idx1]
            if hip_corrections is not None:
                angles[0] += hip_corrections[leg]
            ctrl[CTRL_SLICES[leg]] = angles
        return ctrl


def main():
    scene_path = Path("scene.xml")
    if not scene_path.exists():
        print("Error: scene.xml not found!")
        print("Run from the robot_model directory.")
        return 1

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    print("JaQ Robot IK Trot Gait Demo")
    print("=" * 40)
    print(f"Model: {model.nbody} bodies, {model.nu} actuators")

    print("\nPre-computing IK lookup tables...")
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    ik_tables = precompute_ik_tables(model, data)

    for leg in range(4):
        thigh_range = ik_tables[leg, :, 1].max() - ik_tables[leg, :, 1].min()
        calf_range = ik_tables[leg, :, 2].max() - ik_tables[leg, :, 2].min()
        print(f"  {LEG_NAMES[leg]}: thigh range={np.degrees(thigh_range):.1f}deg, "
              f"calf range={np.degrees(calf_range):.1f}deg")

    gait = IKTrotGaitController(ik_tables)
    yaw_pid = YawPIDController(model, lateral_correction=True)
    print(f"\nFrequency: {gait.frequency} Hz")
    print(f"Step heights: {[f'{h*1000:.0f}mm' for h in STEP_HEIGHTS]}")
    print(f"Stride: {STRIDE*1000:.0f}mm")
    print(f"Yaw PID: Kp={yaw_pid.kp}, Kd={yaw_pid.kd}, Ki={yaw_pid.ki}")

    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    stand_duration = 2.0
    print(f"\n- Standing: {stand_duration:.0f} seconds")
    print("- Walking: continuous")
    print("- Press ESC to exit")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start_time = time.time()
        walk_start_time = None
        step = 0

        while viewer.is_running():
            step_start = time.time()
            elapsed = step_start - start_time

            if elapsed < stand_duration:
                data.ctrl[:] = 0
            else:
                if walk_start_time is None:
                    walk_start_time = elapsed
                    print("\nWalking started!")

                walk_time = elapsed - walk_start_time
                hip_corr = yaw_pid.update(data, model.opt.timestep)
                data.ctrl[:] = gait.get_walking_ctrl(walk_time, hip_corrections=hip_corr)

            mujoco.mj_step(model, data)
            step += 1

            time_until_next = model.opt.timestep - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)

            if step % 10 == 0:
                viewer.sync()

            if walk_start_time and step % 2500 == 0:
                pos = data.qpos[0:3]
                walk_elapsed = elapsed - walk_start_time
                yaw = yaw_pid.get_yaw(data, model.opt.timestep)
                yaw_err = 0.0
                if yaw_pid.target_yaw is not None:
                    yaw_err = yaw_pid.target_yaw - yaw
                    yaw_err = (yaw_err + np.pi) % (2 * np.pi) - np.pi
                print(
                    f"Walk time: {walk_elapsed:.1f}s, "
                    f"Pos: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}], "
                    f"Yaw: {np.degrees(yaw):.1f}deg, "
                    f"Yaw err: {np.degrees(yaw_err):.1f}deg"
                )

    print("\nSimulation ended.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
