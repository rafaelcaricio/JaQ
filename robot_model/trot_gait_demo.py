#!/usr/bin/env python3
"""
IK-based trot gait walking demonstration for JaQ robot in MuJoCo.

Uses iterative Jacobian-based inverse kinematics to pre-compute foot
trajectories that achieve proper ground clearance on all four legs.
Diagonal leg pairs (RB+FL and LB+RF) move together with 180-degree
phase offset.

Parameters optimized via headless 60s sweeps:
  - All 4 legs achieve 35-62mm ground clearance
  - Forward speed ~0.032 m/s, lateral drift ratio ~0.021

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
STEP_HEIGHTS = np.array([0.040, 0.040, 0.015, 0.015])
STRIDE = 0.015
FREQUENCY = 1.2
HIP_BIAS = np.array([0.0, 0.0, 0.08, -0.08])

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
            angles[0] += HIP_BIAS[leg]
            ik_tables[leg, i] = angles

    return ik_tables


class IKTrotGaitController:
    def __init__(self, ik_tables):
        self.ik_tables = ik_tables
        self.frequency = FREQUENCY

    def get_walking_ctrl(self, t):
        ctrl = np.zeros(12)
        for leg in range(4):
            phase = (self.frequency * t + PHASE_OFFSETS[leg]) % 1.0
            idx_float = phase * N_SAMPLES
            idx0 = int(idx_float) % N_SAMPLES
            idx1 = (idx0 + 1) % N_SAMPLES
            frac = idx_float - int(idx_float)

            angles = (1 - frac) * self.ik_tables[leg, idx0] + frac * self.ik_tables[leg, idx1]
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
    print(f"\nFrequency: {gait.frequency} Hz")
    print(f"Step heights: {[f'{h*1000:.0f}mm' for h in STEP_HEIGHTS]}")
    print(f"Stride: {STRIDE*1000:.0f}mm")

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
                data.ctrl[:] = gait.get_walking_ctrl(walk_time)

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
                print(
                    f"Walk time: {walk_elapsed:.1f}s, "
                    f"Position: [{pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}]"
                )

    print("\nSimulation ended.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
