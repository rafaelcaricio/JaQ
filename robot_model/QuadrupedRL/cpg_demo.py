#!/usr/bin/env python3
"""
CPG trot gait demo for JaQ robot in MuJoCo.

Validates the CPG phase oscillator by driving the robot with coupled oscillators
and Jacobian-based IK (same approach as trot_gait_demo.py). The CPG replaces
the fixed phase-offset lookup table with dynamically coupled oscillators.

IK is precomputed into lookup tables at startup for real-time viewer performance.

Usage:
    cd robot_model
    ../.venv/bin/mjpython QuadrupedRL/cpg_demo.py
"""

import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from cpg.oscillator import PhaseOscillator

PI = np.pi
FOOT_GEOM_NAMES = ["rb_foot", "lb_foot", "rf_foot", "fl_foot"]
LEG_NAMES = ["RB", "LB", "RF", "FL"]
CTRL_SLICES = [slice(0, 3), slice(3, 6), slice(6, 9), slice(9, 12)]
QPOS_INDICES = [[7, 8, 9], [10, 11, 12], [13, 14, 15], [16, 17, 18]]
IK_ITERATIONS = 8
IK_DELTA = 1e-4
IK_TABLE_SAMPLES = 40

TROT_PHASES = np.array([PI, 0.0, 0.0, PI])  # RB+FL diagonal, LB+RF diagonal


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
    target_pos = data.geom_xpos[foot_geom_id].copy() + target_displacement
    for _ in range(IK_ITERATIONS):
        jac = compute_jacobian(model, data, leg_idx, foot_geom_id)
        error = target_pos - data.geom_xpos[foot_geom_id].copy()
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


def phase_to_foot_displacement(phase, stride, height):
    if phase < PI:
        progress = phase / PI
        dx = -stride * np.cos(PI * progress)
        dz = height * np.sin(PI * progress)
    else:
        progress = (phase - PI) / PI
        dx = stride * np.cos(PI * progress)
        dz = 0.0
    return np.array([dx, 0.0, dz])


def precompute_ik_tables(model, data, foot_geom_ids, stride, step_heights):
    n = IK_TABLE_SAMPLES
    tables = np.zeros((4, n, 3))
    phases = np.linspace(0, 2 * PI, n, endpoint=False)

    for leg in range(4):
        for i, phase in enumerate(phases):
            disp = phase_to_foot_displacement(phase, stride, step_heights[leg])
            tables[leg, i] = iterative_ik(model, data, leg, foot_geom_ids[leg], disp)

    return tables, phases


def lookup_ik(tables, table_phases, phase):
    n = len(table_phases)
    phase = phase % (2 * PI)
    idx = phase / (2 * PI) * n
    i0 = int(idx) % n
    i1 = (i0 + 1) % n
    frac = idx - int(idx)
    return tables[i0] * (1 - frac) + tables[i1] * frac


def main():
    scene_path = Path(__file__).parent.parent / "scene.xml"
    if not scene_path.exists():
        print(f"Error: {scene_path} not found!")
        return 1

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    dt_policy = 0.02
    num_substeps = int(dt_policy / model.opt.timestep)

    osc = PhaseOscillator(dt=dt_policy, base_freq=1.2, coupling_strength=5.0,
                          init_phases=TROT_PHASES)

    foot_geom_ids = []
    for name in FOOT_GEOM_NAMES:
        gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
        if gid < 0:
            print(f"Error: geom '{name}' not found")
            return 1
        foot_geom_ids.append(gid)

    stride = 0.015
    step_heights = np.array([0.040, 0.040, 0.035, 0.035])

    print("JaQ CPG Trot Gait Demo")
    print("=" * 40)
    print(f"CPG base freq: {osc.base_freq} Hz, coupling K={osc.K}")
    print(f"Stride: {stride*1000:.0f}mm")
    print(f"Step heights: {[f'{h*1000:.0f}mm' for h in step_heights]}")
    print(f"Policy: {1/dt_policy:.0f} Hz, {num_substeps} substeps")

    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    # Settle into standing pose
    for _ in range(1000):
        data.ctrl[:] = 0
        mujoco.mj_step(model, data)

    print("Precomputing IK tables...")
    ik_tables, table_phases = precompute_ik_tables(
        model, data, foot_geom_ids, stride, step_heights
    )
    print(f"  {IK_TABLE_SAMPLES} samples per leg, 4 legs")

    # Reset after IK precomputation
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    stand_duration = 2.0
    walk_start_time = None
    policy_step = 0

    print(f"\nPress ESC to exit")

    with mujoco.viewer.launch_passive(model, data) as viewer:
        start_time = time.time()

        while viewer.is_running():
            step_start = time.time()
            elapsed = step_start - start_time

            if elapsed < stand_duration:
                data.ctrl[:] = 0
                for _ in range(num_substeps):
                    mujoco.mj_step(model, data)
                viewer.sync()
            else:
                if walk_start_time is None:
                    walk_start_time = elapsed
                    osc.reset()
                    print("\nWalking started!")

                phases = osc.step(np.zeros(4))

                ctrl = np.zeros(12)
                for leg in range(4):
                    ctrl[CTRL_SLICES[leg]] = lookup_ik(
                        ik_tables[leg], table_phases, phases[leg]
                    )

                prev_ctrl = data.ctrl.copy()
                for sub in range(num_substeps):
                    weight = (sub + 1) / num_substeps
                    data.ctrl[:] = weight * ctrl + (1 - weight) * prev_ctrl
                    mujoco.mj_step(model, data)

                policy_step += 1
                viewer.sync()

            time_until_next = dt_policy - (time.time() - step_start)
            if time_until_next > 0:
                time.sleep(time_until_next)

            if walk_start_time and policy_step > 0 and policy_step % 250 == 0:
                pos = data.qpos[0:3]
                phases_deg = np.degrees(osc.phases)
                walk_time = elapsed - walk_start_time
                print(f"  t={walk_time:.1f}s pos=({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f}) "
                      f"phases=[{phases_deg[0]:.0f}, {phases_deg[1]:.0f}, {phases_deg[2]:.0f}, {phases_deg[3]:.0f}]")

    print("\nDone.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
