#!/usr/bin/env python3
"""
Headless verification of yaw PID heading controller for JaQ robot.

Compares three scenarios over 60s simulations:
  1. No correction (baseline) — pure IK gait, no hip bias
  2. Static hip bias (old approach) — HIP_BIAS = [0, 0, 0.08, -0.08]
  3. Yaw PID controller (new approach) — dynamic correction from IMU
  4. Yaw PID with disturbance — lateral force at t=30s

Usage:
    cd robot_model
    python test_yaw_pid.py
"""

import mujoco
import numpy as np
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from trot_gait_demo import (
    precompute_ik_tables, IKTrotGaitController, YawPIDController,
    LEG_NAMES, N_SAMPLES
)

SIM_DURATION = 60.0
STAND_DURATION = 2.0
STATIC_HIP_BIAS = np.array([0.0, 0.0, 0.08, -0.08])
DISTURBANCE_TIME = 30.0
DISTURBANCE_FORCE_LIGHT = np.array([0.0, 0.5, 0.0, 0.0, 0.0, 0.0])
DISTURBANCE_FORCE_HEAVY = np.array([0.0, 2.0, 0.0, 0.0, 0.0, 0.0])
DISTURBANCE_DURATION = 0.5


def run_scenario(name, model, ik_tables, use_pid=False, use_static_bias=False,
                 disturbance_force=None, lateral_correction=False):
    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    gait = IKTrotGaitController(ik_tables)
    yaw_pid = YawPIDController(model, lateral_correction=lateral_correction) if use_pid else None

    initial_pos = None
    dt = model.opt.timestep
    t = 0.0
    walk_start = None
    samples = []

    while t < SIM_DURATION:
        if t < STAND_DURATION:
            data.ctrl[:] = 0
        else:
            if walk_start is None:
                walk_start = t
                initial_pos = data.qpos[0:3].copy()
                if yaw_pid:
                    yaw_pid.target_yaw = None

            walk_time = t - walk_start

            if use_pid:
                hip_corr = yaw_pid.update(data, dt)
                data.ctrl[:] = gait.get_walking_ctrl(walk_time, hip_corrections=hip_corr)
            elif use_static_bias:
                ctrl = gait.get_walking_ctrl(walk_time)
                for leg in range(4):
                    ctrl[leg * 3] += STATIC_HIP_BIAS[leg]
                data.ctrl[:] = ctrl
            else:
                data.ctrl[:] = gait.get_walking_ctrl(walk_time)

            if disturbance_force is not None and walk_start:
                walk_elapsed = t - walk_start
                if DISTURBANCE_TIME <= walk_elapsed < DISTURBANCE_TIME + DISTURBANCE_DURATION:
                    data.xfrc_applied[1] = disturbance_force

        mujoco.mj_step(model, data)
        t += dt

        if walk_start and int(t / dt) % 500 == 0:
            pos = data.qpos[0:3].copy()
            yaw = 0.0
            yaw_err = 0.0
            if yaw_pid:
                yaw = yaw_pid.get_yaw(data, dt)
                if yaw_pid.target_yaw is not None:
                    yaw_err = yaw_pid.target_yaw - yaw
                    yaw_err = (yaw_err + np.pi) % (2 * np.pi) - np.pi
            samples.append({
                'time': t - walk_start,
                'x': pos[0], 'y': pos[1], 'z': pos[2],
                'yaw': yaw, 'yaw_err': yaw_err
            })

    final_pos = data.qpos[0:3].copy()
    if initial_pos is None:
        initial_pos = np.zeros(3)

    dx = final_pos[0] - initial_pos[0]
    dy = final_pos[1] - initial_pos[1]
    forward_dist = abs(dx)
    lateral_dist = abs(dy)
    drift_ratio = lateral_dist / forward_dist if forward_dist > 0.01 else float('inf')

    print(f"\n{'='*60}")
    print(f"  {name}")
    print(f"{'='*60}")
    print(f"  Forward distance:  {dx:.3f} m ({dx/SIM_DURATION:.4f} m/s)")
    print(f"  Lateral distance:  {dy:.3f} m")
    print(f"  Drift ratio:       {drift_ratio:.1%}")
    print(f"  Final position:    [{final_pos[0]:.3f}, {final_pos[1]:.3f}, {final_pos[2]:.3f}]")

    if yaw_pid and samples:
        yaw_errors = [abs(s['yaw_err']) for s in samples if s['time'] > 5.0]
        if yaw_errors:
            print(f"  Mean |yaw error|:  {np.degrees(np.mean(yaw_errors)):.2f} deg")
            print(f"  Max |yaw error|:   {np.degrees(np.max(yaw_errors)):.2f} deg")

    return {
        'dx': dx, 'dy': dy, 'drift_ratio': drift_ratio,
        'forward_dist': forward_dist, 'samples': samples
    }


def main():
    scene_path = Path(__file__).parent / "scene.xml"
    if not scene_path.exists():
        print(f"Error: {scene_path} not found!")
        return 1

    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)

    print("JaQ Robot Yaw PID Verification")
    print("=" * 60)
    print(f"Simulation duration: {SIM_DURATION}s")
    print(f"Timestep: {model.opt.timestep}s")

    print("\nPre-computing IK lookup tables (no hip bias)...")
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)
    ik_tables = precompute_ik_tables(model, data)

    for leg in range(4):
        thigh_range = ik_tables[leg, :, 1].max() - ik_tables[leg, :, 1].min()
        calf_range = ik_tables[leg, :, 2].max() - ik_tables[leg, :, 2].min()
        print(f"  {LEG_NAMES[leg]}: thigh={np.degrees(thigh_range):.1f}deg, "
              f"calf={np.degrees(calf_range):.1f}deg")

    print("\nRunning scenarios...")

    results = {}
    results['none'] = run_scenario(
        "1. No correction (baseline)",
        model, ik_tables)

    results['static'] = run_scenario(
        "2. Static HIP_BIAS [0, 0, 0.08, -0.08]",
        model, ik_tables, use_static_bias=True)

    results['pid'] = run_scenario(
        "3. Yaw PID controller",
        model, ik_tables, use_pid=True)

    results['pid_light'] = run_scenario(
        "4. Yaw PID + 0.5N lateral push at t=30s",
        model, ik_tables, use_pid=True, disturbance_force=DISTURBANCE_FORCE_LIGHT)

    results['pid_heavy'] = run_scenario(
        "5. Yaw PID + 2.0N lateral push at t=30s",
        model, ik_tables, use_pid=True, disturbance_force=DISTURBANCE_FORCE_HEAVY)

    results['pid_lat'] = run_scenario(
        "6. Yaw+Lateral PID",
        model, ik_tables, use_pid=True, lateral_correction=True)

    results['pid_lat_light'] = run_scenario(
        "7. Yaw+Lateral PID + 0.5N push",
        model, ik_tables, use_pid=True, lateral_correction=True,
        disturbance_force=DISTURBANCE_FORCE_LIGHT)

    results['pid_lat_heavy'] = run_scenario(
        "8. Yaw+Lateral PID + 2.0N push",
        model, ik_tables, use_pid=True, lateral_correction=True,
        disturbance_force=DISTURBANCE_FORCE_HEAVY)

    print(f"\n{'='*60}")
    print("  SUMMARY")
    print(f"{'='*60}")
    print(f"  {'Scenario':<35} {'Drift Ratio':>12} {'Forward':>10}")
    print(f"  {'-'*35} {'-'*12} {'-'*10}")
    for key, label in [('none', 'No correction'),
                       ('static', 'Static HIP_BIAS'),
                       ('pid', 'Yaw PID'),
                       ('pid_light', 'Yaw PID + 0.5N'),
                       ('pid_heavy', 'Yaw PID + 2.0N'),
                       ('pid_lat', 'Yaw+Lateral PID'),
                       ('pid_lat_light', 'Yaw+Lat PID + 0.5N'),
                       ('pid_lat_heavy', 'Yaw+Lat PID + 2.0N')]:
        r = results[key]
        print(f"  {label:<35} {r['drift_ratio']:>11.1%} {r['dx']:>9.3f}m")

    pid_drift = results['pid']['drift_ratio']
    static_drift = results['static']['drift_ratio']
    if pid_drift < static_drift:
        improvement = (1 - pid_drift / static_drift) * 100
        print(f"\n  PID improves drift by {improvement:.0f}% vs static bias")
    else:
        print(f"\n  WARNING: PID drift ({pid_drift:.1%}) worse than static ({static_drift:.1%})")
        print("  Consider tuning PID gains (Kp, Kd, Ki)")

    return 0


if __name__ == "__main__":
    sys.exit(main())
