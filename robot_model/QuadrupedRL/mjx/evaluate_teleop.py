#!/usr/bin/env python3
"""Evaluate a trained policy with PS5 DualSense controller input.

Controller mapping:
  Left stick Y  (axis 1)  -> Forward/back vx  [-0.3, 0.5] m/s
  Left stick X  (axis 0)  -> Lateral vy        [-0.2, 0.2] m/s
  Right stick X (axis 3)  -> Yaw rate          [-0.5, 0.5] rad/s
  Circle (button 1)       -> Reset episode
  Triangle (button 2)     -> Toggle pause

Requires: pip install pygame
"""
import argparse
import ctypes
import ctypes.util
import os
import platform
import shlex
import sys
import time

import jax
import jax.numpy as jnp
import numpy as np
from brax.io import model as brax_model

import mujoco
import mujoco.viewer

try:
    import pygame
except ImportError:
    raise SystemExit(
        "pygame is required for teleop evaluation.\n"
        "Install it with: pip install pygame"
    )

from mjx.policy_utils import make_policy
from mjx.verify_policy import RustPolicyClient, _default_rust_cmd

_sdl2 = None


def _find_sdl2():
    path = ctypes.util.find_library("SDL2")
    if path:
        return ctypes.CDLL(path)
    pygame_dir = os.path.dirname(pygame.__file__)
    for candidate in [
        os.path.join(pygame_dir, ".dylibs", "libSDL2-2.0.0.dylib"),
        os.path.join(pygame_dir, ".dylibs", "libSDL2.dylib"),
    ]:
        if os.path.isfile(candidate):
            return ctypes.CDLL(candidate)
    return None


def _init_gamepad():
    global _sdl2
    if platform.system() == "Darwin":
        pygame.joystick.init()
        _sdl2 = _find_sdl2()
        if _sdl2 is None:
            raise SystemExit(
                "Could not find SDL2 library for joystick input on macOS."
            )
    else:
        pygame.init()
        pygame.joystick.init()


def _pump_gamepad():
    if _sdl2 is not None:
        _sdl2.SDL_JoystickUpdate()
    else:
        pygame.event.pump()


def deadzone(value, threshold=0.08):
    if abs(value) < threshold:
        return 0.0
    return value


def scale_axis(value, out_min, out_max):
    """Scale a [-1, 1] axis value to [out_min, out_max], mapping 0 to 0."""
    if value >= 0:
        return value * out_max
    else:
        return -value * out_min


def run_teleop(args):
    from mjx.jaq_direct_env import JaqDirectEnv
    from mjx.jaq_env import JaqCPGEnv

    if args.env == "direct":
        env = JaqDirectEnv(
            terrain=args.terrain,
            terrain_scale=args.terrain_scale,
        )
    else:
        env = JaqCPGEnv()

    jit_reset = jax.jit(env.reset)
    jit_step = jax.jit(env.step)
    rust_policy = None

    if args.policy_source == "checkpoint":
        params = brax_model.load_params(args.checkpoint)
        inference_fn = make_policy(env, params, env_type=args.env)
        jit_inference = jax.jit(inference_fn)

        def policy_action(obs, act_rng, cmd_array, step_idx):
            del cmd_array, step_idx
            action, _ = jit_inference(obs, act_rng)
            return action
    else:
        cmd_tokens = (
            shlex.split(args.rust_cli_cmd)
            if args.rust_cli_cmd
            else _default_rust_cmd()
        )
        print(f"  Rust CLI: {' '.join(cmd_tokens)}")
        rust_policy = RustPolicyClient(cmd_tokens)

        def policy_action(obs, act_rng, cmd_array, step_idx):
            del act_rng
            action = rust_policy.act(obs["state"], cmd_array, step_idx)
            return jnp.array(action, dtype=jnp.float32)

    model_dir = os.path.join(os.path.dirname(__file__), '..', '..')
    if args.terrain == 'flat':
        vis_xml = os.path.join(model_dir, 'scene.xml')
    else:
        vis_xml = os.path.join(model_dir, 'scene_terrain.xml')
    mj_model_vis = mujoco.MjModel.from_xml_path(vis_xml)
    if args.terrain != 'flat':
        from mjx.terrain import (
            apply_terrain_to_model,
            generate_perlin_terrain,
            generate_wave_terrain,
        )
        nrow = mj_model_vis.hfield_nrow[0]
        ncol = mj_model_vis.hfield_ncol[0]
        mj_model_vis.hfield_size[0][2] = args.terrain_scale
        if args.terrain == 'wave':
            data = generate_wave_terrain(nrow, ncol)
        elif args.terrain == 'perlin':
            data = generate_perlin_terrain(nrow, ncol, seed=args.seed)
        else:
            raise ValueError(f"Unknown terrain type: {args.terrain}")
        apply_terrain_to_model(mj_model_vis, data)
    mj_data_vis = mujoco.MjData(mj_model_vis)

    gamepad_initialized = False
    try:
        _init_gamepad()
        gamepad_initialized = True

        if pygame.joystick.get_count() == 0:
            raise SystemExit(
                "No joystick/gamepad detected.\n"
                "Connect a PS5 DualSense controller and try again."
            )

        joystick = pygame.joystick.Joystick(0)
        joystick.init()
        print(f"  Controller: {joystick.get_name()}")
        print(f"  Axes: {joystick.get_numaxes()}, Buttons: {joystick.get_numbuttons()}")

        rng = jax.random.PRNGKey(args.seed)
        state = jit_reset(rng)

        # Set initial zero command
        cmd = jnp.array([0.0, 0.0, 0.0])
        state = state.replace(info={**state.info, 'cmd': cmd})
        if rust_policy is not None:
            rust_policy.reset(cmd)

        ep_return = 0.0
        step = 0
        paused = False

        print()
        print("Controls:")
        print("  Left stick  -> Move (Y=forward/back, X=lateral)")
        print("  Right stick -> Turn (X=yaw)")
        print("  Circle      -> Reset episode")
        print("  Triangle    -> Toggle pause")
        print()
        print("Launching MuJoCo viewer...")

        with mujoco.viewer.launch_passive(mj_model_vis, mj_data_vis) as viewer:
            viewer.cam.azimuth = 90
            viewer.cam.elevation = -20
            viewer.cam.distance = 0.8

            while viewer.is_running():
                step_start = time.time()

                _pump_gamepad()

                # Read gamepad axes
                # PS5 DualSense on Linux/SDL2: axes 0,1=left stick, 2=L2, 3,4=right stick, 5=R2
                raw_vx = -deadzone(joystick.get_axis(1))  # Left stick Y (inverted)
                raw_vy = -deadzone(joystick.get_axis(0))   # Left stick X (inverted for robot frame)
                raw_yaw = -deadzone(joystick.get_axis(3))  # Right stick X

                # Scale to command ranges
                vx = scale_axis(raw_vx, -0.3, 0.5)
                vy = scale_axis(raw_vy, -0.2, 0.2)
                yaw = scale_axis(raw_yaw, -0.5, 0.5)

                cmd = jnp.array([vx, vy, yaw])

                # Check buttons
                # PS5 DualSense button mapping may vary by OS/driver:
                #   Button 1 = Circle, Button 2 = Triangle (common SDL mapping)
                #   Some systems: Button 2 = Circle, Button 3 = Triangle
                num_buttons = joystick.get_numbuttons()
                circle_pressed = joystick.get_button(1) if num_buttons > 1 else False
                triangle_pressed = joystick.get_button(2) if num_buttons > 2 else False

                if circle_pressed:
                    rng, reset_rng = jax.random.split(rng)
                    state = jit_reset(reset_rng)
                    state = state.replace(info={**state.info, 'cmd': cmd})
                    if rust_policy is not None:
                        rust_policy.reset(cmd)
                    ep_return = 0.0
                    step = 0
                    print("  [Reset]")
                    time.sleep(0.2)  # debounce

                if triangle_pressed:
                    paused = not paused
                    print(f"  [{'Paused' if paused else 'Resumed'}]")
                    time.sleep(0.2)  # debounce

                if not paused:
                    # Update command in state
                    state = state.replace(info={**state.info, 'cmd': cmd})

                    # Policy inference + env step
                    rng, act_rng = jax.random.split(rng)
                    action = policy_action(state.obs, act_rng, cmd, step)
                    state = jit_step(state, action)

                    ep_return += float(state.reward)
                    step += 1

                    # Sync visualization
                    q = np.array(state.pipeline_state.q)
                    qd = np.array(state.pipeline_state.qd)
                    mj_data_vis.qpos[:] = q
                    mj_data_vis.qvel[:] = qd
                    mujoco.mj_forward(mj_model_vis, mj_data_vis)

                    # Auto-reset on termination
                    if float(state.done) > 0.5:
                        pos = state.pipeline_state.q[:3]
                        print(f"  Episode ended: return={ep_return:.4f}, steps={step}, "
                              f"pos=({float(pos[0]):.3f}, {float(pos[1]):.3f}, {float(pos[2]):.3f})")
                        rng, reset_rng = jax.random.split(rng)
                        state = jit_reset(reset_rng)
                        state = state.replace(info={**state.info, 'cmd': cmd})
                        if rust_policy is not None:
                            rust_policy.reset(cmd)
                        ep_return = 0.0
                        step = 0

                    # HUD output every 50 steps
                    if step % 50 == 0 and step > 0:
                        pos = state.pipeline_state.q[:3]
                        print(f"  t={step*0.02:.1f}s r={ep_return:.4f} "
                              f"cmd=({float(cmd[0]):.2f}, {float(cmd[1]):.2f}, {float(cmd[2]):.2f}) "
                              f"pos=({float(pos[0]):.3f}, {float(pos[1]):.3f}, {float(pos[2]):.3f})")

                viewer.sync()

                elapsed = time.time() - step_start
                sleep_time = 0.02 - elapsed
                if sleep_time > 0:
                    time.sleep(sleep_time)
    finally:
        if rust_policy is not None:
            rust_policy.close()
        if gamepad_initialized:
            pygame.quit()


def parse_args():
    parser = argparse.ArgumentParser(description="Teleop evaluation with PS5 controller")
    parser.add_argument(
        "--policy-source",
        type=str,
        default="checkpoint",
        choices=["checkpoint", "rust-cli"],
        help="Policy backend: trained checkpoint or analytic Rust CLI controller",
    )
    parser.add_argument("--checkpoint", type=str, default=None,
                        help="Path to checkpoint when --policy-source=checkpoint")
    parser.add_argument(
        "--rust-cli-cmd",
        type=str,
        default=None,
        help=(
            "Command to launch Rust policy server. Default: "
            "cargo run --release for rust_analytic_policy crate"
        ),
    )
    parser.add_argument("--env", type=str, default="direct", choices=["cpg", "direct"],
                        help="Environment type (default: direct)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--terrain", type=str, default="flat",
                        choices=["flat", "wave", "perlin"],
                        help="Terrain type (default: flat)")
    parser.add_argument("--terrain-scale", type=float, default=0.03,
                        help="Max terrain height in meters (default: 0.03)")
    return parser.parse_args()


def ensure_mjpython():
    if platform.system() != "Darwin":
        return
    if os.environ.get("_MJPYTHON"):
        return
    mjpython = os.path.join(os.path.dirname(sys.executable), "mjpython")
    if not os.path.isfile(mjpython):
        raise SystemExit(
            "MuJoCo viewer on macOS requires mjpython but it was not found.\n"
            "Ensure mujoco is installed: uv pip install mujoco"
        )
    os.environ["_MJPYTHON"] = "1"
    os.execv(mjpython, [mjpython] + sys.argv)


def main():
    ensure_mjpython()
    args = parse_args()
    if args.policy_source == "checkpoint" and not args.checkpoint:
        raise SystemExit("--checkpoint is required when --policy-source=checkpoint")
    if args.policy_source == "rust-cli" and args.env != "direct":
        raise SystemExit("--policy-source=rust-cli currently supports only --env direct")

    env_label = "Direct Joint Control" if args.env == "direct" else "CPG Locomotion"
    print(f"JaQ MJX Teleop Evaluation — {env_label}")
    print(f"=" * 50)
    print(f"  Policy source: {args.policy_source}")
    print(f"  Environment: {args.env}")
    if args.policy_source == "checkpoint":
        print(f"  Checkpoint:  {args.checkpoint}")

    run_teleop(args)


if __name__ == "__main__":
    main()
