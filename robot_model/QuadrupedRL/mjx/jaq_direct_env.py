import os
from typing import Dict, Tuple

import jax
import jax.numpy as jnp
from brax.envs.base import PipelineEnv, State
from brax.io import mjcf
import mujoco


ACTOR_OBS_DIM = 48
CRITIC_OBS_DIM = 95

REWARD_WEIGHTS = {
    # --- Positive terms (NO dt multiplication, per Rudin et al.) ---
    'tracking_lin_vel': 1.0,
    'tracking_ang_vel': 0.5,
    'cmd_vel_bonus': 0.5,
    'stand_still': 0.2,
    'foot_contact_pattern': 0.3,
    'foot_air_time': 1.0,
    'foot_clearance': 0.3,
    # --- Penalty terms (WITH dt multiplication) ---
    'cross_track_vel': -1.0,
    'orientation': -5.0,       # penalty-only (Rudin convention)
    'base_height': -2.0,
    'feet_stuck_penalty': -2.0,
    'foot_slip': -0.3,
    'lin_vel_z': -2.0,
    'action_rate': -0.01,
    'torque': -0.0001,
    'joint_vel': -0.01,
    'similar_to_default': -0.05,
}

STANCE_CONFIG = jnp.array([
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
])

ACTION_SCALE = 0.25

# Observation scaling
ANG_VEL_SCALE = 0.25
ACCEL_SCALE = 0.1  # BNO055 accelerometer: ~10 m/s² at rest (gravity), normalize to ~1.0
CMD_LIN_VEL_SCALE = 2.0
CMD_ANG_VEL_SCALE = 1.0
JOINT_POS_SCALE = 1.0
JOINT_VEL_SCALE = 0.05


class JaqDirectEnv(PipelineEnv):
    ACTOR_OBS_DIM = ACTOR_OBS_DIM
    CRITIC_OBS_DIM = CRITIC_OBS_DIM

    def __init__(
        self,
        cmd_vx_range: Tuple[float, float] = (-0.3, 0.5),
        cmd_vy_range: Tuple[float, float] = (-0.2, 0.2),
        cmd_yaw_range: Tuple[float, float] = (-0.5, 0.5),
        stop_probability: float = 0.05,
        cmd_resample_time: float = 4.0,
        max_roll: float = 0.5236,   # 30 degrees
        max_pitch: float = 0.5236,  # 30 degrees
        torso_contact_grace_steps: int = 3,
        curriculum_steps: int = 0,
        cmd_curriculum_min_scale: float = 0.35,
        perturb_curriculum_min_scale: float = 0.2,
        max_action_delay: int = 2,
        perturb_max_force: float = 3.0,
        terrain: str = 'flat',
        terrain_scale: float = 0.03,
        terrain_seed: int = 0,
        **kwargs,
    ):
        xml_dir = os.path.join(os.path.dirname(__file__), 'xmls')
        if terrain == 'flat':
            xml_path = os.path.join(xml_dir, 'scene_mjx.xml')
        else:
            xml_path = os.path.join(xml_dir, 'scene_mjx_terrain.xml')
        mj_model = mujoco.MjModel.from_xml_path(xml_path)

        if terrain != 'flat':
            from mjx.terrain import (
                apply_terrain_to_model,
                generate_perlin_terrain,
                generate_wave_terrain,
            )
            nrow = mj_model.hfield_nrow[0]
            ncol = mj_model.hfield_ncol[0]
            # Set terrain height scale
            mj_model.hfield_size[0][2] = terrain_scale
            if terrain == 'wave':
                data = generate_wave_terrain(nrow, ncol)
            elif terrain == 'perlin':
                data = generate_perlin_terrain(nrow, ncol, seed=terrain_seed)
            else:
                raise ValueError(f"Unknown terrain type: {terrain}")
            apply_terrain_to_model(mj_model, data)
        sys = mjcf.load_model(mj_model)

        physics_steps_per_control = 10
        kwargs['n_frames'] = kwargs.get('n_frames', physics_steps_per_control)
        kwargs['backend'] = 'mjx'

        super().__init__(sys=sys, **kwargs)

        self._cmd_vx_range = cmd_vx_range
        self._cmd_vy_range = cmd_vy_range
        self._cmd_yaw_range = cmd_yaw_range
        self._stop_probability = stop_probability
        self._cmd_resample_time = cmd_resample_time
        self._max_roll = max_roll
        self._max_pitch = max_pitch
        self._torso_contact_grace_steps = max(0, int(torso_contact_grace_steps))
        self._curriculum_steps = max(0, int(curriculum_steps))
        self._cmd_curriculum_min_scale = float(
            min(1.0, max(0.0, cmd_curriculum_min_scale))
        )
        self._perturb_curriculum_min_scale = float(
            min(1.0, max(0.0, perturb_curriculum_min_scale))
        )
        self._max_action_delay = max(0, min(int(max_action_delay), 2))
        self._perturb_max_force = float(max(0.0, perturb_max_force))

        self._floor_geom_id = mujoco.mj_name2id(
            mj_model, mujoco.mjtObj.mjOBJ_GEOM, 'floor'
        )
        self._torso_geom_id = mujoco.mj_name2id(
            mj_model, mujoco.mjtObj.mjOBJ_GEOM, 'torso_collision'
        )

        foot_geom_names = ['rb_foot', 'lb_foot', 'rf_foot', 'fl_foot']
        self._foot_geom_ids = jnp.array([
            mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, name)
            for name in foot_geom_names
        ])

        self._sensor_gyro_idx = _sensor_range(mj_model, 'imu_gyro')
        self._sensor_veloc_idx = _sensor_range(mj_model, 'imu_velocimeter')
        self._sensor_accel_idx = _sensor_range(mj_model, 'imu_accel')
        self._sensor_foot_pos_indices = [
            _sensor_range(mj_model, f'{name}_pos')
            for name in ['rb_foot', 'lb_foot', 'rf_foot', 'fl_foot']
        ]
        self._sensor_foot_vel_indices = [
            _sensor_range(mj_model, f'{name}_vel')
            for name in ['rb_foot', 'lb_foot', 'rf_foot', 'fl_foot']
        ]

        self._init_q = jnp.array(mj_model.keyframe('home').qpos)
        self._default_joint_angles = STANCE_CONFIG
        self._target_height = float(self._init_q[2])

    def reset(self, rng: jax.Array) -> State:
        rng, rng_cmd, rng_q, rng_qd, rng_obs = jax.random.split(rng, 5)

        # Initial state randomization: add noise to joint positions and velocities
        q = self._init_q.at[7:].add(
            jax.random.uniform(rng_q, (12,), minval=-0.05, maxval=0.05)
        )
        qd = jnp.zeros(self.sys.qd_size()).at[6:].set(
            jax.random.uniform(rng_qd, (12,), minval=-0.1, maxval=0.1)
        )
        pipeline_state = self.pipeline_init(q, qd)

        cmd = self._sample_command(
            rng_cmd, difficulty=self._curriculum_progress(jnp.array(0))
        )

        action_history = jnp.zeros((3, 12))  # ring buffer of size 3

        info = {
            'last_action': jnp.zeros(12),
            'cmd': cmd,
            'cmd_time': jnp.array(0.0),
            'step_count': jnp.array(0),
            'foot_air_time': jnp.zeros(4),
            'foot_ground_time': jnp.zeros(4),
            'foot_contacts': jnp.zeros(4),
            'action_history': action_history,
            'action_delay': jnp.array(0, dtype=jnp.int32),
            'torso_contact_steps': jnp.array(0, dtype=jnp.int32),
            'perturbation_start': jnp.array(0),  # step when current perturbation started
            'perturbation_force': jnp.zeros(3),     # current perturbation force (xyz)
            'perturbation_duration': jnp.array(0),   # how many steps this perturbation lasts
            'perturbation_interval': jnp.array(100), # steps between perturbations (randomized)
            'rng': rng,
            'rng_obs': rng_obs,
        }

        obs = self._get_obs(pipeline_state, info)
        reward, done = jnp.zeros(2)

        metrics = {k: jnp.array(0.0) for k in REWARD_WEIGHTS}
        metrics['total_reward'] = jnp.array(0.0)

        return State(pipeline_state, obs, reward, done, metrics, info)

    def step(self, state: State, action: jax.Array) -> State:
        action = jnp.clip(action, -1.0, 1.0)
        info = state.info
        step_count = info['step_count'] + 1
        difficulty = self._curriculum_progress(step_count)

        rng, rng_cmd, rng_delay, rng_perturb_start, rng_perturb_force, rng_perturb_dur, rng_perturb_int, rng_obs = (
            jax.random.split(info['rng'], 8)
        )

        # --- Action delay ---
        # Shift history buffer: [0] is oldest, [2] is newest
        action_history = info['action_history']
        action_history = jnp.roll(action_history, -1, axis=0)
        action_history = action_history.at[2].set(action)
        dynamic_max_delay = jnp.floor(difficulty * self._max_action_delay).astype(jnp.int32)
        delay_steps = jax.random.randint(rng_delay, (), 0, dynamic_max_delay + 1)
        # delay=0 -> index 2 (current), delay=1 -> index 1, delay=2 -> index 0
        delayed_action = action_history[2 - delay_steps]

        joint_targets = delayed_action * ACTION_SCALE + self._default_joint_angles

        # --- External force perturbation ---
        # Check if we should start a new perturbation (jittered interval ~80-120 steps)
        steps_since_perturb = step_count - info['perturbation_start']
        should_start_perturb = steps_since_perturb > info['perturbation_interval']
        perturb_angle = jax.random.uniform(rng_perturb_force, (), minval=0.0, maxval=2.0 * jnp.pi)
        perturb_scale = (
            self._perturb_curriculum_min_scale
            + (1.0 - self._perturb_curriculum_min_scale) * difficulty
        )
        perturb_mag_max = self._perturb_max_force * perturb_scale
        perturb_mag = jax.random.uniform(rng_perturb_start, (), minval=0.0, maxval=perturb_mag_max)
        new_force = perturb_mag * jnp.array([jnp.cos(perturb_angle), jnp.sin(perturb_angle), 0.0])
        new_duration = jax.random.randint(rng_perturb_dur, (), 5, 16)  # 5-15 steps
        new_interval = jax.random.randint(rng_perturb_int, (), 80, 121)  # 80-120 steps

        perturbation_force = jnp.where(should_start_perturb, new_force, info['perturbation_force'])
        perturbation_start = jnp.where(should_start_perturb, step_count, info['perturbation_start'])
        perturbation_duration = jnp.where(should_start_perturb, new_duration, info['perturbation_duration'])
        perturbation_interval = jnp.where(should_start_perturb, new_interval, info['perturbation_interval'])

        # Apply force if within perturbation window
        is_perturbing = (step_count - perturbation_start) < perturbation_duration
        applied_force = jnp.where(is_perturbing, perturbation_force, jnp.zeros(3))

        # Apply external force to torso (body index 0 of the robot = index 1 in worldbody)
        xfrc = jnp.zeros_like(state.pipeline_state.qfrc_applied)
        # qfrc_applied is in generalized force space: first 3 DOFs are translation
        xfrc = xfrc.at[:3].set(applied_force)

        pipeline_state_with_force = state.pipeline_state.replace(
            qfrc_applied=xfrc,
        )
        pipeline_state = self.pipeline_step(pipeline_state_with_force, joint_targets)

        foot_contacts = self._get_foot_contacts(pipeline_state)
        foot_air_time = jnp.where(
            foot_contacts > 0.5, 0.0, info['foot_air_time'] + self.dt
        )
        foot_ground_time = jnp.where(
            foot_contacts < 0.5, 0.0, info['foot_ground_time'] + self.dt
        )
        torso_contact = self._get_torso_contact(pipeline_state) > 0.5
        torso_contact_steps = jnp.where(
            torso_contact, info['torso_contact_steps'] + 1, 0
        ).astype(jnp.int32)

        sim_time = step_count * self.dt

        new_cmd = self._sample_command(rng_cmd, difficulty=difficulty)
        should_resample = sim_time >= info['cmd_time'] + self._cmd_resample_time
        cmd = jnp.where(should_resample, new_cmd, info['cmd'])
        cmd_time = jnp.where(should_resample, sim_time, info['cmd_time'])

        info = dict(state.info)
        info.update(
            last_action=action,
            cmd=cmd,
            cmd_time=cmd_time,
            step_count=step_count,
            foot_air_time=foot_air_time,
            foot_ground_time=foot_ground_time,
            foot_contacts=foot_contacts,
            action_history=action_history,
            action_delay=delay_steps,
            torso_contact_steps=torso_contact_steps,
            perturbation_start=perturbation_start,
            perturbation_force=perturbation_force,
            perturbation_duration=perturbation_duration,
            perturbation_interval=perturbation_interval,
            rng=rng,
            rng_obs=rng_obs,
        )

        obs = self._get_obs(pipeline_state, info)
        reward, reward_details = self._compute_reward(
            pipeline_state, state.pipeline_state, info, state.info
        )
        done = self._compute_done(pipeline_state, torso_contact_steps)

        state.metrics.update(**reward_details, total_reward=reward)

        return state.replace(
            pipeline_state=pipeline_state,
            obs=obs,
            reward=reward,
            done=done,
            info=info,
        )

    def _get_obs(self, pipeline_state, info) -> Dict[str, jax.Array]:
        sensordata = pipeline_state.sensordata

        # Split dedicated obs rng for observation noise (avoids correlation with step rng)
        rng_obs = info.get('rng_obs', info['rng'])
        rng_gyro, rng_accel, rng_jpos, rng_jvel = jax.random.split(rng_obs, 4)

        gyro = sensordata[self._sensor_gyro_idx]
        gyro = gyro + jax.random.normal(rng_gyro, (3,)) * 0.05

        accel = sensordata[self._sensor_accel_idx]
        accel = accel + jax.random.normal(rng_accel, (3,)) * 0.2  # BNO055 accel noise ~0.2 m/s²

        velocimeter = sensordata[self._sensor_veloc_idx]
        quat = pipeline_state.q[3:7]

        rot = _quat_to_rot(quat)
        projected_gravity = rot.T @ jnp.array([0.0, 0.0, -1.0])

        joint_pos = pipeline_state.q[7:]
        joint_pos_noisy = joint_pos + jax.random.normal(rng_jpos, (12,)) * 0.01
        joint_vel = pipeline_state.qd[6:]
        joint_vel_noisy = joint_vel + jax.random.normal(rng_jvel, (12,)) * 0.1

        cmd = info['cmd']
        cmd_scaled = jnp.array([
            cmd[0] * CMD_LIN_VEL_SCALE,
            cmd[1] * CMD_LIN_VEL_SCALE,
            cmd[2] * CMD_ANG_VEL_SCALE,
        ])

        # Actor obs: 48 dims (BNO055 IMU + joint encoders, sim-to-real compatible)
        # NOTE: Using accelerometer (not velocimeter) for sim-to-real compatibility.
        # Real robot BNO055 IMU provides: gyro, accel, orientation — NOT linear velocity.
        # Velocimeter remains available for reward computation and critic (privileged).
        actor_obs = jnp.concatenate([
            gyro * ANG_VEL_SCALE,                                    # 3
            projected_gravity,                                        # 3
            cmd_scaled,                                               # 3
            accel * ACCEL_SCALE,                                      # 3  (BNO055 accelerometer)
            (joint_pos_noisy - self._default_joint_angles) * JOINT_POS_SCALE,  # 12
            joint_vel_noisy * JOINT_VEL_SCALE,                        # 12
            info['last_action'],                                      # 12
        ])  # Total: 48

        # Privileged critic obs: actor_obs + privileged info = 95 dims
        foot_contacts = self._get_foot_contacts(pipeline_state)
        foot_forces = self._get_foot_forces(pipeline_state)
        height = pipeline_state.q[2]
        foot_positions = jnp.concatenate([
            sensordata[idx] for idx in self._sensor_foot_pos_indices
        ])
        base_linvel = pipeline_state.qd[:3]
        rpy = _quat_to_rpy(quat)
        torso_contact = self._get_torso_contact(pipeline_state)
        torques = pipeline_state.qfrc_actuator[6:]

        critic_obs = jnp.concatenate([
            actor_obs,                                                # 48
            foot_contacts,                                            # 4
            foot_forces,                                              # 12
            jnp.array([height]),                                      # 1
            foot_positions,                                           # 12
            base_linvel,                                              # 3
            rpy[:2],                                                  # 2
            jnp.array([torso_contact]),                               # 1
            torques,                                                  # 12
        ])  # Total: 95

        return {
            'state': actor_obs,
            'privileged_state': critic_obs,
        }

    def _compute_reward(self, pipeline_state, pipeline_state_prev, info, info_prev):
        details = {}
        dt = self.dt

        cmd = info['cmd']
        cmd_magnitude = jnp.sqrt(cmd[0] ** 2 + cmd[1] ** 2 + cmd[2] ** 2)
        is_zero_cmd = cmd_magnitude < 0.05

        velocimeter = pipeline_state.sensordata[self._sensor_veloc_idx]
        gyro = pipeline_state.sensordata[self._sensor_gyro_idx]
        joint_pos = pipeline_state.q[7:]
        foot_contacts = info['foot_contacts']

        # ====== POSITIVE REWARDS (NO dt multiplication, per Rudin et al.) ======

        # --- Velocity tracking (tighter sigma for JaQ's velocity range) ---
        lin_vel_xy = velocimeter[:2]
        cmd_xy = cmd[:2]
        lin_vel_error = jnp.sum((lin_vel_xy - cmd_xy) ** 2)
        details['tracking_lin_vel'] = jnp.exp(-lin_vel_error / 0.25)

        yaw_rate = gyro[2]
        ang_vel_error = (yaw_rate - cmd[2]) ** 2
        details['tracking_ang_vel'] = jnp.exp(-ang_vel_error / 0.10)

        # --- Velocity-matching bonus (linear term, gradient at large errors) ---
        cmd_speed = jnp.linalg.norm(cmd_xy)
        cmd_dir = cmd_xy / jnp.maximum(cmd_speed, 1e-6)
        vel_along_cmd = jnp.dot(lin_vel_xy, cmd_dir)
        vel_match = jnp.clip(vel_along_cmd / jnp.maximum(cmd_speed, 1e-6), -0.5, 1.0)
        details['cmd_vel_bonus'] = jnp.where(is_zero_cmd, 0.0, vel_match)

        # --- Cross-track velocity penalty (reduces drift perpendicular to command) ---
        cross_dir = jnp.array([-cmd_dir[1], cmd_dir[0]])
        vel_cross = jnp.dot(lin_vel_xy, cross_dir)
        details['cross_track_vel'] = jnp.where(is_zero_cmd, 0.0, vel_cross ** 2) * dt

        # --- Standing still (only active when cmd ≈ 0) ---
        body_velocity = jnp.sqrt(jnp.sum(velocimeter[:2] ** 2) + gyro[2] ** 2)
        joint_pose_error = jnp.sum((joint_pos - self._default_joint_angles) ** 2)
        stand_reward = jnp.exp(-body_velocity / 0.1) * jnp.exp(-joint_pose_error / 0.5)
        details['stand_still'] = jnp.where(is_zero_cmd, stand_reward, 0.0)

        # --- Foot contact pattern ---
        n_contacts = jnp.sum(foot_contacts)
        stand_contact = jnp.exp(-((n_contacts - 4.0) ** 2) / 0.5)
        move_contact = jnp.exp(-((n_contacts - 2.5) ** 2) / 1.0)
        diag_bonus = jnp.maximum(
            foot_contacts[0] * foot_contacts[3],  # RB * FL
            foot_contacts[1] * foot_contacts[2],  # LB * RF
        ) * 0.3
        contact_reward = jnp.where(is_zero_cmd, stand_contact, move_contact + diag_bonus)
        details['foot_contact_pattern'] = contact_reward

        # --- Foot air time (continuous swing bonus + landing reward) ---
        air_time = info['foot_air_time']
        swing_mask = (1.0 - foot_contacts)
        continuous_swing = jnp.sum(jnp.minimum(air_time, 0.3) * swing_mask) / 4.0
        just_landed = foot_contacts * (info_prev['foot_air_time'] > 0.04).astype(jnp.float32)
        landing_bonus = jnp.sum(just_landed) / 4.0
        air_time_reward = 0.5 * continuous_swing + 0.5 * landing_bonus
        details['foot_air_time'] = jnp.where(is_zero_cmd, 0.0, air_time_reward)

        # --- Foot clearance (reward swing feet above target height) ---
        foot_positions = jnp.stack([
            pipeline_state.sensordata[idx]
            for idx in self._sensor_foot_pos_indices
        ])
        foot_z = foot_positions[:, 2]
        swing_mask_z = (1.0 - foot_contacts)
        clearance = jnp.sum(jnp.maximum(foot_z - 0.02, 0.0) * swing_mask_z)
        details['foot_clearance'] = clearance

        # ====== PENALTY TERMS (WITH dt multiplication) ======

        # --- Orientation (penalty-only, Rudin convention: gravity projection) ---
        quat = pipeline_state.q[3:7]
        rot = _quat_to_rot(quat)
        projected_gravity = rot.T @ jnp.array([0.0, 0.0, -1.0])
        # Penalize deviation from upright: sum of squared xy gravity components
        details['orientation'] = (projected_gravity[0] ** 2 + projected_gravity[1] ** 2) * dt

        # --- Base height ---
        height = pipeline_state.q[2]
        details['base_height'] = (height - self._target_height) ** 2 * dt

        # --- Feet stuck penalty (forces stepping when cmd != 0) ---
        max_stance = 0.25
        overstay = jnp.maximum(info['foot_ground_time'] - max_stance, 0.0)
        stuck_penalty = jnp.sum(overstay) / 4.0
        details['feet_stuck_penalty'] = jnp.where(is_zero_cmd, 0.0, stuck_penalty) * dt

        # --- Foot slip ---
        foot_vels = jnp.stack([
            pipeline_state.sensordata[idx]
            for idx in self._sensor_foot_vel_indices
        ])
        slip_speed = jnp.linalg.norm(foot_vels[:, :2], axis=1)
        slip_penalty = foot_contacts * jnp.minimum(slip_speed / 0.3, 1.0)
        details['foot_slip'] = jnp.sum(slip_penalty) / 4.0 * dt

        # --- Regularization (all × dt) ---
        z_vel = pipeline_state.qd[2]
        details['lin_vel_z'] = z_vel ** 2 * dt

        action_diff = info['last_action'] - info_prev['last_action']
        details['action_rate'] = jnp.sum(action_diff ** 2) * dt

        torques = pipeline_state.qfrc_actuator[6:]
        details['torque'] = jnp.sum(torques ** 2) * dt

        joint_vel = pipeline_state.qd[6:]
        details['joint_vel'] = jnp.sum(joint_vel ** 2) * dt

        details['similar_to_default'] = jnp.sum(
            jnp.abs(joint_pos - self._default_joint_angles)
        ) * dt

        total = sum(
            details[k] * REWARD_WEIGHTS[k] for k in REWARD_WEIGHTS
        )
        return total, details

    def _compute_done(self, pipeline_state, torso_contact_steps):
        rpy = _quat_to_rpy(pipeline_state.q[3:7])

        too_tilted_roll = jnp.abs(rpy[0]) > self._max_roll
        too_tilted_pitch = jnp.abs(rpy[1]) > self._max_pitch
        torso_touch_persistent = torso_contact_steps > self._torso_contact_grace_steps

        return jnp.where(
            too_tilted_roll | too_tilted_pitch | torso_touch_persistent, 1.0, 0.0
        )

    def _curriculum_progress(self, step_count):
        if self._curriculum_steps <= 0:
            return jnp.array(1.0, dtype=jnp.float32)
        return jnp.clip(
            step_count.astype(jnp.float32) / float(self._curriculum_steps), 0.0, 1.0
        )

    def _sample_command(self, rng, difficulty=1.0):
        difficulty = jnp.asarray(difficulty, dtype=jnp.float32)
        cmd_scale = (
            self._cmd_curriculum_min_scale
            + (1.0 - self._cmd_curriculum_min_scale) * difficulty
        )
        rng_stop, rng_vx, rng_vy, rng_yaw = jax.random.split(rng, 4)
        is_stop = jax.random.uniform(rng_stop) < self._stop_probability
        vx = jax.random.uniform(
            rng_vx,
            minval=self._cmd_vx_range[0] * cmd_scale,
            maxval=self._cmd_vx_range[1] * cmd_scale,
        )
        vy = jax.random.uniform(
            rng_vy,
            minval=self._cmd_vy_range[0] * cmd_scale,
            maxval=self._cmd_vy_range[1] * cmd_scale,
        )
        yaw = jax.random.uniform(
            rng_yaw,
            minval=self._cmd_yaw_range[0] * cmd_scale,
            maxval=self._cmd_yaw_range[1] * cmd_scale,
        )
        cmd = jnp.array([vx, vy, yaw])
        stop_cmd = jnp.array([0.0, 0.0, 0.0])
        return jnp.where(is_stop, stop_cmd, cmd)

    def _get_foot_contacts(self, pipeline_state) -> jax.Array:
        contact = pipeline_state.contact
        active = contact.dist < 0.0
        contacts = jnp.zeros(4)
        for i in range(4):
            foot_id = self._foot_geom_ids[i]
            geom1_match = contact.geom1 == foot_id
            geom2_match = contact.geom2 == foot_id
            floor1_match = contact.geom2 == self._floor_geom_id
            floor2_match = contact.geom1 == self._floor_geom_id
            has_contact = jnp.any(
                active & ((geom1_match & floor1_match) | (geom2_match & floor2_match))
            )
            contacts = contacts.at[i].set(has_contact.astype(jnp.float32))
        return contacts

    def _get_foot_forces(self, pipeline_state) -> jax.Array:
        contact = pipeline_state.contact
        active = (contact.dist < 0.0).astype(jnp.float32)
        normals = contact.frame[:, 0, :]
        penetration = jnp.maximum(-contact.dist, 0.0)
        forces = jnp.zeros(12)
        for i in range(4):
            foot_id = self._foot_geom_ids[i]
            geom1_match = contact.geom1 == foot_id
            geom2_match = contact.geom2 == foot_id
            floor1_match = contact.geom2 == self._floor_geom_id
            floor2_match = contact.geom1 == self._floor_geom_id
            mask = (active * ((geom1_match & floor1_match) | (geom2_match & floor2_match)).astype(jnp.float32))
            contact_force = jnp.sum(
                normals * (mask * penetration)[:, None],
                axis=0,
            )
            forces = forces.at[i*3:(i+1)*3].set(contact_force)
        return forces

    def _get_torso_contact(self, pipeline_state) -> jax.Array:
        contact = pipeline_state.contact
        active = contact.dist < 0.0
        geom1_match = contact.geom1 == self._torso_geom_id
        geom2_match = contact.geom2 == self._torso_geom_id
        floor1_match = contact.geom2 == self._floor_geom_id
        floor2_match = contact.geom1 == self._floor_geom_id
        has_contact = jnp.any(
            active & ((geom1_match & floor1_match) | (geom2_match & floor2_match))
        )
        return has_contact.astype(jnp.float32)


def _sensor_range(mj_model, sensor_name):
    sensor_id = mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_SENSOR, sensor_name)
    start = mj_model.sensor_adr[sensor_id]
    dim = mj_model.sensor_dim[sensor_id]
    return slice(start, start + dim)


def _quat_to_rot(quat):
    w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    return jnp.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


def _quat_to_rpy(quat):
    w, x, y, z = quat[0], quat[1], quat[2], quat[3]
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = jnp.arctan2(sinr, cosr)

    sinp = 2.0 * (w * y - z * x)
    sinp = jnp.clip(sinp, -1.0, 1.0)
    pitch = jnp.arcsin(sinp)

    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = jnp.arctan2(siny, cosy)

    return jnp.array([roll, pitch, yaw])
