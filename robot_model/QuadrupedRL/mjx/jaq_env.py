import os
from typing import Dict, Tuple

import jax
import jax.numpy as jnp
from brax import base
from brax.envs.base import PipelineEnv, State
from brax.io import mjcf
import mujoco

from mjx.cpg_jax import (
    cpg_step,
    TROT_OFFSETS,
    TROT_COUPLING,
    PI,
    TWO_PI,
)


ACTOR_OBS_DIM = 60
CRITIC_OBS_DIM = 107

REWARD_WEIGHTS = {
    'velocity': 0.40,
    'yaw_rate': 0.10,
    'orientation': 0.05,
    'energy': 0.05,
    'foot_slip': 0.05,
    'alive': 0.05,
    'action_rate': 0.05,
    'gait': 0.15,
    'smoothness': 0.10,
}
REWARD_COEFF = 0.1

STANCE_CONFIG = jnp.array([
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
    0.0, 0.15, -0.3,
])


class JaqCPGEnv(PipelineEnv):
    ACTOR_OBS_DIM = ACTOR_OBS_DIM
    CRITIC_OBS_DIM = CRITIC_OBS_DIM

    def __init__(
        self,
        omega_base: float = 2.0 * 2.0 * 3.14159265,
        coupling_strength: float = 5.0,
        max_freq_offset: float = 3.14159265,
        max_stride: float = 0.3,
        max_step_height: float = 0.4,
        cmd_vx_range: Tuple[float, float] = (-0.3, 0.5),
        cmd_yaw_range: Tuple[float, float] = (-1.0, 1.0),
        stop_probability: float = 0.1,
        healthy_z_range: Tuple[float, float] = (-0.2, 0.35),
        max_roll: float = 1.0472,
        **kwargs,
    ):
        xml_path = os.path.join(
            os.path.dirname(__file__), 'xmls', 'scene_mjx.xml'
        )
        mj_model = mujoco.MjModel.from_xml_path(xml_path)
        sys = mjcf.load_model(mj_model)

        physics_steps_per_control = 10
        kwargs['n_frames'] = kwargs.get('n_frames', physics_steps_per_control)
        kwargs['backend'] = 'mjx'

        super().__init__(sys=sys, **kwargs)

        self._omega_base = omega_base
        self._coupling_strength = coupling_strength
        self._max_freq_offset = max_freq_offset
        self._max_stride = max_stride
        self._max_step_height = max_step_height
        self._cmd_vx_range = cmd_vx_range
        self._cmd_yaw_range = cmd_yaw_range
        self._stop_probability = stop_probability
        self._healthy_z_range = healthy_z_range
        self._max_roll = max_roll

        self._coupling_matrix = TROT_COUPLING
        self._init_phases = TROT_OFFSETS

        self._floor_geom_id = mujoco.mj_name2id(
            mj_model, mujoco.mjtObj.mjOBJ_GEOM, 'floor'
        )
        foot_geom_names = ['rb_foot', 'lb_foot', 'rf_foot', 'fl_foot']
        self._foot_geom_ids = jnp.array([
            mujoco.mj_name2id(mj_model, mujoco.mjtObj.mjOBJ_GEOM, name)
            for name in foot_geom_names
        ])

        self._torso_geom_id = mujoco.mj_name2id(
            mj_model, mujoco.mjtObj.mjOBJ_GEOM, 'torso_collision'
        )

        self._sensor_gyro_idx = _sensor_range(mj_model, 'imu_gyro')
        self._sensor_accel_idx = _sensor_range(mj_model, 'imu_accel')
        self._sensor_veloc_idx = _sensor_range(mj_model, 'imu_velocimeter')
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

    def reset(self, rng: jax.Array) -> State:
        rng, rng_cmd, rng_cmd_interval = jax.random.split(rng, 3)

        q = self._init_q
        qd = jnp.zeros(self.sys.qd_size())
        pipeline_state = self.pipeline_init(q, qd)

        cmd = self._sample_command(rng_cmd)
        cmd_interval = jax.random.uniform(rng_cmd_interval, minval=0.5, maxval=5.0)

        info = {
            'cpg_phases': self._init_phases,
            'cpg_frequencies': jnp.full(4, self._omega_base),
            'prev_action': jnp.zeros(12),
            'last_action': jnp.zeros(12),
            'foot_air_time': jnp.zeros(4),
            'cmd': cmd,
            'cmd_time': jnp.array(0.0),
            'cmd_interval': cmd_interval,
            'step_count': jnp.array(0),
            'rng': rng,
        }

        obs = self._get_obs(pipeline_state, info)
        reward, done = jnp.zeros(2)

        metrics = {k: jnp.array(0.0) for k in REWARD_WEIGHTS}
        metrics['total_reward'] = jnp.array(0.0)

        return State(pipeline_state, obs, reward, done, metrics, info)

    def step(self, state: State, action: jax.Array) -> State:
        action = jnp.clip(action, -1.0, 1.0)
        info = state.info
        pipeline_state0 = state.pipeline_state

        new_phases, joint_targets, freq_offsets = cpg_step(
            info['cpg_phases'],
            action,
            self._default_joint_angles,
            self.dt,
            self._omega_base,
            self._coupling_strength,
            self._coupling_matrix,
            self._max_freq_offset,
            self._max_stride,
            self._max_step_height,
        )

        pipeline_state = self.pipeline_step(pipeline_state0, joint_targets)

        frequencies = jnp.full(4, self._omega_base) + freq_offsets
        step_count = info['step_count'] + 1
        sim_time = step_count * self.dt

        foot_contacts = self._get_foot_contacts(pipeline_state)
        foot_air_time = jnp.where(
            foot_contacts > 0.5,
            0.0,
            info['foot_air_time'] + self.dt,
        )

        rng, rng_cmd, rng_interval = jax.random.split(info['rng'], 3)
        new_cmd = self._sample_command(rng_cmd)
        new_interval = jax.random.uniform(rng_interval, minval=0.5, maxval=5.0)
        should_resample = sim_time >= info['cmd_time'] + info['cmd_interval']
        cmd = jnp.where(should_resample, new_cmd, info['cmd'])
        cmd_time = jnp.where(should_resample, sim_time, info['cmd_time'])
        cmd_interval = jnp.where(should_resample, new_interval, info['cmd_interval'])

        info = dict(state.info)
        info.update(
            cpg_phases=new_phases,
            cpg_frequencies=frequencies,
            prev_action=state.info['last_action'],
            last_action=action,
            foot_air_time=foot_air_time,
            cmd=cmd,
            cmd_time=cmd_time,
            cmd_interval=cmd_interval,
            step_count=step_count,
            rng=rng,
        )

        obs = self._get_obs(pipeline_state, info)
        reward, reward_details = self._compute_reward(pipeline_state, info)
        done = self._compute_done(pipeline_state)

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

        gyro = sensordata[self._sensor_gyro_idx]
        velocimeter = sensordata[self._sensor_veloc_idx]
        quat = pipeline_state.q[3:7]

        rot = _quat_to_rot(quat)
        projected_gravity = rot.T @ jnp.array([0.0, 0.0, -1.0])

        joint_pos = pipeline_state.q[7:]
        joint_vel = pipeline_state.qd[6:]

        actor_obs = jnp.concatenate([
            info['cmd'],
            projected_gravity,
            gyro,
            velocimeter,
            joint_pos - self._default_joint_angles,
            joint_vel,
            info['last_action'],
            jnp.sin(info['cpg_phases']),
            jnp.cos(info['cpg_phases']),
            info['cpg_frequencies'],
        ])

        foot_contacts = self._get_foot_contacts(pipeline_state)
        foot_forces = self._get_foot_forces(pipeline_state)
        height = pipeline_state.q[2]
        foot_positions = jnp.concatenate([
            sensordata[idx] for idx in self._sensor_foot_pos_indices
        ])
        base_linvel = pipeline_state.qd[:3]
        rpy = _quat_to_rpy(pipeline_state.q[3:7])
        torso_contact = self._get_torso_contact(pipeline_state)
        torques = pipeline_state.qfrc_actuator[6:]

        privileged_obs = jnp.concatenate([
            actor_obs,
            foot_contacts,
            foot_forces,
            jnp.array([height]),
            foot_positions,
            base_linvel,
            rpy[:2],
            jnp.array([torso_contact]),
            torques,
        ])

        return {
            'state': actor_obs,
            'privileged_state': privileged_obs,
        }

    def _compute_reward(self, pipeline_state, info):
        details = {}
        details['velocity'] = self._reward_velocity(pipeline_state, info)
        details['yaw_rate'] = self._reward_yaw_rate(pipeline_state, info)
        details['orientation'] = self._reward_orientation(pipeline_state)
        details['energy'] = self._reward_energy(pipeline_state)
        details['foot_slip'] = self._reward_foot_slip(pipeline_state)
        details['alive'] = jnp.array(1.0)
        details['action_rate'] = self._reward_action_rate(info)
        details['gait'] = self._reward_gait(pipeline_state, info)
        details['smoothness'] = self._reward_smoothness(pipeline_state)

        total = sum(details[k] * REWARD_WEIGHTS[k] for k in REWARD_WEIGHTS) * REWARD_COEFF
        return total, details

    def _reward_velocity(self, pipeline_state, info):
        cmd = info['cmd']
        lin_cmd = cmd[:2]
        velocimeter = pipeline_state.sensordata[self._sensor_veloc_idx]
        lin_vel = velocimeter[:2]

        lin_error = jnp.sum((lin_vel - lin_cmd) ** 2)
        return jnp.exp(-lin_error / 0.25)

    def _reward_yaw_rate(self, pipeline_state, info):
        yaw_cmd = info['cmd'][2]
        gyro = pipeline_state.sensordata[self._sensor_gyro_idx]
        yaw_rate = gyro[2]
        error = (yaw_rate - yaw_cmd) ** 2
        return jnp.exp(-error / 0.25)

    def _reward_orientation(self, pipeline_state):
        rpy = _quat_to_rpy(pipeline_state.q[3:7])
        roll, pitch = rpy[0], rpy[1]

        gyro = pipeline_state.sensordata[self._sensor_gyro_idx]
        roll_rate, pitch_rate = gyro[0], gyro[1]

        roll_pen = jnp.minimum((roll / (PI / 12.0)) ** 2, 1.0)
        pitch_pen = jnp.minimum((pitch / (PI / 24.0)) ** 2, 1.0)
        posture = 1.0 - (roll_pen + pitch_pen) / 2.0

        roll_rate_pen = jnp.minimum((roll_rate / 1.0) ** 2, 1.0)
        pitch_rate_pen = jnp.minimum((pitch_rate / 0.5) ** 2, 1.0)
        rate = 1.0 - (roll_rate_pen + pitch_rate_pen) / 2.0

        return 0.5 * posture + 0.5 * rate

    def _reward_energy(self, pipeline_state):
        torques = pipeline_state.qfrc_actuator[6:]
        torque_sq = torques ** 2
        penalty = jnp.sum(jnp.minimum(torque_sq / 900.0, 1.0)) / 12.0
        return 1.0 - penalty

    def _reward_foot_slip(self, pipeline_state):
        foot_contacts = self._get_foot_contacts(pipeline_state)
        foot_vels = jnp.stack([
            pipeline_state.sensordata[idx]
            for idx in self._sensor_foot_vel_indices
        ])
        slip_speed = jnp.linalg.norm(foot_vels[:, :2], axis=1)
        slip_penalty = foot_contacts * jnp.minimum(slip_speed / 0.5, 1.0)
        return 1.0 - jnp.sum(slip_penalty) / 4.0

    def _reward_action_rate(self, info):
        action_diff = info['last_action'] - info['prev_action']
        return jnp.exp(-jnp.sum(action_diff ** 2))

    def _reward_gait(self, pipeline_state, info):
        foot_contacts = self._get_foot_contacts(pipeline_state)
        n_contacts = jnp.sum(foot_contacts)
        # Trot pattern: exactly 2 feet on ground at a time
        contact_pattern = jnp.exp(-((n_contacts - 2.0) ** 2))
        # Reward feet that have been cycling (were recently in air)
        # Each foot that just landed (contact=1 but had air time) gets bonus
        had_air = (info['foot_air_time'] > 0.02).astype(jnp.float32)
        stepping = jnp.sum(had_air) / 4.0
        return 0.5 * contact_pattern + 0.5 * stepping

    def _reward_smoothness(self, pipeline_state):
        gyro = pipeline_state.sensordata[self._sensor_gyro_idx]
        accel = pipeline_state.sensordata[self._sensor_accel_idx]
        # Penalize body angular velocity (shaking/wobbling)
        gyro_penalty = jnp.sum(gyro ** 2)
        # Penalize lateral/vertical acceleration spikes (jerky motion)
        # accel[0]=x(forward), accel[1]=y(lateral), accel[2]=z(vertical)
        # Allow forward accel, penalize lateral and vertical deviations from gravity
        lateral_accel = accel[1] ** 2
        vertical_accel = (accel[2] - 9.81) ** 2  # deviation from gravity
        accel_penalty = lateral_accel + vertical_accel
        # Combined: low gyro + low accel deviation = smooth motion
        gyro_reward = jnp.exp(-gyro_penalty / 2.0)
        accel_reward = jnp.exp(-accel_penalty / 20.0)
        return 0.5 * gyro_reward + 0.5 * accel_reward

    def _compute_done(self, pipeline_state):
        rpy = _quat_to_rpy(pipeline_state.q[3:7])
        height = pipeline_state.q[2]

        too_low = height < self._healthy_z_range[0]
        too_high = height > self._healthy_z_range[1]
        too_tilted = jnp.abs(rpy[0]) > self._max_roll
        torso_touch = self._get_torso_contact(pipeline_state) > 0.5

        return jnp.where(
            too_low | too_high | too_tilted | torso_touch, 1.0, 0.0
        )

    def _sample_command(self, rng):
        rng_stop, rng_vx, rng_yaw = jax.random.split(rng, 3)
        is_stop = jax.random.uniform(rng_stop) < self._stop_probability
        vx = jax.random.uniform(
            rng_vx, minval=self._cmd_vx_range[0], maxval=self._cmd_vx_range[1]
        )
        yaw = jax.random.uniform(
            rng_yaw, minval=self._cmd_yaw_range[0], maxval=self._cmd_yaw_range[1]
        )
        cmd = jnp.array([vx, 0.0, yaw])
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
