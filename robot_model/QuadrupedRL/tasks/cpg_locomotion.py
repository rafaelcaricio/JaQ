import math

import gymnasium.spaces as gym_spaces
import numpy as np

from qdpgym.sim.abc import Quadruped, QuadrupedHandle
from qdpgym.sim.task import NullTask

ATANH0_9 = math.atanh(0.9)


class CPGLocomotionTask(NullTask):
    ACTOR_OBS_DIM = 60
    CRITIC_OBS_DIM = 107

    observation_space = gym_spaces.Box(low=-np.inf, high=np.inf, shape=(107,))
    action_space = gym_spaces.Box(low=-1., high=1., shape=(12,))

    REWARD_COEFF = 0.05
    REWARD_WEIGHTS = {
        'velocity': 0.35,
        'yaw_rate': 0.20,
        'orientation': 0.15,
        'energy': 0.10,
        'foot_slip': 0.10,
        'alive': 0.10,
    }

    def __init__(self, time_limit=20.0):
        super().__init__()
        self._cmd = np.zeros(3)
        self._last_action = np.zeros(12)
        self._time_limit = time_limit

        self._cmd_interval = 0.0
        self._cmd_last_update = 0.0
        self._stop_prob = 0.2

        self._reward = 0.0
        self._reward_details = {}
        self._substep_cnt = 0

        self._cpg_phases = np.array([0.0, np.pi, np.pi, 0.0])
        self._cpg_frequencies = np.full(4, 2.0 * np.pi * 2.0)

    @property
    def cmd(self):
        return self._cmd.copy()

    @cmd.setter
    def cmd(self, value):
        self._cmd = np.array(value)

    @property
    def np_random(self):
        return self._env.np_random

    def register_env(self, robot, env):
        super().register_env(robot, env)
        robot.set_latency(0., 0.03)

    def init_episode(self):
        self._robot.set_init_pose(
            yaw=self.np_random.random() * 2 * np.pi
        )
        self._cmd = self._sample_command()
        self._cmd_interval = self.np_random.uniform(0.5, 5.0)
        self._cmd_last_update = 0.0
        self._last_action = np.zeros(12)
        self._cpg_phases = np.array([0.0, np.pi, np.pi, 0.0])
        self._cpg_frequencies = np.full(4, 2.0 * np.pi * 2.0)
        super().init_episode()

    def before_step(self, action):
        self._reward = 0.0
        self._reward_details.clear()
        self._substep_cnt = 0
        self._last_action = np.array(action)
        return super().before_step(action)

    def after_substep(self):
        reward, details = self._compute_reward()
        self._reward += reward
        if self._reward_details:
            for k, v in details.items():
                self._reward_details[k] += v
        else:
            self._reward_details = details.copy()
        self._substep_cnt += 1
        super().after_substep()

    def after_step(self):
        if self._substep_cnt > 0:
            self._reward /= self._substep_cnt
            for k in self._reward_details:
                self._reward_details[k] /= self._substep_cnt

        if self._env.sim_time >= self._cmd_last_update + self._cmd_interval:
            self._cmd = self._sample_command()
            self._cmd_last_update = self._env.sim_time
            self._cmd_interval = self.np_random.uniform(0.5, 5.0)

        super().after_step()

    def get_observation(self):
        actor_obs = self._build_actor_obs()
        critic_obs = self._build_critic_obs(actor_obs)
        return critic_obs.astype(np.float32)

    def get_reward(self, detailed=True):
        if detailed:
            return self._reward, self._reward_details
        return self._reward

    def is_failed(self):
        roll = self._robot.get_base_rpy()[0]
        rel_h = self._env.get_relative_robot_height()
        if (
            rel_h < self._robot.STANCE_HEIGHT * 0.5 or
            rel_h > self._robot.STANCE_HEIGHT * 1.5 or
            abs(roll) > np.pi / 3 or
            self._robot.get_torso_contact()
        ):
            return True
        return False

    def is_succeeded(self):
        x, y, _ = self._robot.get_base_pos()
        return self._env.arena.out_of_range(x, y)

    def set_cpg_state(self, phases, frequencies):
        self._cpg_phases = phases
        self._cpg_frequencies = frequencies

    def _sample_command(self):
        rng = self.np_random
        if rng.random() < self._stop_prob:
            return np.array([0.0, 0.0, rng.uniform(-1.0, 1.0)])
        vx = rng.uniform(-0.3, 0.5)
        vy = 0.0
        yaw = rng.uniform(-1.0, 1.0)
        return np.array([vx, vy, yaw])

    def _build_actor_obs(self):
        n: QuadrupedHandle = self._robot.noisy

        rot = n.get_base_rot()
        projected_gravity = rot.T @ np.array([0.0, 0.0, -1.0])

        obs = np.concatenate([
            self._cmd,                                       # 3
            projected_gravity,                               # 3
            n.get_gyro(),                                    # 3
            n.get_velocimeter(),                             # 3
            n.get_joint_pos() - self._robot.STANCE_CONFIG,   # 12
            n.get_joint_vel(),                               # 12
            self._last_action,                               # 12
            np.sin(self._cpg_phases),                        # 4
            np.cos(self._cpg_phases),                        # 4
            self._cpg_frequencies,                           # 4
        ])                                                   # total: 60
        return obs

    def _build_critic_obs(self, actor_obs):
        r: Quadruped = self._robot

        extra = np.concatenate([
            r.get_foot_contacts().astype(np.float64),        # 4
            r.get_force_sensor().reshape(-1),                # 12
            np.array([self._env.get_relative_robot_height()]),  # 1
            r.get_foot_pos().reshape(-1),                    # 12
            r.get_base_lin(),                                # 3
            r.get_base_rpy()[:2],                            # 2
            np.array([float(r.get_torso_contact())]),        # 1
            r.get_last_torque() if r.get_last_torque() is not None else np.zeros(12),  # 12
        ])                                                   # extra: 47

        return np.concatenate([actor_obs, extra])            # total: 107

    def _compute_reward(self):
        w = self.REWARD_WEIGHTS
        details = {}

        details['velocity'] = self._reward_velocity()
        details['yaw_rate'] = self._reward_yaw_rate()
        details['orientation'] = self._reward_orientation()
        details['energy'] = self._reward_energy()
        details['foot_slip'] = self._reward_foot_slip()
        details['alive'] = 1.0

        total = sum(details[k] * w[k] for k in w) * self.REWARD_COEFF
        return total, details

    def _reward_velocity(self):
        lin_cmd = self._cmd[:2]
        lin_vel = self._robot.get_velocimeter()[:2]

        if (lin_cmd == 0.0).all():
            speed = np.linalg.norm(lin_vel)
            return 1.0 - min(speed / 0.3, 1.0)

        proj_vel = np.dot(lin_cmd, lin_vel)
        ort_vel = np.linalg.norm(lin_vel - lin_cmd * proj_vel)
        desired_speed = 1.5 / max(np.linalg.norm(lin_cmd * np.array([1.5, 1.0])), 1e-6)

        proj_rew = math.tanh(proj_vel * ATANH0_9 / desired_speed)
        ort_pen = 1.0 - min((ort_vel / 0.3) ** 2, 1.0)

        return 0.67 * proj_rew + 0.33 * ort_pen

    def _reward_yaw_rate(self):
        yaw_cmd = self._cmd[2]
        yaw_rate = self._robot.get_base_rpy_rate()[2]
        max_yaw_rate = 3.0
        error = yaw_rate - yaw_cmd * max_yaw_rate
        return math.exp(-(error ** 2))

    def _reward_orientation(self):
        rpy = self._robot.get_base_rpy()
        rpy_rate = self._robot.get_base_rpy_rate()

        roll_pen = min((rpy[0] / (np.pi / 12)) ** 2, 1.0)
        pitch_pen = min((rpy[1] / (np.pi / 24)) ** 2, 1.0)
        posture = 1.0 - (roll_pen + pitch_pen) / 2.0

        roll_rate_pen = min((rpy_rate[0] / 1.0) ** 2, 1.0)
        pitch_rate_pen = min((rpy_rate[1] / 0.5) ** 2, 1.0)
        rate = 1.0 - (roll_rate_pen + pitch_rate_pen) / 2.0

        return 0.5 * posture + 0.5 * rate

    def _reward_energy(self):
        torque = self._robot.get_last_torque()
        if torque is None:
            return 1.0
        torque_sq = torque ** 2
        penalty = np.sum(np.minimum(torque_sq / 900.0, 1.0)) / 12.0
        return 1.0 - penalty

    def _reward_foot_slip(self):
        slip_vel = self._robot.get_slip_vel()
        penalty = np.sum(np.minimum(np.abs(slip_vel) / 0.5, 1.0)) / 4.0
        return 1.0 - penalty
