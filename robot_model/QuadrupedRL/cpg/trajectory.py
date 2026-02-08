import numpy as np

from .oscillator import PhaseOscillator

PI = np.pi


class CPGModule:
    def __init__(
        self,
        dt: float,
        ik_fn,
        stance_foot_positions: np.ndarray,
        base_freq: float = 2.0,
        coupling_strength: float = 5.0,
        max_freq_offset: float = PI,
        max_stride: float = 0.06,
        max_step_height: float = 0.08,
        output_deltas: bool = False,
    ):
        self.oscillator = PhaseOscillator(
            dt=dt,
            base_freq=base_freq,
            coupling_strength=coupling_strength,
        )
        self.ik_fn = ik_fn
        self.stance_foot_positions = np.array(stance_foot_positions, dtype=np.float64)
        self.output_deltas = output_deltas

        self.max_freq_offset = max_freq_offset
        self.max_stride = max_stride
        self.max_step_height = max_step_height

        self._stance_angles = np.zeros(12)
        for i in range(4):
            self._stance_angles[i * 3:(i + 1) * 3] = ik_fn(i, np.zeros(3))

        self._last_joint_targets = None

    @property
    def phases(self) -> np.ndarray:
        return self.oscillator.phases

    @property
    def frequencies(self) -> np.ndarray:
        return np.full(4, self.oscillator.omega_base) + self._last_freq_offsets

    def reset(self):
        self.oscillator.reset()
        self._last_freq_offsets = np.zeros(4)
        self._last_joint_targets = None

    def step(self, action: np.ndarray) -> np.ndarray:
        freq_offsets = action[0:4] * self.max_freq_offset
        strides = action[4:8] * self.max_stride
        step_heights = (action[8:12] + 1.0) / 2.0 * self.max_step_height

        self._last_freq_offsets = freq_offsets
        phases = self.oscillator.step(freq_offsets)

        joint_targets = np.zeros(12)
        for i in range(4):
            foot_offset = self._phase_to_foot_offset(phases[i], strides[i], step_heights[i])
            joint_targets[i * 3:(i + 1) * 3] = self.ik_fn(i, foot_offset)

        if self.output_deltas:
            joint_targets = joint_targets - self._stance_angles

        self._last_joint_targets = joint_targets
        return joint_targets

    @staticmethod
    def _phase_to_foot_offset(phase: float, stride: float, height: float) -> np.ndarray:
        if phase < PI:
            progress = phase / PI
            x = stride * (2.0 * progress - 1.0)
            z = height * np.sin(PI * progress)
        else:
            progress = (phase - PI) / PI
            x = stride * (1.0 - 2.0 * progress)
            z = 0.0

        return np.array([x, 0.0, z])
