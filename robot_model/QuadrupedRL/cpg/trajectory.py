import numpy as np

from .oscillator import PhaseOscillator

PI = np.pi


class CPGModule:
    def __init__(
        self,
        dt: float,
        stance_config: np.ndarray,
        base_freq: float = 2.0,
        coupling_strength: float = 5.0,
        max_freq_offset: float = PI,
        max_stride: float = 0.3,
        max_step_height: float = 0.4,
        **_kwargs,
    ):
        self.oscillator = PhaseOscillator(
            dt=dt,
            base_freq=base_freq,
            coupling_strength=coupling_strength,
        )
        self.stance_config = np.array(stance_config, dtype=np.float64)

        self.max_freq_offset = max_freq_offset
        self.max_stride = max_stride
        self.max_step_height = max_step_height

        self._last_freq_offsets = np.zeros(4)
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
        step_heights = np.abs(action[8:12]) * self.max_step_height

        self._last_freq_offsets = freq_offsets
        phases = self.oscillator.step(freq_offsets)

        joint_targets = self.stance_config.copy()
        for i in range(4):
            thigh_delta, calf_delta = self._phase_to_joint_deltas(
                phases[i], strides[i], step_heights[i]
            )
            joint_targets[i * 3 + 1] += thigh_delta
            joint_targets[i * 3 + 2] += calf_delta

        self._last_joint_targets = joint_targets
        return joint_targets

    @staticmethod
    def _phase_to_joint_deltas(phase: float, stride: float, height: float):
        if phase < PI:
            progress = phase / PI
            thigh_delta = -height * np.sin(PI * progress) + stride * (2.0 * progress - 1.0)
            calf_delta = height * np.sin(PI * progress) * 0.5
        else:
            progress = (phase - PI) / PI
            thigh_delta = stride * (1.0 - 2.0 * progress)
            calf_delta = 0.0

        return thigh_delta, calf_delta
