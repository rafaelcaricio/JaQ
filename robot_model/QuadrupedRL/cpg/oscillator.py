import numpy as np

TWO_PI = 2.0 * np.pi

TROT_OFFSETS = np.array([0.0, np.pi, np.pi, 0.0])

TROT_COUPLING = np.array([
    [0.0,    np.pi,  np.pi,  0.0],
    [-np.pi, 0.0,    0.0,   -np.pi],
    [-np.pi, 0.0,    0.0,   -np.pi],
    [0.0,    np.pi,  np.pi,  0.0],
])


def make_trot_coupling(offsets):
    n = len(offsets)
    psi = np.zeros((n, n))
    for i in range(n):
        for j in range(n):
            psi[i, j] = offsets[j] - offsets[i]
    return psi


class PhaseOscillator:
    def __init__(
        self,
        dt: float,
        base_freq: float = 2.0,
        coupling_strength: float = 5.0,
        init_phases: np.ndarray = None,
        coupling_matrix: np.ndarray = None,
    ):
        self.dt = dt
        self.base_freq = base_freq
        self.omega_base = TWO_PI * base_freq
        self.K = coupling_strength

        self._init_phases = np.array(init_phases) if init_phases is not None else TROT_OFFSETS.copy()
        self.psi = coupling_matrix if coupling_matrix is not None else make_trot_coupling(self._init_phases)
        self.phases = self._init_phases.copy()

    def reset(self):
        self.phases = self._init_phases.copy()

    def step(self, freq_offsets: np.ndarray) -> np.ndarray:
        coupling = np.zeros(4)
        for i in range(4):
            for j in range(4):
                if i != j:
                    coupling[i] += np.sin(self.phases[j] - self.phases[i] - self.psi[i, j])
            coupling[i] *= self.K

        dphi = self.omega_base + freq_offsets + coupling
        self.phases += dphi * self.dt
        self.phases = self.phases % TWO_PI
        return self.phases.copy()
