"""Heightfield terrain generation for MJX locomotion training."""

import numpy as np


def generate_wave_terrain(
    nrow: int = 200,
    ncol: int = 200,
    wavelength_x: float = 0.4,
    wavelength_y: float = 0.4,
    area_size: float = 10.0,
) -> np.ndarray:
    """Generate sinusoidal wave terrain.

    Returns array of shape (nrow, ncol) with values in [0, 1].
    Actual height = value * hfield_size[2] (z_max).

    Args:
        nrow: Number of rows in heightfield grid.
        ncol: Number of columns in heightfield grid.
        wavelength_x: Wavelength of waves in x direction (meters).
        wavelength_y: Wavelength of waves in y direction (meters).
        area_size: Total terrain size in meters (half-extent * 2).
    """
    freq_x = 2.0 * np.pi / wavelength_x
    freq_y = 2.0 * np.pi / wavelength_y

    x = np.linspace(-area_size / 2, area_size / 2, ncol)
    y = np.linspace(-area_size / 2, area_size / 2, nrow)
    X, Y = np.meshgrid(x, y)

    # Superpose two perpendicular sine waves
    wave = (np.sin(freq_x * X) + np.sin(freq_y * Y)) / 2.0

    # Normalize to [0, 1]
    wave = (wave - wave.min()) / (wave.max() - wave.min() + 1e-8)
    return wave.astype(np.float32)


def generate_perlin_terrain(
    nrow: int = 200,
    ncol: int = 200,
    octaves: int = 4,
    base_freq: int = 4,
    seed: int = 0,
) -> np.ndarray:
    """Generate Perlin-like fractal noise terrain using superposed sine waves.

    Approximates Perlin noise without external dependencies by summing
    multiple octaves of randomized sine waves.

    Returns array of shape (nrow, ncol) with values in [0, 1].

    Args:
        nrow: Number of rows.
        ncol: Number of columns.
        octaves: Number of noise octaves (more = finer detail).
        base_freq: Base spatial frequency.
        seed: Random seed for reproducibility.
    """
    rng = np.random.RandomState(seed)
    terrain = np.zeros((nrow, ncol), dtype=np.float64)

    x = np.linspace(0, 1, ncol)
    y = np.linspace(0, 1, nrow)
    X, Y = np.meshgrid(x, y)

    amplitude = 1.0
    for octave in range(octaves):
        freq = base_freq * (2 ** octave)
        phase_x = rng.uniform(0, 2 * np.pi)
        phase_y = rng.uniform(0, 2 * np.pi)
        angle = rng.uniform(0, np.pi)

        # Rotated wave to break axis alignment
        Xr = X * np.cos(angle) + Y * np.sin(angle)
        Yr = -X * np.sin(angle) + Y * np.cos(angle)

        terrain += amplitude * (
            np.sin(freq * 2 * np.pi * Xr + phase_x)
            * np.cos(freq * 2 * np.pi * Yr + phase_y)
        )
        amplitude *= 0.5  # persistence

    # Normalize to [0, 1]
    terrain = (terrain - terrain.min()) / (terrain.max() - terrain.min() + 1e-8)
    return terrain.astype(np.float32)


def apply_terrain_to_model(model, terrain_data: np.ndarray) -> None:
    """Set heightfield data on a MuJoCo model.

    Args:
        model: mujoco.MjModel with an hfield asset defined.
        terrain_data: Array of shape (nrow, ncol) with values in [0, 1].
    """
    nrow = model.hfield_nrow[0]
    ncol = model.hfield_ncol[0]
    assert terrain_data.shape == (nrow, ncol), (
        f"Terrain shape {terrain_data.shape} != hfield ({nrow}, {ncol})"
    )
    model.hfield_data[:] = terrain_data.flatten()
