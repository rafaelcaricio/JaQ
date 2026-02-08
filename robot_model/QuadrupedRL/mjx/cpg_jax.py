import jax
import jax.numpy as jnp

PI = jnp.pi
TWO_PI = 2.0 * jnp.pi

TROT_OFFSETS = jnp.array([0.0, jnp.pi, jnp.pi, 0.0])


def make_trot_coupling(offsets):
    return offsets[None, :] - offsets[:, None]


TROT_COUPLING = make_trot_coupling(TROT_OFFSETS)

DEFAULT_CPG_CONFIG = {
    'omega_base': 2.0 * TWO_PI,
    'coupling_strength': 5.0,
    'max_freq_offset': PI,
    'max_stride': 0.3,
    'max_step_height': 0.4,
}


def oscillator_step(phases, freq_offsets, omega_base, K, psi, dt):
    diff = phases[None, :] - phases[:, None] - psi
    coupling = K * jnp.sum(jnp.sin(diff) * (1.0 - jnp.eye(4)), axis=1)
    dphase = omega_base + freq_offsets + coupling
    return (phases + dphase * dt) % TWO_PI


def phase_to_joint_deltas(phase, stride, height):
    is_swing = phase < PI

    progress_swing = phase / PI
    progress_stance = (phase - PI) / PI

    thigh_swing = -height * jnp.sin(PI * progress_swing) + stride * (2.0 * progress_swing - 1.0)
    calf_swing = height * jnp.sin(PI * progress_swing) * 0.5

    thigh_stance = stride * (1.0 - 2.0 * progress_stance)
    calf_stance = 0.0

    thigh_delta = jnp.where(is_swing, thigh_swing, thigh_stance)
    calf_delta = jnp.where(is_swing, calf_swing, calf_stance)

    return thigh_delta, calf_delta


def cpg_step(phases, action, stance_config, dt, omega_base, K, psi,
             max_freq_offset, max_stride, max_step_height):
    freq_offsets = action[0:4] * max_freq_offset
    strides = action[4:8] * max_stride
    step_heights = jnp.abs(action[8:12]) * max_step_height

    new_phases = oscillator_step(phases, freq_offsets, omega_base, K, psi, dt)

    thigh_deltas, calf_deltas = jax.vmap(phase_to_joint_deltas)(
        new_phases, strides, step_heights
    )

    joint_targets = stance_config.at[1].add(thigh_deltas[0])
    joint_targets = joint_targets.at[2].add(calf_deltas[0])
    joint_targets = joint_targets.at[4].add(thigh_deltas[1])
    joint_targets = joint_targets.at[5].add(calf_deltas[1])
    joint_targets = joint_targets.at[7].add(thigh_deltas[2])
    joint_targets = joint_targets.at[8].add(calf_deltas[2])
    joint_targets = joint_targets.at[10].add(thigh_deltas[3])
    joint_targets = joint_targets.at[11].add(calf_deltas[3])

    return new_phases, joint_targets, freq_offsets
