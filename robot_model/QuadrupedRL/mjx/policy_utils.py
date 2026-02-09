"""Shared policy construction for MJX evaluation scripts."""
from brax.training.agents.ppo import networks as ppo_networks
from brax.training.acme import running_statistics
from flax import linen


def make_policy(env, params, env_type="cpg", normalize_observations=False):
    """Build a deterministic inference function from trained PPO params.

    Args:
        env: Brax PipelineEnv instance (JaqCPGEnv or JaqDirectEnv).
        params: Loaded Brax model params (from brax.io.model.load_params).
        env_type: "cpg" or "direct".
        normalize_observations: Must match the training setting.

    Returns:
        A JIT-able inference function: (obs, rng) -> (action, extras).
    """
    obs_size = env.observation_size
    action_size = env.action_size

    if normalize_observations:
        preprocess_fn = running_statistics.normalize
    else:
        preprocess_fn = lambda x, y: x

    if env_type == "direct":
        network = ppo_networks.make_ppo_networks(
            observation_size=obs_size,
            action_size=action_size,
            preprocess_observations_fn=preprocess_fn,
            policy_hidden_layer_sizes=(512, 256, 128),
            value_hidden_layer_sizes=(512, 256, 128),
            activation=linen.elu,
            policy_obs_key='state',
            value_obs_key='privileged_state',
        )
    else:
        network = ppo_networks.make_ppo_networks(
            observation_size=obs_size,
            action_size=action_size,
            preprocess_observations_fn=preprocess_fn,
            policy_hidden_layer_sizes=(256, 256),
            value_hidden_layer_sizes=(256, 256),
            activation=linen.tanh,
            policy_obs_key='state',
            value_obs_key='privileged_state',
        )

    inference_fn = ppo_networks.make_inference_fn(network)(
        params, deterministic=True
    )
    return inference_fn
