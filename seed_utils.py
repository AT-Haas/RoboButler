ENV_SEED_STRIDE = 10_000
ENV_SEED_SCHEME = "model_seed_times_10000_post_model_init_v2"


def environment_seed(training_seed: int, rank: int) -> int:
    """Return a deterministic environment seed unique to a training run."""
    if training_seed < 0:
        raise ValueError("training_seed must be non-negative")
    if not 0 <= rank < ENV_SEED_STRIDE:
        raise ValueError(f"rank must be between 0 and {ENV_SEED_STRIDE - 1}")
    return training_seed * ENV_SEED_STRIDE + rank


def seed_vector_env(vec_env, training_seed: int, num_envs: int) -> list[int]:
    """Apply the environment seed block after SB3 has initialized the model."""
    expected_seeds = [
        environment_seed(training_seed, rank) for rank in range(num_envs)
    ]
    actual_seeds = list(vec_env.seed(expected_seeds[0]))
    if actual_seeds != expected_seeds:
        raise RuntimeError(
            f"Vector environment returned seeds {actual_seeds}, "
            f"expected {expected_seeds}."
        )
    return actual_seeds
