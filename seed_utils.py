ENV_SEED_STRIDE = 10_000


def environment_seed(training_seed: int, rank: int) -> int:
    """Return a deterministic environment seed unique to a training run."""
    if training_seed < 0:
        raise ValueError("training_seed must be non-negative")
    if not 0 <= rank < ENV_SEED_STRIDE:
        raise ValueError(f"rank must be between 0 and {ENV_SEED_STRIDE - 1}")
    return training_seed * ENV_SEED_STRIDE + rank
