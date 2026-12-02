"""Read waypoint recordings as transitions for BC and off-policy RL."""

from dataclasses import dataclass
import hashlib
import json
from pathlib import Path

import gymnasium as gym
from gymnasium import spaces
import numpy as np


@dataclass
class DemoDataset:
    observations: dict
    next_observations: dict
    actions: np.ndarray
    rewards: np.ndarray
    terminated: np.ndarray
    truncated: np.ndarray
    episode_ids: np.ndarray
    files: list
    fingerprint: str

    def split_episodes(self, seed, validation_fraction=0.2):
        """Keep whole episodes together, rather than leaking adjacent frames."""
        if len(self.files) < 2:
            raise ValueError("BC needs at least two successful episodes for a train/validation split.")
        if not 0 < validation_fraction < 1:
            raise ValueError("validation_fraction must be between zero and one.")

        rng = np.random.default_rng(seed)
        episode_order = rng.permutation(len(self.files))
        validation_count = max(1, round(len(self.files) * validation_fraction))
        validation_count = min(validation_count, len(self.files) - 1)
        validation_episodes = episode_order[:validation_count]
        validation_mask = np.isin(self.episode_ids, validation_episodes)
        train_indices = np.flatnonzero(~validation_mask)
        validation_indices = np.flatnonzero(validation_mask)
        return train_indices, validation_indices


def load_demos(directory):
    directory = Path(directory)
    recordings = sorted(directory.glob("episode_*.npz"))
    if not recordings:
        raise ValueError(f"No waypoint recordings found in {directory}.")

    observations = {}
    next_observations = {}
    actions = []
    rewards = []
    terminated = []
    truncated = []
    episode_ids = []
    accepted_files = []
    digest = hashlib.sha256()

    for path in recordings:
        # The recorder uses numeric arrays and a JSON string, never pickle.
        with np.load(path, allow_pickle=False) as recording:
            metadata = json.loads(recording["metadata_json"].item())
            if metadata.get("success") is not True:
                continue

            episode_actions = np.asarray(recording["actions"], dtype=np.float32)
            length = len(episode_actions)
            if length == 0 or episode_actions.shape != (length, 4):
                raise ValueError(f"Invalid action shape in {path}.")
            if not np.all(np.isfinite(episode_actions)) or np.any(np.abs(episode_actions) > 1):
                raise ValueError(f"Actions outside the normalized [-1, 1] range in {path}.")

            keys = sorted(key[4:] for key in recording.files if key.startswith("obs/"))
            if not keys or (observations and keys != sorted(observations)):
                raise ValueError(f"Inconsistent observation keys in {path}.")

            for key in keys:
                values = np.asarray(recording[f"obs/{key}"], dtype=np.float32)
                if values.ndim != 2 or len(values) != length + 1:
                    raise ValueError(f"Expected T+1 observations for {key} in {path}.")
                if not np.all(np.isfinite(values)):
                    raise ValueError(f"Non-finite observations in {path}.")
                if key in observations and values.shape[1:] != observations[key][0].shape[1:]:
                    raise ValueError(f"Inconsistent observation shape for {key} in {path}.")
                observations.setdefault(key, []).append(values[:-1].copy())
                next_observations.setdefault(key, []).append(values[1:].copy())

            for key in ("rewards", "terminated", "truncated"):
                if recording[key].shape != (length,):
                    raise ValueError(f"Invalid {key} shape in {path}.")
            if not np.all(np.isfinite(recording["rewards"])):
                raise ValueError(f"Non-finite rewards in {path}.")

            episode_ids.append(np.full(length, len(accepted_files), dtype=np.int64))
            accepted_files.append(path.name)
            actions.append(episode_actions.copy())
            rewards.append(recording["rewards"].astype(np.float32))
            terminated.append(recording["terminated"].astype(bool))
            truncated.append(recording["truncated"].astype(bool))

        digest.update(path.name.encode("utf-8"))
        digest.update(path.read_bytes())

    if not accepted_files:
        raise ValueError(f"No successful demonstrations found in {directory}.")

    return DemoDataset(
        observations={key: np.concatenate(values) for key, values in observations.items()},
        next_observations={key: np.concatenate(values) for key, values in next_observations.items()},
        actions=np.concatenate(actions),
        rewards=np.concatenate(rewards),
        terminated=np.concatenate(terminated),
        truncated=np.concatenate(truncated),
        episode_ids=np.concatenate(episode_ids),
        files=accepted_files,
        fingerprint=digest.hexdigest(),
    )


class DemoSpaceEnv(gym.Env):
    """Expose spaces to SB3 without loading MuJoCo during supervised training."""

    def __init__(self, observations):
        observation_spaces = {}
        for key, values in observations.items():
            observation_spaces[key] = spaces.Box(
                low=-np.inf,
                high=np.inf,
                shape=values.shape[1:],
                dtype=np.float32,
            )
        self.observation_space = spaces.Dict(observation_spaces)
        self.action_space = spaces.Box(-1, 1, shape=(4,), dtype=np.float32)

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        observation = {}
        for key, space in self.observation_space.spaces.items():
            observation[key] = np.zeros(space.shape, dtype=np.float32)
        return observation, {}

    def step(self, action):
        raise RuntimeError("DemoSpaceEnv is only for BC setup, not for collecting rollouts.")
