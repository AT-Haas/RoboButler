#gymnasium_wrapper.py
import numpy as np
import gymnasium as gym
from gymnasium import spaces


class RobosuiteGymnasiumAdapter(gym.Env):
    """
    ADAPTER LAYER:
    Converts raw Robosuite to standard Gymnasium API.
    """
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 20}

    def __init__(self, env, keys=None):
        self.env = env

        if keys is None:
            keys = ['robot0_proprio-state', 'object-state', 'robot0_eef_pos']
        self.keys = keys

        # Build Observation Space
        env_obs_spec = env.observation_spec()
        space_dict = {}

        for key in self.keys:
            if key in env_obs_spec:
                flat_dim = np.prod(env_obs_spec[key].shape)
                space_dict[key] = spaces.Box(
                    low=-np.inf, high=np.inf, shape=(flat_dim,), dtype=np.float32
                )

        self.observation_space = spaces.Dict(space_dict)

        # Action Space
        low, high = env.action_spec
        self.action_space = spaces.Box(low=low, high=high, dtype=np.float32)

    def reset(self, seed=None, options=None):
        obs = self.env.reset()
        return self._filter_obs(obs), {}

    def step(self, action):
        obs, reward, done, info = self.env.step(action)
        return self._filter_obs(obs), reward, done, False, info

    def render(self):
        return self.env.render()

    def close(self):
        self.env.close()

    def _filter_obs(self, obs_dict):
        """Only return the keys we declared in __init__"""
        return {
            key: obs_dict[key].astype(np.float32)
            for key in self.keys if key in obs_dict
        }


class RelativePositionWrapper(gym.ObservationWrapper):
    """
    FEATURE LAYER:
    Adds 'relative_pos' (Can - Gripper) to observation.
    """

    def __init__(self, env):
        super().__init__(env)

        original_space = self.observation_space
        new_spaces = original_space.spaces.copy()
        new_spaces['relative_pos'] = spaces.Box(
            low=-np.inf, high=np.inf, shape=(3,), dtype=np.float32
        )

        self.observation_space = spaces.Dict(new_spaces)

    def observation(self, obs):
        eef_pos = obs.get('robot0_eef_pos')
        can_pos = obs.get('Can_pos')

        rel_pos = can_pos - eef_pos
        obs['relative_pos'] = rel_pos.astype(np.float32)

        return obs


class ActionTo4DoFWrapper(gym.Wrapper):
    """
    SIMPLIFICATION LAYER:
    Converts 7-DoF robotic actions (dx, dy, dz, roll, pitch, yaw, gripper)
    to 4-DoF (dx, dy, dz, gripper) by fixing rotation to zero.
    """

    def __init__(self, env):
        super().__init__(env)

        # Restrict action space to 4-DoF
        low = env.action_space.low[:4]
        high = env.action_space.high[:4]
        self.action_space = spaces.Box(low=low, high=high, dtype=np.float32)

    def reset(self, seed=None, options=None):
        return self.env.reset(seed=seed, options=options)

    def step(self, action):
        # Convert 4-DoF action to 7-DoF by adding zero rotation
        dx, dy, dz, gripper = action
        full_action = np.concatenate([[dx, dy, dz], [0, 0, 0], [gripper]])

        # Pass through to base environment
        return self.env.step(full_action)