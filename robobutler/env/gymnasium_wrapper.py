import numpy as np
import gymnasium as gym
from gymnasium import spaces
import logging


class RobosuiteGymnasiumAdapter(gym.Env):
    """
    ADAPTER LAYER:
    Converts raw Robosuite to standard Gymnasium API.
    """
    metadata = {"render_modes": ["human", "rgb_array"], "render_fps": 20}

    def __init__(self, env, keys=None):
        self.env = env

        self.keys = keys

        # Build Observation Space
        env_obs_spec = env.observation_spec()
        space_dict = {}

        for key in self.keys:
            if key in env_obs_spec:
                flat_dim = np.prod(env_obs_spec[key].shape)
                space_dict[key] = spaces.Box(
                    low=-np.inf,
                    high=np.inf,
                    shape=(flat_dim,),
                    dtype=np.float32,
                )

        self.observation_space = spaces.Dict(space_dict)

        # Action Space
        low, high = env.action_spec
        self.action_space = spaces.Box(
            low=np.asarray(low, dtype=np.float32),
            high=np.asarray(high, dtype=np.float32),
            dtype=np.float32,
        )

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if seed is not None:
            # robosuite 1.5 does not consistently expose a Gym-style seed API.
            # Each environment runs in its own process, so seeding NumPy here
            # makes its placement sampling reproducible.
            np.random.seed(seed)
            seed_method = getattr(self.env, "seed", None)
            if callable(seed_method):
                seed_method(seed)
        obs = self.env.reset()
        return self._filter_obs(obs), {}

    def step(self, action):
        obs, reward, done, info = self.env.step(action)
        info = dict(info)
        if hasattr(self.env, "_check_success"):
            info.setdefault("success", bool(self.env._check_success()))
        return self._filter_obs(obs), reward, done, False, info

    def render(self):
        return self.env.render()

    def close(self):
        self.env.close()

    def _filter_obs(self, obs_dict):
        """Only return the keys we declared in __init__"""
        return {
            key: obs_dict[key].astype(np.float32).reshape(-1)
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

        # 2. Bin Goals (Gated)
        new_spaces["can_to_bin"] = spaces.Box(
            low=-np.inf, high=np.inf, shape=(3,), dtype=np.float32
        )
        new_spaces["can_to_bin_scalar_distance"] = spaces.Box(
            low=-np.inf, high=np.inf, shape=(1,), dtype=np.float32
        )
        self.cached_bin_pos = None

        # 3. Obstacle relative features
        for obj in ["Can"]:
            if f"{obj}_pos" in original_space.spaces:
                new_spaces[f"eef_to_{obj}"] = spaces.Box(
                    low=-np.inf, high=np.inf, shape=(3,), dtype=np.float32
                )
                new_spaces[f"eef_to_{obj}_scalar_distance"] = spaces.Box(
                    low=-np.inf, high=np.inf, shape=(1,), dtype=np.float32
                )

        self.observation_space = spaces.Dict(new_spaces)

    def reset(self, **kwargs):
        # Avoid reusing a goal location if later experiments randomize bins.
        self.cached_bin_pos = None
        return super().reset(**kwargs)

    def _get_bin_pos(self):
        if self.cached_bin_pos is not None:
            return self.cached_bin_pos

        # 1. Unwrap to the bottom
        root_env = self.env
        while hasattr(root_env, 'env'):
            root_env = root_env.env

        # 2. Strategy A: Check high-level attributes (Standard Robosuite)
        if hasattr(root_env, 'target_bin_placements') and hasattr(root_env, 'object_to_id'):
            try:
                can_id = root_env.object_to_id.get('can')  # usually ID 3
                if can_id is not None:
                    # Robosuite stores placements as an array or dict
                    pos = root_env.target_bin_placements[can_id]
                    # Ensure it's not the default [0,0,0] if initialized empty
                    if np.linalg.norm(pos) < 0.1:
                        logging.warning("Bin location seems odd: bin_pos = %s", pos)
                    self.cached_bin_pos = pos
                    logging.debug("Bin location found in root_env: %s", pos)
                    return pos
            except Exception:
                # Fallthrough to Strategy B
                pass

        # 3. Strategy B: Physics Inspection (Ground Truth)
        # We ask the MuJoCo simulation directly: "Where is the body named 'bin3'?"
        # 'bin3' is the hardcoded name for the Can's target bin in Robosuite PickPlace.
        if hasattr(root_env, 'sim'):
            try:
                # Find body ID for "bin3"
                bin_body_id = root_env.sim.model.body_name2id("bin3")
                pos = root_env.sim.data.body_xpos[bin_body_id]
                self.cached_bin_pos = np.array(pos)
                logging.debug("Bin location found in MuJoCo simulation model: %s", pos)
                return self.cached_bin_pos
            except Exception:
                pass

        # 4. Fallback (Approximation based on Robosuite Defaults)
        # Only reached if everything else fails.
        default_can_bin = np.array([0.15, 0.23, 0.8], dtype=np.float32)

        # DEBUG: Print what we actually found so we can fix the code if needed
        # logging.debug(f"Root env type: {type(root_env)}")
        # logging.debug(f"Root env attributes: {dir(root_env)}")

        logging.warning("Could not find dynamic bin pos. Using default: %s", default_can_bin)
        self.cached_bin_pos = default_can_bin
        return default_can_bin

    def observation(self, obs):
        eef_pos = obs.get('robot0_eef_pos')
        can_pos = obs.get('Can_pos')
        bin_pos = self._get_bin_pos().astype(np.float32)

        can_to_bin = (bin_pos - can_pos).astype(np.float32)
        obs["can_to_bin"] = can_to_bin
        obs["can_to_bin_scalar_distance"] = np.array(
            [np.linalg.norm(can_to_bin)], dtype=np.float32
        )

        # 3. Obstacles
        for obj in ["Can"]:
            key = f"{obj}_pos"
            if key in obs:
                eef_to_obj = (obs[key] - eef_pos).astype(np.float32)
                obs[f"eef_to_{obj}"] = eef_to_obj
                obs[f"eef_to_{obj}_scalar_distance"] = np.array(
                    [np.linalg.norm(eef_to_obj)], dtype=np.float32
                )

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
        low = np.concatenate((env.action_space.low[:3], env.action_space.low[-1:]))
        high = np.concatenate((env.action_space.high[:3], env.action_space.high[-1:]))
        self.action_space = spaces.Box(low=low, high=high, dtype=np.float32)

    def reset(self, seed=None, options=None):
        return self.env.reset(seed=seed, options=options)

    def step(self, action):
        # Convert 4-DoF action to 7-DoF by adding zero rotation
        action = np.asarray(action, dtype=np.float32)
        translation = action[:3]
        gripper = action[3:4]
        full_action = np.concatenate(
            (translation, np.zeros(3, dtype=np.float32), gripper)
        )

        # Pass through to base environment
        return self.env.step(full_action)
