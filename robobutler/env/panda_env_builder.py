import os
import logging

os.environ["MUJOCO_GL"] = "glfw"

# robosuite reports missing optional packages for unrelated robot families at
# import time. Suppress only those import-time notices; runtime warnings remain
# enabled and visible.
ROBOSUITE_LOGGER = logging.getLogger("robosuite_logs")
ROBOSUITE_LOGGER.disabled = True
try:
    import robosuite as suite
    from robosuite import load_composite_controller_config
finally:
    ROBOSUITE_LOGGER.disabled = False

from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.utils import set_random_seed
from gymnasium.wrappers import TimeLimit

from robobutler.env.gymnasium_wrapper import (
    RelativePositionWrapper,
    RobosuiteGymnasiumAdapter,
    ActionTo4DoFWrapper
)

MAX_EPISODE_LENGTH = 200

# robosuite installs its own console handler. Prevent its records from also
# propagating to the root handler configured by the training process.
ROBOSUITE_LOGGER.propagate = False


class PandaEnvBuilder:
    def __init__(
        self,
        rank: int,
        log_dir: str | None,
        use_single_object: bool,
        is_training_env: bool,
        generate_gif: bool = False,
        render: bool = False,
        seed: int | None = None,
        append_monitor: bool = False,
        max_episode_steps: int = MAX_EPISODE_LENGTH,
    ):
        """
        Creates panda environment builder with wrappers.
        Args:
            rank: index of environment
            log_dir: directory to save logs
            use_single_object: If True, only spawn can (no bread/cereal/milk)
            is_training_env: If True, training env (no renderer)
            generate_gif: If True, generate gif (only available for evaluation env)
            render: If True, open the interactive viewer during evaluation
            seed: Seed for this environment process
            append_monitor: Append rather than replace an existing monitor log
            max_episode_steps: Gymnasium time limit (default matches RL training)
        """
        self.rank = rank
        self.log_dir = log_dir
        self.use_single_object = use_single_object
        self.is_training_env = is_training_env
        self.generate_gif = generate_gif
        self.render = render
        self.seed = seed
        self.append_monitor = append_monitor
        if max_episode_steps < 1:
            raise ValueError("max_episode_steps must be positive")
        self.max_episode_steps = max_episode_steps

    def __setstate__(self, state):
        """Load builders pickled before append_monitor was introduced."""
        self.__dict__.update(state)
        if "append_monitor" not in state:
            self.append_monitor = False
        if "max_episode_steps" not in state:
            self.max_episode_steps = MAX_EPISODE_LENGTH

    def __call__(self):
        if self.seed is not None:
            set_random_seed(self.seed)

        # SubprocVecEnv uses spawned child processes on Windows, so configure
        # application logging in the first worker as well.
        if self.rank == 0:
            logging.basicConfig(
                level=logging.INFO,
                format='%(asctime)s - %(levelname)s - %(message)s',
                datefmt='%Y-%m-%d %H:%M:%S',
            )

        # Use the Panda-specific BASIC config. The generic BASIC config also
        # contains controllers for a left arm, torso, head, base, and legs,
        # which causes robosuite to warn on every controller reload.
        controller_config = load_composite_controller_config(robot="Panda")

        has_renderer = not self.is_training_env and self.render and not self.generate_gif
        has_offscreen_renderer = not self.is_training_env and self.generate_gif
        ignore_done = self.is_training_env
        env_raw = suite.make(
            env_name="PickPlace",
            robots="Panda",
            has_renderer=has_renderer,
            has_offscreen_renderer=has_offscreen_renderer,
            use_camera_obs=False,
            control_freq=20,
            horizon=self.max_episode_steps + 1,
            ignore_done=ignore_done,
            reward_shaping=True,
            controller_configs=controller_config,
            object_type="can",
            single_object_mode=2 if self.use_single_object else 0,
        )

        # Debug print (only first env)
        if self.rank == 0:
            logging.info("=== AVAILABLE OBSERVATION KEYS ===")
            obs = env_raw.reset()
            for key in sorted(obs.keys()):
                logging.info(f"  {key}: shape={obs[key].shape}")
            logging.info("=" * 40)

        # Wrappers
        env = RobosuiteGymnasiumAdapter(
            env_raw,
            keys=['robot0_eef_pos', 'robot0_gripper_qpos', 'Can_pos', ]
        )

        env = RelativePositionWrapper(env)
        env = ActionTo4DoFWrapper(env)
        env = TimeLimit(env, max_episode_steps=self.max_episode_steps)
        if self.log_dir is not None:
            env = Monitor(
                env,
                filename=f"{self.log_dir}/env_{self.rank}",
                override_existing=not getattr(self, "append_monitor", False),
            )

        return env
