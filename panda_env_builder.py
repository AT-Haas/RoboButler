from contextlib import contextmanager
import sys
import os
import logging

os.environ["MUJOCO_GL"] = "glfw"

import gymnasium as gym
import robosuite as suite
from robosuite import load_composite_controller_config
from stable_baselines3.common.monitor import Monitor
from gymnasium.wrappers import TimeLimit

from gymnasium_wrapper import (
    RelativePositionWrapper,
    RobosuiteGymnasiumAdapter,
    ActionTo4DoFWrapper
)

MAX_EPISODE_LENGTH = 200


class PandaEnvBuilder:
    def __init__(self, rank: int, log_dir: str | None, use_single_object: bool, is_training_env: bool, generate_gif: bool = False):
        """
        Creates panda environment builder with wrappers.
        Args:
            rank: index of environment
            log_dir: directory to save logs
            use_single_object: If True, only spawn can (no bread/cereal/milk)
            is_training_env: If True, training env (no renderer)
            generate_gif: If True, generate gif (only available for evaluation env)
        """
        self.rank = rank
        self.log_dir = log_dir
        self.use_single_object = use_single_object
        self.is_training_env = is_training_env
        self.generate_gif = generate_gif

    def __call__(self):
        # --- FIX: Configure logging for the child process ---
        # When using SubprocVecEnv, this code runs in a separate process that
        # does not inherit the logging config from train.py. We must set it again.
        if self.rank == 0:
            logging.basicConfig(
                level=logging.INFO,
                format='%(asctime)s - %(levelname)s - %(message)s',
                datefmt='%Y-%m-%d %H:%M:%S',
                force=True  # Force reconfiguration in this process
            )
        # ---------------------------------------------------

        # This is the exact code from your previous _init function
        with suppress_all_output():
            controller_config = load_composite_controller_config(
                controller="BASIC",
                robot="Panda"
            )

            has_renderer = not self.is_training_env and not self.generate_gif  # only use live renderer when it is an evaluation run and no GIF should be generated
            has_offscreen_renderer = not self.is_training_env and self.generate_gif  # only use offscreen_renderer if it is an evaluation run and a GIF should be created
            ignore_done = self.is_training_env
            env_raw = suite.make(
                env_name="PickPlace",
                robots="Panda",
                has_renderer=has_renderer,
                has_offscreen_renderer=has_offscreen_renderer,
                use_camera_obs=False,
                control_freq=20,
                horizon=MAX_EPISODE_LENGTH + 1,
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

        env = QuietResetWrapper(env)
        env = RelativePositionWrapper(env)
        env = ActionTo4DoFWrapper(env)
        env = TimeLimit(env, max_episode_steps=MAX_EPISODE_LENGTH)
        if self.log_dir is not None:
            env = Monitor(env, filename=f"{self.log_dir}/env_{self.rank}")

        return env

class QuietResetWrapper(gym.Wrapper):
    def reset(self, **kwargs):
        with suppress_all_output():
            return self.env.reset(**kwargs)


@contextmanager
def suppress_all_output():
    """
    To avoid annoying logs from robosuite controller like during reset():
        [robosuite WARNING] The config has defined for the controller "left", but the robot does not have this component. Skipping, but make sure this is intended.Removing the controller config for left from self.part_controller_config. (robot.py:151)
    To silence annoying Redirects system-level stdout (FD 1) and stderr (FD 2) to os.devnull.
    This silences C-libraries, MuJoCo, and Python Logging.
    """
    # Open the null device (platform agnostic)
    with open(os.devnull, 'w') as fnull:
        # Save the original file descriptors
        try:
            # Get the file descriptors for stdout and stderr
            stdout_fd = sys.stdout.fileno()
            stderr_fd = sys.stderr.fileno()

            # Duplicate the original FDs so we can restore them later
            saved_stdout_fd = os.dup(stdout_fd)
            saved_stderr_fd = os.dup(stderr_fd)

            try:
                # Redirect stdout and stderr to the null device
                os.dup2(fnull.fileno(), stdout_fd)
                os.dup2(fnull.fileno(), stderr_fd)
                yield
            finally:
                # Restore the original file descriptors
                os.dup2(saved_stdout_fd, stdout_fd)
                os.dup2(saved_stderr_fd, stderr_fd)

                # Close the duplicates
                os.close(saved_stdout_fd)
                os.close(saved_stderr_fd)
        except Exception:
            # Fallback for environments where access to FDs is restricted
            # (e.g., some IDE consoles or Jupyter Notebooks)
            yield