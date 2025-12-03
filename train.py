#train.py
import os

os.environ["MUJOCO_GL"] = "glfw"

import gymnasium as gym
import robosuite as suite
from robosuite import load_composite_controller_config
from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3 import SAC, PPO
from stable_baselines3.common.monitor import Monitor
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
from gymnasium.wrappers import TimeLimit

from silence_robosuite_utils import suppress_all_output
from gymnasium_wrapper import (
    RelativePositionWrapper,
    RobosuiteGymnasiumAdapter,
    ActionTo4DoFWrapper
)

max_episode_length = 200

class QuietResetWrapper(gym.Wrapper):
    def reset(self, **kwargs):
        with suppress_all_output():
            return self.env.reset(**kwargs)


def make_panda_env(rank: int, log_dir: str, use_single_object: bool = True):
    """
    Creates panda environment with Wrappers.
    Args:
        rank: index of environment
        log_dir: directory to save logs
        use_single_object: If True, only spawn can (no bread/cereal/milk)
    """

    def _init():
        with suppress_all_output():
            controller_config = load_composite_controller_config(
                controller="BASIC",
                robot="Panda"
            )

            env_raw = suite.make(
                env_name="PickPlace",
                robots="Panda",
                has_renderer=False,
                has_offscreen_renderer=False,
                use_camera_obs=False,
                control_freq=20,
                horizon=max_episode_length + 1,
                reward_shaping=True,
                controller_configs=controller_config,
                object_type="can",
                single_object_mode=2 if use_single_object else 0,
            )

        # Debug print (only first env)
        if rank == 0:
            print("\n=== AVAILABLE OBSERVATION KEYS ===")
            obs = env_raw.reset()
            for key in sorted(obs.keys()):
                if 'can' in key.lower() or 'robot0_eef' in key or 'gripper' in key:
                    print(f"  {key}: shape={obs[key].shape}")
            print("=" * 40 + "\n")

        # 1. API Adapter + Key Selection
        env = RobosuiteGymnasiumAdapter(
            env_raw,
            keys=[
                'robot0_eef_pos',
                'robot0_eef_vel',
                'robot0_gripper_qpos',
                'Can_pos',
            ]
        )

        env = QuietResetWrapper(env)

        # 2. Feature Engineering
        env = RelativePositionWrapper(env)

        # 3. 4-DoF conversion (must match training!)
        env = ActionTo4DoFWrapper(env)

        # 4. Time limit
        env = TimeLimit(env, max_episode_steps=max_episode_length)

        env = Monitor(env, filename=f"{log_dir}/env_{rank}")

        return env

    return _init


def main():
    os.system('cls' if os.name == 'nt' else 'clear')
    print("=== SAC Training for Robosuite PickPlace ===\n")

    log_dir = "out/training_logs_sac/"
    os.makedirs(log_dir, exist_ok=True)

    # Training configuration
    num_envs = 3
    env_fns = [
        make_panda_env(i, log_dir, use_single_object=True)
        for i in range(num_envs)
    ]
    vec_env = SubprocVecEnv(env_fns)
    vec_env = VecNormalize(vec_env, norm_obs=True, norm_reward=False, clip_obs=10.)

    # Creating SAC model with MultiInputPolicy to enable vision easier later
    model = SAC(
        "MultiInputPolicy",
        vec_env,
        verbose=1,
        learning_rate=3e-4,
        buffer_size=2_000_000,
        batch_size=512,
        ent_coef='auto',  # Auto-tune exploration
        target_entropy=-2.5,  # Force it to wander until it finds the bin
        gamma=0.99,
        tau=0.005,
        train_freq=1,
        gradient_steps=1,
        learning_starts=10_000,
        tensorboard_log="out/sac_panda_tensorboard/"
    )

    """model = PPO(
        "MultiInputPolicy",
        vec_env,
        verbose=1,
        n_steps=2048,  # Collect lots of data
        batch_size=64,  # Small batch is fine for PPO
        n_epochs=10,  # Train on that data
        ent_coef=0.0,  # PPO handles entropy differently
        learning_rate=3e-4,
        tensorboard_log="out/ppo_panda_tensorboard/"
    )"""

    print(f"Starting SAC training with {num_envs} environments")
    print(f"Observation Space: {vec_env.observation_space}")
    print(f"Action Space: {vec_env.action_space}\n")

    print("Key Setup:")
    print("4-DoF control (X, Y, Z, Gripper)")
    print("Only can object")

    total_timesteps = 1_000_000

    try:
        model.learn(total_timesteps=total_timesteps, log_interval=4)
    except KeyboardInterrupt:
        print("\nTraining interrupted. Saving model...")

    print("\nTraining complete!")
    os.makedirs("out", exist_ok=True)
    model.save("out/sac_panda_pick_place")
    vec_env.save("out/vec_normalize.pkl")
    vec_env.close()


if __name__ == "__main__":
    main()