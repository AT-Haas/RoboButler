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

MAX_EPISODE_LENGTH = 200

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
                horizon=MAX_EPISODE_LENGTH + 1,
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
                'robot0_gripper_qpos',
                'Can_pos',
            ]
        )

        env = QuietResetWrapper(env)

        # 2. Feature Engineering
        env = RelativePositionWrapper(env)

        # 3. 4-DoF conversion
        env = ActionTo4DoFWrapper(env)

        # 4. Time limit
        env = TimeLimit(env, max_episode_steps=MAX_EPISODE_LENGTH)

        env = Monitor(env, filename=f"{log_dir}/env_{rank}")

        return env

    return _init


def main():
    os.system('cls' if os.name == 'nt' else 'clear')
    print("=== Training for Robosuite PickPlace ===\n")

    use_single_object = True
    model_type = "SAC"
    log_dir = "out/training_logs/"
    os.makedirs(log_dir, exist_ok=True)

    # Training configuration
    num_envs = 3
    env_fns = [
        make_panda_env(i, log_dir, use_single_object=use_single_object)
        for i in range(num_envs)
    ]
    vec_env = SubprocVecEnv(env_fns)
    vec_env = VecNormalize(vec_env, norm_obs=True, norm_reward=True, clip_obs=10.)

    # Creating SAC model with MultiInputPolicy to enable vision easier later
    if model_type == "SAC":
        model = SAC(
            "MultiInputPolicy",
            vec_env,
            verbose=1,
            learning_rate=3e-4,
            buffer_size=1_000_000,
            batch_size=512,
            ent_coef='auto',  # Auto-tune exploration
            target_entropy=-2.5,
            gamma=0.99,
            tau=0.005,
            train_freq=1,
            gradient_steps=1,
            learning_starts=10_000,
            tensorboard_log="out/panda_tensorboard/"
        )
    elif model_type == "PPO":
        model = PPO(
            "MultiInputPolicy",
            vec_env,
            verbose=1,
            n_steps=512,
            batch_size=256,  # Larger batches stabilize critic
            n_epochs=10,
            ent_coef=0.01,  # Don’t set to zero: promotes exploration
            learning_rate=3e-4,
            gamma=0.99,
            gae_lambda=0.95,
            tensorboard_log="out/panda_tensorboard/"
        )
    else:
        model = None
        print(f"Unknown model_type: {model_type}")

    print(f"Starting {model_type} training with {num_envs} environments")
    print(f"Observation Space: {vec_env.observation_space}")
    print(f"Action Space: {vec_env.action_space}\n")

    print("Key Setup:")
    print("4-DoF control (X, Y, Z, Gripper)")
    if use_single_object:
        print("Only can object")
    else:
        print(f"All four objects")

    total_timesteps = 2_000_000

    try:
        model.learn(total_timesteps=total_timesteps, log_interval=4)
    except KeyboardInterrupt:
        print("\nTraining interrupted. Saving model...")

    print("\nTraining complete!")
    os.makedirs("out", exist_ok=True)
    model.save(f"out/{model_type}_panda_pick_place")
    vec_env.save(f"out/{model_type}_vec_normalize.pkl")
    vec_env.close()


if __name__ == "__main__":
    main()