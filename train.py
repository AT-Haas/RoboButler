#train.py
import os
os.environ["MUJOCO_GL"] = "glfw"

from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
from panda_env_builder import PandaEnvBuilder


def main():
    os.system('cls' if os.name == 'nt' else 'clear')
    print("=== Training for Robosuite PickPlace ===\n")

    USE_SINGLE_OBJECT = True
    MODEL_TYPE = "SAC"
    LOG_DIR = "out/training_logs/"
    os.makedirs(LOG_DIR, exist_ok=True)

    # Training configuration
    num_envs = 3
    env_fns = [
        PandaEnvBuilder(rank=i, log_dir=LOG_DIR, use_single_object=USE_SINGLE_OBJECT, is_training_env=True)
        for i in range(num_envs)
    ]
    vec_env = SubprocVecEnv(env_fns)
    vec_env = VecNormalize(vec_env, norm_obs=True, norm_reward=True, clip_obs=10.)

    # Creating SAC model with MultiInputPolicy to enable vision easier later
    if MODEL_TYPE == "SAC":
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
    elif MODEL_TYPE == "PPO":
        model = PPO(
            "MultiInputPolicy",
            vec_env,
            verbose=1,
            n_steps=2048,
            batch_size=128,
            n_epochs=10,
            learning_rate=3e-4,
            clip_range=0.2,
            ent_coef=0.01,
            gamma=0.99,
            gae_lambda=0.95,
            tensorboard_log="out/panda_tensorboard/"
        )
    else:
        model = None
        print(f"Unknown MODEL_TYPE: {MODEL_TYPE}")

    print(f"Starting {MODEL_TYPE} training with {num_envs} environments")
    print(f"Observation Space: {vec_env.observation_space}")
    print(f"Action Space: {vec_env.action_space}\n")

    print("Key Setup:")
    print("4-DoF control (X, Y, Z, Gripper)")
    if USE_SINGLE_OBJECT:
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
    model.save(f"out/{MODEL_TYPE}_panda_pick_place")
    vec_env.save(f"out/{MODEL_TYPE}_vec_normalize.pkl")
    vec_env.close()


if __name__ == "__main__":
    main()