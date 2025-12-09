import argparse
import os
import logging

os.environ["MUJOCO_GL"] = "glfw"

from stable_baselines3.common.vec_env import DummyVecEnv
from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
from panda_env_builder import PandaEnvBuilder


def main():
    # Setup logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )

    logging.info("=== Training for Robosuite PickPlace ===")

    # Argument Parsing Logic
    parser = argparse.ArgumentParser(description="Train a generic PickPlace agent.")
    parser.add_argument(
        "--model_type",
        type=str,
        default="SAC",
        help="The algorithm to use for training (SAC or PPO). Defaults to SAC."
    )
    parser.add_argument(
        "--use_single_object",
        type=bool,
        default=True,
        help="Whether or not to use a single object (can) in the environment. Otherwise uses all 4 objects. Defaults to True."
    )
    args = parser.parse_args()

    MODEL_TYPE = args.model_type.upper()  # Convert input to uppercase to allow 'sac', 'Sac', 'SAC', etc.
    USE_SINGLE_OBJECT = args.use_single_object

    LOG_DIR = "./out/training_logs/"
    os.makedirs(LOG_DIR, exist_ok=True)

    # Training configuration
    num_envs = 2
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
        logging.error(f"Unknown MODEL_TYPE: {MODEL_TYPE}")

    logging.info(f"Starting {MODEL_TYPE} training with {num_envs} environments")
    logging.info(f"Observation Space: {vec_env.observation_space}")
    logging.info(f"Action Space: {vec_env.action_space}")

    logging.info("Key Setup:")
    logging.info("4-DoF control (X, Y, Z, Gripper)")
    if USE_SINGLE_OBJECT:
        logging.info("Only can object")
    else:
        logging.info(f"All four objects")

    total_timesteps = 2_000_000

    try:
        model.learn(total_timesteps=total_timesteps, log_interval=4)
    except KeyboardInterrupt:
        logging.info("Training interrupted. Saving model...")

    logging.info("Training complete!")
    os.makedirs("./out/models", exist_ok=True)
    model.save(f"./out/models/{MODEL_TYPE}_panda_pick_place")
    vec_env.save(f"./out/models/{MODEL_TYPE}_vec_normalize.pkl")
    vec_env.close()


if __name__ == "__main__":
    main()