import argparse
import json
import os
import zipfile
import logging

os.environ["MUJOCO_GL"] = "glfw"  # Set environment variable (seemingly ignored)

from stable_baselines3 import SAC, PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

# Monkey patch robosuite since MUJOCO_GL not set correctly
try:
    from robosuite.utils import binding_utils
    # logging.debug(f"DEBUG: Overwriting binding_utils._MUJOCO_GL (was {getattr(binding_utils, '_MUJOCO_GL', 'unknown')}) to 'glfw'")
    binding_utils._MUJOCO_GL = "glfw"
except ImportError:
    pass

from gif_recorder_callback import GifRecorderCallback
from panda_env_builder import PandaEnvBuilder


def load_model_auto(model_path, env=None):
    # 1. Open the zip file to inspect metadata
    try:
        with zipfile.ZipFile(model_path, "r") as archive:
            # "data" is the standard internal file name for SB3 parameters
            if "data" not in archive.namelist():
                logging.error(f"Could not find 'data' in {model_path}. Is this a valid SB3 model?")
                return None

            # 2. Read and decode the JSON data
            with archive.open("data") as f:
                data = json.loads(f.read().decode("utf-8"))
    except Exception as e:
        logging.error(f"Error inspecting model file: {e}")
        return None

    # 3. Infer algorithm from specific unique keys
    # SAC has 'tau', 'ent_coef', 'target_entropy'
    # PPO has 'clip_range', 'n_epochs', 'gae_lambda'

    if "tau" in data and "ent_coef" in data:
        logging.info(f"Detected algorithm: SAC")
        return SAC.load(model_path, env=env)

    elif "clip_range" in data and "n_epochs" in data:
        logging.info(f"Detected algorithm: PPO")
        return PPO.load(model_path, env=env)

    else:
        logging.error("Could not automatically identify algorithm (SAC or PPO).")
        logging.error(f"Keys found: {list(data.keys())[:5]} ...")
        return None

def main():
    # Setup logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )

    logging.info("=== Model Evaluation ===")

    # Argument Parsing Logic
    parser = argparse.ArgumentParser(description="Train a generic PickPlace agent.")
    parser.add_argument(
        "--use_single_object",
        type=bool,
        default=True,
        help="Whether or not to use a single object (can) in the environment. Otherwise uses all 4 objects. Defaults to True."
    )
    parser.add_argument(
        "--generate_gif",
        type=bool,
        default=False,
        help="Whether or not a GIF should be created. Otherwise there is a live rendering. Defaults to False."
    )
    parser.add_argument(
        "--model_path",
        type=str,
        default=f"./out/models/SAC_panda_pick_place.zip",
        help="Path to the used model. Has to match the model_type."
    )
    parser.add_argument(
        "--normalization_path",
        type=str,
        default=f"./out/models/SAC_vec_normalize.pkl",
        help="Path to the normalization.pkl. Has to match the model_path (same training run)."
    )
    args = parser.parse_args()

    USE_SINGLE_OBJECT = args.use_single_object
    GENERATE_GIF = args.generate_gif
    MODEL_PATH = args.model_path
    NORM_PATH = args.normalization_path

    logging.info(f"Configuration:")
    logging.info(f"  Mode: {'GIF Generation' if GENERATE_GIF else 'Live Viewer'}")
    logging.info(f"  Model: {MODEL_PATH}")

    env_builder = PandaEnvBuilder(
        rank=0,
        log_dir=None,
        use_single_object=USE_SINGLE_OBJECT,
        is_training_env=False,
        generate_gif=GENERATE_GIF
    )

    env = DummyVecEnv([env_builder])

    if os.path.exists(NORM_PATH):
        logging.info("Loading normalization statistics...")
        env = VecNormalize.load(NORM_PATH, env)
        env.training = False
        env.norm_reward = True
        logging.info("Normalization loaded")
    else:
        logging.warning("No normalization stats found!")

    if not os.path.exists(MODEL_PATH):
        logging.error(f"Model not found at {MODEL_PATH}")
        return

    logging.info(f"Loading model...")
    model = load_model_auto(model_path=MODEL_PATH, env=env)
    logging.info("Model loaded")

    gif_callback = None
    if GENERATE_GIF:
        gif_callback = GifRecorderCallback()
        gif_callback.eval_env = env
        gif_callback.model = model

    logging.info("Starting evaluation...")
    logging.info("Press Ctrl+C to stop")
    logging.info("-" * 50)

    obs = env.reset()
    episode_num = 1
    total_reward = 0
    step_count = 0

    try:
        while True:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, done, info = env.step(action)
            total_reward += reward[0]
            step_count += 1

            if GENERATE_GIF:
                # Calls BaseCallback.on_step() -> _on_step()
                gif_callback.on_step()
            else:
                env.render()

            if done[0]:
                logging.info(f"Episode {episode_num} finished:")
                logging.info(f"  Steps: {step_count}")
                logging.info(f"  Total reward: {total_reward:.2f}")

                if 'success' in info[0]:
                    success = info[0]['success']
                    logging.info(f"  Success: {success}")

                if GENERATE_GIF:
                    gif_callback.save_gif(filename_prefix="pickplace_can_eval")

                logging.info("-" * 50)

                episode_num += 1
                total_reward = 0
                step_count = 0

                if GENERATE_GIF and episode_num > 1:
                    logging.info("GIF limit reached (1 episode). Exiting.")
                    break

    except KeyboardInterrupt:
        logging.info("\nEvaluation stopped by user.")
        if GENERATE_GIF:
            gif_callback.save_gif(filename_prefix="interrupted_run")
        env.close()


if __name__ == "__main__":
    main()