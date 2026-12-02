import argparse
from contextlib import redirect_stderr
from io import StringIO
import json
import logging
import os
import zipfile
from pathlib import Path

import numpy as np

os.environ["MUJOCO_GL"] = "glfw"

# Stable-Baselines3 probes optional legacy Gym and otherwise prints its
# deprecation banner although this project uses Gymnasium.
with redirect_stderr(StringIO()):
    try:
        __import__("gym")
    except ImportError:
        pass

from stable_baselines3 import PPO, SAC
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from robobutler._paths import PROJECT_ROOT
from robobutler.evaluation.gif_recorder_callback import GifRecorderCallback
from robobutler.env.panda_env_builder import PandaEnvBuilder

# robosuite may read the rendering backend before MUJOCO_GL takes effect.
try:
    from robosuite.utils import binding_utils

    binding_utils._MUJOCO_GL = "glfw"
except ImportError:
    pass


DEFAULT_MODEL_PATH = PROJECT_ROOT / "pretrained" / "bc_sac_seed3" / "model.zip"
DEFAULT_NORMALIZATION_PATH = PROJECT_ROOT / "pretrained" / "bc_sac_seed3" / "vec_normalize.pkl"


def parse_args():
    parser = argparse.ArgumentParser(
        description="Evaluate a trained robosuite PickPlace agent."
    )
    parser.add_argument(
        "--use-single-object",
        "--use_single_object",
        dest="use_single_object",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Use only the can instead of all four PickPlace objects.",
    )
    parser.add_argument(
        "--render",
        action="store_true",
        help="Open the interactive viewer during evaluation.",
    )
    parser.add_argument(
        "--generate-gif",
        "--generate_gif",
        dest="generate_gif",
        action="store_true",
        help="Save the first evaluation episode as a GIF.",
    )
    parser.add_argument(
        "--model-path",
        "--model_path",
        dest="model_path",
        type=Path,
        default=DEFAULT_MODEL_PATH,
        help="Path to an SAC or PPO model archive.",
    )
    parser.add_argument(
        "--normalization-path",
        "--normalization_path",
        dest="normalization_path",
        type=Path,
        default=DEFAULT_NORMALIZATION_PATH,
        help="Path to the VecNormalize statistics paired with the model.",
    )
    parser.add_argument(
        "--num-episodes",
        type=int,
        default=100,
        help="Number of evaluation episodes (default: 100).",
    )
    parser.add_argument(
        "--seed",
        type=int,
        default=900_000,
        help="Seed of the first episode (default: 900000, the first held-out start).",
    )
    parser.add_argument(
        "--stochastic",
        action="store_true",
        help="Sample actions instead of using deterministic policy output.",
    )
    parser.add_argument(
        "--metrics-path",
        type=Path,
        default=Path("out/evaluation_metrics.json"),
        help="Where to save the JSON evaluation summary.",
    )

    args = parser.parse_args()
    if args.num_episodes < 1:
        parser.error("--num-episodes must be at least 1")
    if args.render and args.generate_gif:
        parser.error("--render and --generate-gif cannot be used together")
    return args


def load_model_auto(model_path, env=None):
    try:
        with zipfile.ZipFile(model_path, "r") as archive:
            if "data" not in archive.namelist():
                raise ValueError(f"{model_path} is not a valid Stable-Baselines3 model")
            with archive.open("data") as model_metadata:
                data = json.loads(model_metadata.read().decode("utf-8"))
    except (OSError, ValueError, zipfile.BadZipFile) as error:
        raise ValueError(f"Could not inspect model file: {error}") from error

    if "tau" in data and "ent_coef" in data:
        logging.info("Detected algorithm: SAC")
        # Pipeline models store their demonstration replay buffer, including an
        # absolute demo path. Evaluation needs no buffer, so let SB3 build the
        # default one with a single slot.
        return SAC.load(
            model_path,
            env=env,
            buffer_size=1,
            custom_objects={"replay_buffer_class": None, "replay_buffer_kwargs": {}},
        )
    if "clip_range" in data and "n_epochs" in data:
        logging.info("Detected algorithm: PPO")
        return PPO.load(model_path, env=env)

    raise ValueError("Could not identify the model as SAC or PPO")


def evaluate(args):
    if not args.model_path.exists():
        raise FileNotFoundError(f"Model not found: {args.model_path}")
    if not args.normalization_path.exists():
        raise FileNotFoundError(
            f"Normalization statistics not found: {args.normalization_path}"
        )

    env_builder = PandaEnvBuilder(
        rank=0,
        log_dir=None,
        use_single_object=args.use_single_object,
        is_training_env=False,
        generate_gif=args.generate_gif,
        render=args.render,
        seed=args.seed,
    )
    env = DummyVecEnv([env_builder])
    env = VecNormalize.load(str(args.normalization_path), env)
    env.training = False
    # Report rewards in the original environment scale.
    env.norm_reward = False

    model = load_model_auto(str(args.model_path), env=env)
    # Loading reseeds the environment with the model's training seed.
    env.seed(args.seed)
    gif_recorder = GifRecorderCallback() if args.generate_gif else None
    if gif_recorder is not None:
        gif_recorder.eval_env = env
        gif_recorder.model = model

    episode_returns = []
    episode_successes = []
    current_return = 0.0
    current_success = False
    completed_episodes = 0
    obs = env.reset()

    try:
        while completed_episodes < args.num_episodes:
            action, _ = model.predict(obs, deterministic=not args.stochastic)
            obs, reward, done, info = env.step(action)
            current_return += float(reward[0])
            current_success = current_success or bool(info[0].get("success", False))

            if gif_recorder is not None and completed_episodes == 0:
                gif_recorder.on_step()
            elif args.render:
                env.render()

            if not done[0]:
                continue

            episode_returns.append(current_return)
            episode_successes.append(current_success)
            completed_episodes += 1

            if gif_recorder is not None and completed_episodes == 1:
                gif_recorder.save_gif(filename_prefix="pickplace_can_eval")

            logging.info(
                "Episode %d/%d: return=%.2f, success=%s",
                completed_episodes,
                args.num_episodes,
                current_return,
                current_success,
            )
            current_return = 0.0
            current_success = False
    finally:
        env.close()

    summary = {
        "model_path": str(args.model_path),
        "normalization_path": str(args.normalization_path),
        "seed": args.seed,
        "deterministic": not args.stochastic,
        "num_episodes": args.num_episodes,
        "success_count": int(sum(episode_successes)),
        "success_rate": float(np.mean(episode_successes)),
        "mean_return": float(np.mean(episode_returns)),
        "std_return": float(np.std(episode_returns)),
        "episode_returns": episode_returns,
        "episode_successes": episode_successes,
    }

    args.metrics_path.parent.mkdir(parents=True, exist_ok=True)
    with args.metrics_path.open("w", encoding="utf-8") as metrics_file:
        json.dump(summary, metrics_file, indent=2)

    logging.info("=== Evaluation summary ===")
    logging.info(
        "Success rate: %.1f%% (%d/%d)",
        100.0 * summary["success_rate"],
        summary["success_count"],
        summary["num_episodes"],
    )
    logging.info(
        "Return: %.2f +/- %.2f",
        summary["mean_return"],
        summary["std_return"],
    )
    logging.info("Saved metrics to %s", args.metrics_path)
    return summary


def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )
    try:
        evaluate(parse_args())
    except (FileNotFoundError, ValueError) as error:
        logging.error("%s", error)
        raise SystemExit(1) from error


if __name__ == "__main__":
    main()
