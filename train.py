import argparse
from contextlib import redirect_stderr
from io import StringIO
import json
import logging
import os
from pathlib import Path

os.environ["MUJOCO_GL"] = "glfw"

# Stable-Baselines3 probes the optional legacy Gym package during import. Gym
# prints a deprecation banner even though this project exclusively uses
# Gymnasium, so import that optional package once without the irrelevant banner.
with redirect_stderr(StringIO()):
    try:
        __import__("gym")
    except ImportError:
        pass

from stable_baselines3 import PPO, SAC
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

from panda_env_builder import PandaEnvBuilder


def parse_args():
    parser = argparse.ArgumentParser(description="Train a robosuite PickPlace agent.")
    parser.add_argument(
        "--model-type",
        "--model_type",
        dest="model_type",
        type=str.upper,
        choices=("SAC", "PPO"),
        default="SAC",
        help="RL algorithm to train (default: SAC).",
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
        "--start-seed",
        type=int,
        default=0,
        help="First random seed to train (default: 0).",
    )
    parser.add_argument(
        "--num-seeds",
        type=int,
        default=1,
        help="Number of consecutive seeds to train, starting at --start-seed (default: 1).",
    )
    parser.add_argument(
        "--total-timesteps",
        type=int,
        default=2_000_000,
        help="Training steps per seed (default: 2,000,000).",
    )
    parser.add_argument(
        "--num-envs",
        type=int,
        default=2,
        help="Number of parallel environments (default: 2).",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("out/runs"),
        help="Directory for models, normalization statistics, logs, and configs.",
    )

    args = parser.parse_args()
    if args.num_seeds < 1:
        parser.error("--num-seeds must be at least 1")
    if args.total_timesteps < 1:
        parser.error("--total-timesteps must be at least 1")
    if args.num_envs < 1:
        parser.error("--num-envs must be at least 1")
    return args


def build_model(model_type, vec_env, tensorboard_log, seed):
    common_kwargs = {
        "policy": "MultiInputPolicy",
        "env": vec_env,
        "verbose": 1,
        "learning_rate": 3e-4,
        "gamma": 0.99,
        "tensorboard_log": str(tensorboard_log),
        "seed": seed,
    }

    if model_type == "SAC":
        return SAC(
            **common_kwargs,
            buffer_size=1_000_000,
            batch_size=512,
            ent_coef="auto",
            target_entropy=-2.5,
            tau=0.005,
            train_freq=1,
            gradient_steps=1,
            learning_starts=10_000,
        )

    return PPO(
        **common_kwargs,
        n_steps=2048,
        batch_size=128,
        n_epochs=10,
        clip_range=0.2,
        ent_coef=0.01,
        gae_lambda=0.95,
    )


def train_seed(args, seed):
    run_name = f"{args.model_type.lower()}_seed_{seed}"
    run_dir = args.output_dir / run_name
    monitor_dir = run_dir / "monitor"
    tensorboard_dir = run_dir / "tensorboard"
    monitor_dir.mkdir(parents=True, exist_ok=True)
    tensorboard_dir.mkdir(parents=True, exist_ok=True)

    config = {
        "model_type": args.model_type,
        "seed": seed,
        "num_envs": args.num_envs,
        "total_timesteps": args.total_timesteps,
        "use_single_object": args.use_single_object,
    }
    with (run_dir / "config.json").open("w", encoding="utf-8") as config_file:
        json.dump(config, config_file, indent=2)

    set_random_seed(seed)
    env_fns = [
        PandaEnvBuilder(
            rank=rank,
            log_dir=str(monitor_dir),
            use_single_object=args.use_single_object,
            is_training_env=True,
            seed=seed + rank,
        )
        for rank in range(args.num_envs)
    ]
    vec_env = SubprocVecEnv(env_fns)
    vec_env = VecNormalize(
        vec_env,
        norm_obs=True,
        norm_reward=True,
        clip_obs=10.0,
    )
    model = build_model(args.model_type, vec_env, tensorboard_dir, seed)

    logging.info("Starting %s with seed %d", args.model_type, seed)
    logging.info("Observation space: %s", vec_env.observation_space)
    logging.info("Action space: %s", vec_env.action_space)

    interrupted = False
    try:
        model.learn(total_timesteps=args.total_timesteps, log_interval=4)
    except KeyboardInterrupt:
        interrupted = True
        logging.info("Training interrupted; saving the current state.")
    finally:
        model.save(str(run_dir / "model"))
        vec_env.save(str(run_dir / "vec_normalize.pkl"))
        vec_env.close()

    logging.info("Saved run to %s", run_dir)
    return not interrupted


def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
    )
    args = parse_args()

    logging.info("=== Training for robosuite PickPlace ===")
    logging.info(
        "Training %d seed(s): %s",
        args.num_seeds,
        ", ".join(str(args.start_seed + i) for i in range(args.num_seeds)),
    )

    for seed_offset in range(args.num_seeds):
        completed = train_seed(args, args.start_seed + seed_offset)
        if not completed:
            break


if __name__ == "__main__":
    main()
