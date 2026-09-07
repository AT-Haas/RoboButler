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
from seed_utils import (
    ENV_SEED_SCHEME,
    ENV_SEED_STRIDE,
    environment_seed,
    seed_vector_env,
)
from training_checkpoint import (
    TrainingCheckpointCallback,
    create_run_id,
    find_latest_checkpoint,
    save_checkpoint_bundle,
)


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
    parser.add_argument(
        "--checkpoint-freq",
        type=int,
        default=100_000,
        help="Save a resumable checkpoint every N environment steps; 0 disables periodic saves (default: 100,000).",
    )
    parser.add_argument(
        "--keep-checkpoints",
        type=int,
        default=2,
        help="Number of recent checkpoints to retain per run (default: 2).",
    )
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Continue each seed from its newest complete checkpoint.",
    )

    args = parser.parse_args()
    if args.start_seed < 0:
        parser.error("--start-seed must be non-negative")
    if args.num_seeds < 1:
        parser.error("--num-seeds must be at least 1")
    if args.total_timesteps < 1:
        parser.error("--total-timesteps must be at least 1")
    if args.num_envs < 1:
        parser.error("--num-envs must be at least 1")
    if args.num_envs > ENV_SEED_STRIDE:
        parser.error(f"--num-envs must not exceed {ENV_SEED_STRIDE}")
    if args.checkpoint_freq < 0:
        parser.error("--checkpoint-freq must be non-negative")
    if args.keep_checkpoints < 1:
        parser.error("--keep-checkpoints must be at least 1")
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


def _read_json(path):
    with path.open("r", encoding="utf-8") as json_file:
        return json.load(json_file)


def _write_json(path, data):
    with path.open("w", encoding="utf-8") as json_file:
        json.dump(data, json_file, indent=2)


def prepare_run_config(args, seed, run_dir):
    config_path = run_dir / "config.json"
    existing_config = _read_json(config_path) if config_path.is_file() else None

    expected_resume_values = {
        "model_type": args.model_type,
        "seed": seed,
        "num_envs": args.num_envs,
        "environment_seed_scheme": ENV_SEED_SCHEME,
        "environment_seeds": [
            environment_seed(seed, rank) for rank in range(args.num_envs)
        ],
        "use_single_object": args.use_single_object,
    }

    if args.resume and existing_config is not None:
        run_id = existing_config.get("active_run_id")
        if run_id is None:
            raise RuntimeError(
                f"{run_dir} was created before resumable checkpoints were enabled. "
                "It does not contain a complete checkpoint bundle and cannot be "
                "resumed safely."
            )
        for key, expected_value in expected_resume_values.items():
            if existing_config.get(key) != expected_value:
                raise ValueError(
                    f"Cannot resume {run_dir}: {key} is "
                    f"{existing_config.get(key)!r}, requested {expected_value!r}."
                )
        run_config = existing_config
    else:
        if args.resume and (run_dir / "model.zip").exists():
            raise RuntimeError(
                f"{run_dir} contains a model but no resumable checkpoint metadata."
            )
        if not args.resume and existing_config is not None:
            logging.warning(
                "Starting a new run in %s; final artifacts will replace the previous run's files.",
                run_dir,
            )
        run_config = {
            **expected_resume_values,
            "active_run_id": create_run_id(),
        }

    run_config.update(
        {
            "total_timesteps": args.total_timesteps,
            "checkpoint_freq": args.checkpoint_freq,
            "keep_checkpoints": args.keep_checkpoints,
        }
    )
    _write_json(config_path, run_config)
    return run_config


def train_seed(args, seed):
    run_name = f"{args.model_type.lower()}_seed_{seed}"
    run_dir = args.output_dir / run_name
    monitor_dir = run_dir / "monitor"
    tensorboard_dir = run_dir / "tensorboard"
    monitor_dir.mkdir(parents=True, exist_ok=True)
    tensorboard_dir.mkdir(parents=True, exist_ok=True)

    run_config = prepare_run_config(args, seed, run_dir)
    checkpoints_dir = run_dir / "checkpoints"
    latest_checkpoint = None
    if args.resume:
        latest_checkpoint = find_latest_checkpoint(
            checkpoints_dir=checkpoints_dir,
            run_id=run_config["active_run_id"],
            model_type=args.model_type,
        )

    if latest_checkpoint is not None:
        checkpoint_dir, checkpoint_state = latest_checkpoint
        if checkpoint_state["num_timesteps"] >= args.total_timesteps:
            logging.info(
                "%s already reached %d steps; skipping this seed.",
                run_name,
                checkpoint_state["num_timesteps"],
            )
            return True
    else:
        checkpoint_dir = None

    set_random_seed(seed)
    environment_seeds = [
        environment_seed(seed, rank) for rank in range(args.num_envs)
    ]
    env_fns = [
        PandaEnvBuilder(
            rank=rank,
            log_dir=str(monitor_dir),
            use_single_object=args.use_single_object,
            is_training_env=True,
            seed=environment_seeds[rank],
            append_monitor=checkpoint_dir is not None,
        )
        for rank in range(args.num_envs)
    ]
    base_vec_env = SubprocVecEnv(env_fns)

    if checkpoint_dir is not None:
        vec_env = VecNormalize.load(
            str(checkpoint_dir / "vec_normalize.pkl"),
            base_vec_env,
        )
        vec_env.training = True
        vec_env.norm_reward = True
        model_class = SAC if args.model_type == "SAC" else PPO
        model = model_class.load(
            str(checkpoint_dir / "model.zip"),
            env=vec_env,
            tensorboard_log=str(tensorboard_dir),
        )
        if args.model_type == "SAC":
            model.load_replay_buffer(str(checkpoint_dir / "replay_buffer.pkl"))
        logging.info(
            "Resuming %s from %s at %d steps.",
            run_name,
            checkpoint_dir,
            model.num_timesteps,
        )
    else:
        vec_env = VecNormalize(
            base_vec_env,
            norm_obs=True,
            norm_reward=True,
            clip_obs=10.0,
        )
        model = build_model(args.model_type, vec_env, tensorboard_dir, seed)
        if args.resume:
            logging.info("No checkpoint found for %s; starting it from scratch.", run_name)

    # SB3 seeds VecEnv with model_seed + rank while creating or loading the
    # model. Override those pending reset seeds only after model initialization
    # so separate training runs use non-overlapping environment RNG streams.
    environment_seeds = seed_vector_env(vec_env, seed, args.num_envs)

    logging.info("Starting %s with seed %d", args.model_type, seed)
    logging.info("Environment seeds: %s", environment_seeds)
    logging.info("Observation space: %s", vec_env.observation_space)
    logging.info("Action space: %s", vec_env.action_space)

    checkpoint_callback = None
    if args.checkpoint_freq > 0:
        checkpoint_callback = TrainingCheckpointCallback(
            checkpoint_frequency=args.checkpoint_freq,
            checkpoints_dir=checkpoints_dir,
            run_config=run_config,
            keep_checkpoints=args.keep_checkpoints,
        )

    remaining_timesteps = args.total_timesteps - int(model.num_timesteps)
    interrupted = False
    failed = False
    try:
        model.learn(
            total_timesteps=remaining_timesteps,
            callback=checkpoint_callback,
            log_interval=4,
            reset_num_timesteps=checkpoint_dir is None,
            tb_log_name=run_name,
        )
    except KeyboardInterrupt:
        interrupted = True
        logging.info("Training interrupted; saving the current state.")
    except Exception:
        failed = True
        logging.exception("Training failed; attempting to save the current state.")
        raise
    finally:
        try:
            checkpoint_dir = save_checkpoint_bundle(
                model=model,
                vec_env=vec_env,
                checkpoints_dir=checkpoints_dir,
                run_config=run_config,
                keep_checkpoints=args.keep_checkpoints,
            )
            model.save(str(run_dir / "model.zip"))
            vec_env.save(str(run_dir / "vec_normalize.pkl"))
            if failed:
                status = "failed"
            elif interrupted:
                status = "interrupted"
            else:
                status = "completed"
            _write_json(
                run_dir / "training_state.json",
                {
                    "run_id": run_config["active_run_id"],
                    "num_timesteps": int(model.num_timesteps),
                    "status": status,
                    "latest_checkpoint": checkpoint_dir.relative_to(run_dir).as_posix(),
                },
            )
        finally:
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
