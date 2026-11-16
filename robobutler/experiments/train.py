import argparse
from contextlib import redirect_stderr
from io import StringIO
import hashlib
import json
import logging
import os
from pathlib import Path

from robobutler._paths import PROJECT_ROOT

os.environ["MUJOCO_GL"] = "glfw"
os.environ.setdefault("NUMBA_CACHE_DIR", str(PROJECT_ROOT / "out/numba_cache"))

# Stable-Baselines3 probes the optional legacy Gym package during import. Gym
# prints a deprecation banner even though this project exclusively uses
# Gymnasium, so import that optional package once without the irrelevant banner.
with redirect_stderr(StringIO()):
    try:
        __import__("gym")
    except ImportError:
        pass

from stable_baselines3 import PPO, SAC
from stable_baselines3.common.callbacks import CallbackList
from stable_baselines3.common.utils import set_random_seed
from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize

from robobutler.env.panda_env_builder import PandaEnvBuilder
from robobutler.learning.seed_utils import (
    ENV_SEED_SCHEME,
    ENV_SEED_STRIDE,
    environment_seed,
    seed_vector_env,
)
from robobutler.learning.training_checkpoint import (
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
    parser.add_argument("--keep-policy-snapshots", action="store_true",
                        help="Keep intermediate model/normalization pairs for deferred evaluation, without replay.")
    parser.add_argument(
        "--resume",
        action="store_true",
        help="Continue each seed from its newest complete checkpoint.",
    )
    parser.add_argument("--bc-model", type=Path, help="SAC archive containing the BC-trained actor.")
    parser.add_argument("--bc-normalization", type=Path, help="Frozen statistics saved by train_bc.py.")
    parser.add_argument("--demo-dir", type=Path, help="Successful waypoint recordings for persistent replay.")
    parser.add_argument("--demo-ratio", type=float, default=0.5)
    parser.add_argument("--bc-weight", type=float, default=10.0)
    parser.add_argument("--actor-lr-scale", type=float, default=0.1)
    parser.add_argument("--bc-anchor-steps", type=int, default=100_000)
    parser.add_argument("--critic-warmup-steps", type=int, default=500)
    parser.add_argument("--warmstart-entropy-coef", type=float, default=0.01,
                        help="Fixed alpha for BC/SAC only; vanilla SAC settings are unchanged.")
    parser.add_argument("--eval-freq", type=int, default=0,
                        help="Stable-placement evaluation interval for BC/SAC; zero disables it.")
    parser.add_argument("--eval-episodes", type=int, default=10)
    parser.add_argument("--eval-seed", type=int, default=300_000)
    parser.add_argument("--torch-threads", type=int, default=2)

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
    if args.keep_policy_snapshots and args.checkpoint_freq == 0:
        parser.error("--keep-policy-snapshots requires a positive --checkpoint-freq.")
    warmstart_options = (args.bc_model, args.bc_normalization, args.demo_dir)
    if any(value is not None for value in warmstart_options):
        if args.model_type != "SAC" or not args.use_single_object:
            parser.error("The BC warmstart currently supports single-can SAC only.")
        if not all(value is not None for value in warmstart_options):
            parser.error("Use --bc-model, --bc-normalization and --demo-dir together.")
        if not args.bc_model.is_file() or not args.bc_normalization.is_file():
            parser.error("BC model or normalization file does not exist.")
    if not 0 < args.demo_ratio <= 1 or not 0 <= args.bc_weight < float("inf"):
        parser.error("Demo ratio must be in (0, 1]; BC weight must be finite and non-negative.")
    if min(args.bc_anchor_steps, args.critic_warmup_steps, args.eval_freq) < 0:
        parser.error("Anchor steps, critic warmup and evaluation frequency must be non-negative.")
    if not 0 <= args.warmstart_entropy_coef < float("inf"):
        parser.error("Entropy coefficient must be finite and non-negative.")
    if not 0 < args.actor_lr_scale <= 1:
        parser.error("Actor learning-rate scale must be in (0, 1].")
    if min(args.eval_episodes, args.torch_threads) < 1 or args.eval_seed < 0:
        parser.error("Evaluation episodes and threads must be positive; seed must be non-negative.")
    if args.eval_freq and args.bc_model is None:
        parser.error("--eval-freq is currently available for BC/SAC warmstarts only.")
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
    if args.bc_model is not None:
        from robobutler.demos.demo_dataset import load_demos

        # Refuse to resume with a different dataset or warmstart checkpoint.
        # Paths alone are not enough: a file may have changed in place.
        expected_resume_values.update({
            "warmstart": "bc_with_persistent_demo_replay",
            "bc_model_sha256": hashlib.sha256(args.bc_model.read_bytes()).hexdigest(),
            "bc_normalization_sha256": hashlib.sha256(args.bc_normalization.read_bytes()).hexdigest(),
            "demo_sha256": load_demos(args.demo_dir).fingerprint,
            "demo_ratio": args.demo_ratio,
            "bc_weight": args.bc_weight,
            "actor_lr_scale": args.actor_lr_scale,
            "actor_update": "joint_sac_bc_v1",
            "bc_anchor_steps": args.bc_anchor_steps,
            "critic_warmup_steps": args.critic_warmup_steps,
            "entropy_coef": args.warmstart_entropy_coef,
            "frozen_normalization": True,
            "norm_reward": False,
        })
    elif existing_config and existing_config.get("warmstart") and args.resume:
        raise ValueError("Resuming BC/SAC requires the original BC model, normalization and demos.")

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
            if args.bc_model is not None:
                raise ValueError(f"{run_dir} already contains a run. Use --resume or a new output directory.")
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


def build_bc_warmstart(args, base_vec_env, tensorboard_dir, seed):
    """Copy only the learned actor; the SAC critic starts from scratch."""
    from robobutler.learning.demonstration_sac import DemonstrationSAC, DemoReplayBuffer, warm_up_critic

    try:
        vec_env = VecNormalize.load(str(args.bc_normalization), base_vec_env)
        vec_env.training = False
        vec_env.norm_reward = False
        pretrained = SAC.load(str(args.bc_model), device="cpu")
        model = DemonstrationSAC(
            "MultiInputPolicy",
            vec_env,
            policy_kwargs=pretrained.policy_kwargs,
            learning_rate=3e-4,
            gamma=0.99,
            tau=0.005,
            buffer_size=1_000_000,
            batch_size=512,
            train_freq=1,
            gradient_steps=1,
            learning_starts=0,
            ent_coef=args.warmstart_entropy_coef,
            bc_weight=args.bc_weight,
            actor_lr_scale=args.actor_lr_scale,
            bc_anchor_steps=args.bc_anchor_steps,
            replay_buffer_class=DemoReplayBuffer,
            replay_buffer_kwargs={
                "demo_dir": str(args.demo_dir.resolve()),
                "demo_ratio": args.demo_ratio,
            },
            tensorboard_log=str(tensorboard_dir),
            seed=seed,
            device="cpu",
            verbose=1,
        )
        model.actor.load_state_dict(pretrained.actor.state_dict())
        del pretrained
        logging.info("BC actor loaded; fitting the new critic for %d updates.", args.critic_warmup_steps)
        warm_up_critic(model, args.critic_warmup_steps)
        return vec_env, model
    except BaseException:
        # Initialization happens before the normal training/checkpoint loop.
        # Even an interrupted critic warmup must close its worker processes.
        base_vec_env.close()
        raise


def train_seed(args, seed):
    import torch

    torch.set_num_threads(args.torch_threads)
    is_warmstart = args.bc_model is not None
    if is_warmstart:
        from robobutler.learning.demonstration_sac import DemonstrationSAC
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
        vec_env.training = not is_warmstart
        vec_env.norm_reward = not is_warmstart
        if is_warmstart:
            model_class = DemonstrationSAC
        else:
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
    elif is_warmstart:
        vec_env, model = build_bc_warmstart(args, base_vec_env, tensorboard_dir, seed)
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

    callbacks = []
    if args.checkpoint_freq > 0:
        snapshots_dir = (run_dir / "policy_snapshots" / run_config["active_run_id"]
                         if args.keep_policy_snapshots else None)
        checkpoint_callback = TrainingCheckpointCallback(
            checkpoint_frequency=args.checkpoint_freq,
            checkpoints_dir=checkpoints_dir,
            run_config=run_config,
            keep_checkpoints=args.keep_checkpoints,
            snapshots_dir=snapshots_dir,
        )
        callbacks.append(checkpoint_callback)
    if args.eval_freq > 0:
        from robobutler.evaluation.policy_evaluation import PlacementEvaluationCallback

        callbacks.append(PlacementEvaluationCallback(
            output_dir=run_dir,
            frequency=args.eval_freq,
            num_episodes=args.eval_episodes,
            start_seed=args.eval_seed,
        ))
    callback = CallbackList(callbacks) if callbacks else None

    remaining_timesteps = args.total_timesteps - int(model.num_timesteps)
    interrupted = False
    failed = False
    try:
        model.learn(
            total_timesteps=remaining_timesteps,
            callback=callback,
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
