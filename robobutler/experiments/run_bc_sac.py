"""Run demonstration collection, behavior cloning, evaluation and SAC in order."""

import argparse
import json
import logging
import os
from pathlib import Path
import subprocess
import sys


from robobutler._paths import PROJECT_ROOT


def run_module(module, arguments):
    # Use this interpreter (including its conda environment), never an
    # unrelated `python` that happens to appear first on PATH.
    command = [sys.executable, "-m", module]
    command.extend(str(argument) for argument in arguments)
    environment = os.environ.copy()
    environment["PYTHONUNBUFFERED"] = "1"
    subprocess.run(command, cwd=PROJECT_ROOT, env=environment, check=True)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, default=Path("out/bc_sac"))
    parser.add_argument("--demo-dir", type=Path, help="Reuse an existing waypoint dataset instead of recording.")
    parser.add_argument("--num-demos", type=int, default=100)
    parser.add_argument("--demo-seed", type=int, default=101_000)
    parser.add_argument("--bc-epochs", type=int, default=200)
    parser.add_argument("--bc-seed", type=int, default=0)
    parser.add_argument("--start-seed", type=int, default=0)
    parser.add_argument("--num-seeds", type=int, default=1)
    parser.add_argument("--total-timesteps", type=int, default=100_000)
    parser.add_argument("--num-envs", type=int, default=2)
    parser.add_argument("--eval-freq", type=int, default=20_000)
    parser.add_argument("--eval-episodes", type=int, default=10)
    parser.add_argument("--eval-seed", type=int, default=300_000)
    parser.add_argument("--final-eval-seed", type=int, default=500_000)
    parser.add_argument("--min-bc-success", type=float, default=0.5,
                        help="Stop before costly SAC training if BC is below this success rate.")
    parser.add_argument("--critic-warmup-steps", type=int, default=500)
    parser.add_argument("--bc-weight", type=float, default=10.0)
    parser.add_argument("--actor-lr-scale", type=float, default=0.1)
    parser.add_argument("--bc-anchor-steps", type=int, default=100_000,
                        help="Imitation-anchor duration, independent of the online training budget.")
    parser.add_argument("--demo-ratio", type=float, default=0.5)
    parser.add_argument("--entropy-coef", type=float, default=0.01)
    parser.add_argument("--torch-threads", type=int, default=2)
    parser.add_argument("--resume", action="store_true",
                        help="Reuse completed stages and resume SAC from its latest checkpoint.")
    args = parser.parse_args(argv)
    if min(args.num_demos, args.bc_epochs, args.num_seeds, args.total_timesteps,
           args.num_envs, args.eval_episodes, args.eval_freq, args.torch_threads) < 1:
        parser.error("Episode counts, epochs, seeds, steps, environments and threads must be positive.")
    if min(args.demo_seed, args.bc_seed, args.start_seed, args.eval_seed,
           args.final_eval_seed, args.critic_warmup_steps, args.bc_anchor_steps) < 0:
        parser.error("Seeds and critic warmup steps must be non-negative.")
    if not 0 <= args.min_bc_success <= 1 or not 0 < args.demo_ratio <= 1:
        parser.error("Success threshold must be in [0, 1]; demo ratio must be in (0, 1].")
    if not 0 <= args.bc_weight < float("inf") or not 0 <= args.entropy_coef < float("inf"):
        parser.error("BC weight and entropy coefficient must be finite and non-negative.")
    if not 0 < args.actor_lr_scale <= 1:
        parser.error("Actor learning-rate scale must be in (0, 1].")
    return args


def run_pipeline(args):
    output = args.output_dir.resolve()
    config = {}
    for key, value in vars(args).items():
        if key != "resume":
            config[key] = str(value.resolve()) if isinstance(value, Path) else value
    config_path = output / "pipeline_config.json"
    if output.exists() and any(output.iterdir()):
        if not args.resume:
            raise ValueError(f"Output is not empty: {output}. Use --resume or a new directory.")
        if not config_path.is_file():
            raise ValueError("Existing output has no pipeline configuration; cannot resume safely.")
        saved_config = json.loads(config_path.read_text(encoding="utf-8"))
        if saved_config != config:
            raise ValueError("Resume with the same options as the original pipeline command.")
    else:
        output.mkdir(parents=True, exist_ok=True)
        config_path.write_text(json.dumps(config, indent=2), encoding="utf-8")

    demos = args.demo_dir.resolve() if args.demo_dir else output / "demos"
    if args.demo_dir is None:
        manifest = demos / "manifest.json"
        already_recorded = False
        if manifest.is_file():
            already_recorded = json.loads(manifest.read_text(encoding="utf-8")).get("status") == "completed"
        if not already_recorded:
            logging.info("Stage 1/4: recording waypoint demonstrations.")
            run_module("robobutler.demos.generate_waypoint_demos", [
                "--num-episodes", args.num_demos,
                "--start-seed", args.demo_seed,
                "--action-noise-std", 0.01,
                "--output-dir", demos,
            ])

    bc_dir = output / "bc"
    bc_metrics = bc_dir / "bc_metrics.json"
    if not bc_metrics.is_file():
        logging.info("Stage 2/4: supervised training of the SAC actor.")
        run_module("robobutler.experiments.train_bc", [
            "--demo-dir", demos,
            "--output-dir", bc_dir,
            "--epochs", args.bc_epochs,
            "--seed", args.bc_seed,
            "--torch-threads", args.torch_threads,
        ])

    # Heavy imports are delayed so --help works without starting robosuite.
    from robobutler.experiments.train_bc import SAC, VecNormalize, DummyVecEnv
    from robobutler.demos.demo_dataset import DemoSpaceEnv, load_demos
    from robobutler.evaluation.policy_evaluation import evaluate_placements

    dataset = load_demos(demos)
    bc_summary = json.loads(bc_metrics.read_text(encoding="utf-8"))
    if dataset.fingerprint != bc_summary["dataset_sha256"]:
        raise ValueError("Dataset changed since BC training. Use a new pipeline directory.")
    space_env = DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)])
    normalizer = VecNormalize.load(str(bc_dir / "vec_normalize.pkl"), space_env)
    model = SAC.load(str(bc_dir / "model.zip"), device="cpu")
    bc_evaluation_path = output / "bc_evaluation.json"
    try:
        logging.info("Stage 3/4: closed-loop BC evaluation on held-out start seeds.")
        if bc_evaluation_path.is_file():
            bc_evaluation = json.loads(bc_evaluation_path.read_text(encoding="utf-8"))
        else:
            bc_evaluation = evaluate_placements(
                model, normalizer, args.eval_episodes, args.eval_seed, bc_evaluation_path
            )
    finally:
        normalizer.close()
    if bc_evaluation["success_rate"] < args.min_bc_success:
        raise ValueError(
            f"BC placement success is {bc_evaluation['success_rate']:.0%}, below "
            f"{args.min_bc_success:.0%}. SAC was not started. Inspect bc_evaluation.json "
            "before spending more simulation time."
        )

    logging.info("Stage 4/4: SAC fine-tuning with persistent demonstration replay.")
    training_arguments = [
        "--model-type", "SAC",
        "--bc-model", bc_dir / "model.zip",
        "--bc-normalization", bc_dir / "vec_normalize.pkl",
        "--demo-dir", demos,
        "--demo-ratio", args.demo_ratio,
        "--bc-weight", args.bc_weight,
        "--actor-lr-scale", args.actor_lr_scale,
        "--bc-anchor-steps", args.bc_anchor_steps,
        "--critic-warmup-steps", args.critic_warmup_steps,
        "--warmstart-entropy-coef", args.entropy_coef,
        "--start-seed", args.start_seed,
        "--num-seeds", args.num_seeds,
        "--num-envs", args.num_envs,
        "--total-timesteps", args.total_timesteps,
        "--eval-freq", args.eval_freq,
        "--eval-episodes", args.eval_episodes,
        "--eval-seed", args.eval_seed,
        "--checkpoint-freq", min(args.eval_freq, args.total_timesteps),
        "--torch-threads", args.torch_threads,
        "--output-dir", output / "sac",
    ]
    if args.resume:
        training_arguments.append("--resume")
    run_module("robobutler.experiments.train", training_arguments)

    evaluations = []
    for seed in range(args.start_seed, args.start_seed + args.num_seeds):
        run_dir = output / "sac" / f"sac_seed_{seed}"
        state = json.loads((run_dir / "training_state.json").read_text(encoding="utf-8"))
        if state["status"] != "completed":
            logging.info("SAC was interrupted. Restart the same command with --resume.")
            return
        for checkpoint_name in ("best", "final"):
            checkpoint_dir = run_dir / "best" if checkpoint_name == "best" else run_dir
            evaluation_path = run_dir / f"{checkpoint_name}_held_out_evaluation.json"
            if not evaluation_path.is_file():
                normalizer = VecNormalize.load(str(checkpoint_dir / "vec_normalize.pkl"),
                                               DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)]))
                model = SAC.load(str(checkpoint_dir / "model.zip"), device="cpu")
                try:
                    evaluate_placements(model, normalizer, args.eval_episodes,
                                        args.final_eval_seed, evaluation_path)
                finally:
                    normalizer.close()
            evaluations.append({
                "training_seed": seed,
                "checkpoint": checkpoint_name,
                "metrics": json.loads(evaluation_path.read_text(encoding="utf-8")),
            })
    summary = {"status": "completed", "bc_evaluation": bc_evaluation, "sac_evaluations": evaluations}
    (output / "pipeline_results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    logging.info("Pipeline complete. Results: %s", output / "pipeline_results.json")


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        run_pipeline(parse_args())
    except (ValueError, subprocess.CalledProcessError) as error:
        logging.error("%s", error)
        return 1
    except KeyboardInterrupt:
        logging.info("Interrupted. Completed stages remain saved; use --resume for SAC.")
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
