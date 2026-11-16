"""Run demonstration collection, behavior cloning, evaluation and SAC in order."""

import argparse
import json
import logging
import math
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
    parser.add_argument("--bc-dir", type=Path, help="Reuse a completed BC stage with its original --demo-dir.")
    parser.add_argument("--num-demos", type=int, default=100)
    parser.add_argument("--demo-seed", type=int, default=101_000)
    parser.add_argument("--bc-epochs", type=int, default=200)
    parser.add_argument("--bc-seed", type=int, default=0)
    parser.add_argument("--start-seed", type=int, default=0)
    parser.add_argument("--num-seeds", type=int, default=1)
    parser.add_argument("--total-timesteps", type=int, default=100_000)
    parser.add_argument("--num-envs", type=int, default=2)
    parser.add_argument("--eval-freq", type=int, default=20_000,
                        help="Evaluation and checkpoint interval. In sweeps, only checkpoints are saved during training.")
    parser.add_argument("--eval-episodes", type=int, default=10)
    parser.add_argument("--eval-seed", type=int, default=300_000)
    parser.add_argument("--final-eval-seed", type=int, default=500_000)
    parser.add_argument("--held-out-eval-episodes", type=int,
                        help="Episode count for the independent test; defaults to --eval-episodes.")
    parser.add_argument("--record-plot-data", action="store_true", default=None,
                        help="Save held-out rollout traces and, for sweeps, evaluate training snapshots afterwards.")
    parser.add_argument("--compare-checkpoint-step", type=int,
                        help="In a sweep, also test this fixed intermediate checkpoint in every variant.")
    parser.add_argument("--min-bc-success", type=float, default=0.5,
                        help="Stop before costly SAC training if BC is below this success rate.")
    parser.add_argument("--critic-warmup-steps", type=int, default=500)
    weights = parser.add_mutually_exclusive_group()
    weights.add_argument("--bc-weight", type=float, default=10.0)
    weights.add_argument("--bc-weights", type=float, nargs="+", metavar="WEIGHT",
                         help="Train one variant per weight, sharing the same BC model and demos.")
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
    selected_weights = args.bc_weights if args.bc_weights is not None else [args.bc_weight]
    if any(not 0 <= weight < float("inf") for weight in selected_weights) or not 0 <= args.entropy_coef < float("inf"):
        parser.error("BC weight and entropy coefficient must be finite and non-negative.")
    if args.bc_weights is not None and (len(selected_weights) < 2 or len(set(selected_weights)) != len(selected_weights)):
        parser.error("--bc-weights requires at least two distinct weights.")
    if args.bc_weights is not None and args.bc_anchor_steps == 0:
        parser.error("--bc-anchor-steps must be positive for a weight sweep.")
    if args.bc_dir is not None and args.demo_dir is None:
        parser.error("--bc-dir requires the original --demo-dir.")
    if args.held_out_eval_episodes is not None and args.held_out_eval_episodes < 1:
        parser.error("--held-out-eval-episodes must be positive.")
    if args.bc_weights is not None or args.record_plot_data:
        test_count = args.held_out_eval_episodes or args.eval_episodes
        if (args.eval_seed < args.final_eval_seed + test_count
                and args.final_eval_seed < args.eval_seed + args.eval_episodes):
            parser.error("Validation and held-out test seeds must not overlap.")
    if args.compare_checkpoint_step is not None:
        step = args.compare_checkpoint_step
        if (args.bc_weights is None or not 0 < step < args.total_timesteps
                or step % args.eval_freq != 0 or step % args.num_envs != 0):
            parser.error("--compare-checkpoint-step requires a sweep and an intermediate step divisible "
                         "by both --eval-freq and --num-envs.")
    if not 0 < args.actor_lr_scale <= 1:
        parser.error("Actor learning-rate scale must be in (0, 1].")
    return args


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def variant_directory(output, weight):
    # Python's shortest round-trip float string keeps distinct weights in
    # distinct directories (including weights very close to each other).
    label = repr(weight).removesuffix(".0") if weight else "0"
    return output / "variants" / f"bc_weight_{label}"


def training_arguments(args, demos, bc_dir, sac_dir, weight):
    checkpoint_frequency = min(args.eval_freq, args.total_timesteps)
    # A sweep compares predetermined checkpoints. Evaluating while training
    # isn't needed for selection and starts an extra MuJoCo environment.
    training_eval_frequency = 0 if args.bc_weights is not None else args.eval_freq
    arguments = [
        "--model-type", "SAC",
        "--bc-model", bc_dir / "model.zip",
        "--bc-normalization", bc_dir / "vec_normalize.pkl",
        "--demo-dir", demos,
        "--demo-ratio", args.demo_ratio,
        "--bc-weight", weight,
        "--actor-lr-scale", args.actor_lr_scale,
        "--bc-anchor-steps", args.bc_anchor_steps,
        "--critic-warmup-steps", args.critic_warmup_steps,
        "--warmstart-entropy-coef", args.entropy_coef,
        "--start-seed", args.start_seed,
        "--num-seeds", args.num_seeds,
        "--num-envs", args.num_envs,
        "--total-timesteps", args.total_timesteps,
        "--eval-freq", training_eval_frequency,
        "--eval-episodes", args.eval_episodes,
        "--eval-seed", args.eval_seed,
        "--checkpoint-freq", checkpoint_frequency,
        "--torch-threads", args.torch_threads,
        "--output-dir", sac_dir,
    ]
    if args.compare_checkpoint_step is not None:
        # Keep the fixed comparison checkpoint alongside the final model,
        # with one spare slot for an off-grid interruption checkpoint.
        keep = math.ceil((args.total_timesteps - args.compare_checkpoint_step) / checkpoint_frequency) + 2
        arguments.extend(["--keep-checkpoints", keep])
    if args.record_plot_data and args.bc_weights is not None:
        arguments.append("--keep-policy-snapshots")
    if args.resume:
        arguments.append("--resume")
    return arguments


def fixed_checkpoint(run_dir, state, step):
    directory = run_dir / "checkpoints" / state["run_id"] / f"step_{step:012d}"
    metadata = directory / "state.json"
    if not metadata.is_file():
        raise ValueError(f"Missing fixed comparison checkpoint: {directory}")
    checkpoint = read_json(metadata)
    if (not checkpoint["complete"] or checkpoint["num_timesteps"] != step
            or checkpoint["run_id"] != state["run_id"]):
        raise ValueError(f"Invalid fixed comparison checkpoint: {directory}")
    return directory


def evaluate_saved_policy(directory, dataset, count, seed, destination, allow_legacy=False, *, trace_dir=None):
    from robobutler.experiments.train_bc import SAC, VecNormalize, DummyVecEnv
    from robobutler.demos.demo_dataset import DemoSpaceEnv
    from robobutler.evaluation.policy_evaluation import evaluate_placements, policy_source

    model_path = directory / "model.zip"
    normalization_path = directory / "vec_normalize.pkl"
    source = policy_source(model_path, normalization_path)
    if destination.is_file():
        summary = read_json(destination)
        saved_source = summary.get("policy", {}).get("source")
        if (summary["num_episodes"] != count or summary["start_seed"] != seed
                or (saved_source != source and not (allow_legacy and saved_source is None))):
            raise ValueError(f"Saved evaluation inputs do not match: {destination}")
        if trace_dir is None:
            return summary
        episodes = summary.get("episodes", [])
        if len(episodes) == count and all(row.get("trace_path") and Path(row["trace_path"]).is_file()
                                          for row in episodes):
            return summary

    space_env = DummyVecEnv([lambda: DemoSpaceEnv(dataset.observations)])
    normalizer = VecNormalize.load(str(normalization_path), space_env)
    try:
        model = SAC.load(str(model_path), device="cpu")
        return evaluate_placements(model, normalizer, count, seed, destination, source=source,
                                   trace_dir=trace_dir)
    finally:
        normalizer.close()


def evaluate_training_snapshots(run_dir, state, dataset, args):
    """Generate the same evaluation files as online checks, after all workers stop."""
    final_step = state["num_timesteps"]
    snapshot_root = run_dir / "policy_snapshots" / state["run_id"]
    for directory in sorted(snapshot_root.glob("step_*")):
        checkpoint = read_json(directory / "state.json")
        step = checkpoint["num_timesteps"]
        if (not checkpoint["complete"] or checkpoint["run_id"] != state["run_id"]
                or directory.name != f"step_{step:012d}" or not 0 < step < final_step):
            raise ValueError(f"Invalid deferred evaluation snapshot: {directory}")
        evaluate_saved_policy(directory, dataset, args.eval_episodes, args.eval_seed,
                              run_dir / f"evaluation_{step:012d}.json")
    evaluate_saved_policy(run_dir, dataset, args.eval_episodes, args.eval_seed,
                          run_dir / f"evaluation_{final_step:012d}.json")


def run_pipeline(args):
    output = args.output_dir.resolve()
    config = {}
    for key, value in vars(args).items():
        # Omit unset new options so early single-weight runs can still resume.
        if key != "resume" and not (value is None and key != "demo_dir"):
            config[key] = str(value.resolve()) if isinstance(value, Path) else value
    if args.bc_dir is not None:
        from robobutler.evaluation.policy_evaluation import policy_source

        config["bc_source"] = policy_source(args.bc_dir / "model.zip", args.bc_dir / "vec_normalize.pkl")
    config_path = output / "pipeline_config.json"
    if output.exists() and any(output.iterdir()):
        if not args.resume:
            raise ValueError(f"Output is not empty: {output}. Use --resume or a new directory.")
        if not config_path.is_file():
            raise ValueError("Existing output has no pipeline configuration; cannot resume safely.")
        saved_config = read_json(config_path)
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
            already_recorded = read_json(manifest).get("status") == "completed"
        if not already_recorded:
            logging.info("Stage 1/4: recording waypoint demonstrations.")
            run_module("robobutler.demos.generate_waypoint_demos", [
                "--num-episodes", args.num_demos,
                "--start-seed", args.demo_seed,
                "--action-noise-std", 0.01,
                "--output-dir", demos,
            ])

    bc_dir = args.bc_dir.resolve() if args.bc_dir is not None else output / "bc"
    bc_metrics = bc_dir / "bc_metrics.json"
    if not bc_metrics.is_file():
        if args.bc_dir is not None:
            raise ValueError(f"--bc-dir must contain the completed BC metrics: {bc_metrics}")
        logging.info("Stage 2/4: supervised training of the SAC actor.")
        run_module("robobutler.experiments.train_bc", [
            "--demo-dir", demos,
            "--output-dir", bc_dir,
            "--epochs", args.bc_epochs,
            "--seed", args.bc_seed,
            "--torch-threads", args.torch_threads,
        ])

    # Heavy imports are delayed so --help works without starting robosuite.
    from robobutler.demos.demo_dataset import load_demos
    import torch

    torch.set_num_threads(args.torch_threads)

    dataset = load_demos(demos)
    bc_summary = read_json(bc_metrics)
    if bc_summary.get("status") != "completed" or dataset.fingerprint != bc_summary["dataset_sha256"]:
        raise ValueError("The completed BC stage must match the original demonstration dataset.")
    sweep = args.bc_weights is not None
    allow_legacy = not sweep and args.bc_dir is None
    logging.info("Stage 3/4: closed-loop BC validation.")
    bc_evaluation = evaluate_saved_policy(bc_dir, dataset, args.eval_episodes, args.eval_seed,
                                          output / "bc_evaluation.json", allow_legacy)
    if bc_evaluation["success_rate"] < args.min_bc_success:
        raise ValueError(
            f"BC placement success is {bc_evaluation['success_rate']:.0%}, below "
            f"{args.min_bc_success:.0%}. SAC was not started. Inspect bc_evaluation.json "
            "before spending more simulation time."
        )

    # Finish every training variant before looking at the shared test set.
    weights = args.bc_weights if sweep else [args.bc_weight]
    runs = []
    for weight in weights:
        variant_dir = variant_directory(output, weight) if sweep else output
        sac_dir = variant_dir / "sac"
        seeds = range(args.start_seed, args.start_seed + args.num_seeds)
        logging.info("Stage 4/4: SAC fine-tuning with BC weight %g.", weight)
        run_module("robobutler.experiments.train", training_arguments(args, demos, bc_dir, sac_dir, weight))
        for seed in seeds:
            run_dir = sac_dir / f"sac_seed_{seed}"
            state_path = run_dir / "training_state.json"
            state = read_json(state_path) if state_path.is_file() else None
            if state is None or state["status"] != "completed":
                raise KeyboardInterrupt
            runs.append((weight, seed, run_dir, state))

    if args.record_plot_data and sweep:
        logging.info("Evaluating saved training policies on the validation starts before held-out testing.")
        for _, _, run_dir, state in runs:
            evaluate_training_snapshots(run_dir, state, dataset, args)

    test_count = args.held_out_eval_episodes or args.eval_episodes
    evaluations = []
    for weight, seed, run_dir, state in runs:
        checkpoints = []
        if not sweep:
            checkpoints.append(("best", run_dir / "best"))
        if args.compare_checkpoint_step is not None:
            step = args.compare_checkpoint_step
            checkpoints.append((f"step_{step}", fixed_checkpoint(run_dir, state, step)))
        checkpoints.append(("final", run_dir))
        for checkpoint_name, checkpoint_dir in checkpoints:
            evaluation_path = run_dir / f"{checkpoint_name}_held_out_evaluation.json"
            trace_options = ({"trace_dir": run_dir / f"{checkpoint_name}_held_out_traces"}
                             if args.record_plot_data else {})
            metrics = evaluate_saved_policy(checkpoint_dir, dataset, test_count, args.final_eval_seed,
                                            evaluation_path, allow_legacy, **trace_options)
            logging.info("BC weight=%g | training seed=%d | %s: %d/%d placements, mean return %.2f",
                         weight, seed, checkpoint_name, metrics["success_count"], test_count, metrics["mean_return"])
            evaluations.append({
                "bc_weight": weight,
                "training_seed": seed,
                "checkpoint": checkpoint_name,
                "metrics": metrics,
            })
    summary = {"status": "completed", "bc_evaluation": bc_evaluation, "sac_evaluations": evaluations}
    if sweep:
        summary["bc_weights"] = weights
    if sweep or args.record_plot_data:
        trace_options = ({"trace_dir": output / "bc_held_out_traces"} if args.record_plot_data else {})
        summary["bc_held_out_evaluation"] = evaluate_saved_policy(
            bc_dir, dataset, test_count, args.final_eval_seed, output / "bc_held_out_evaluation.json",
            **trace_options,
        )
    (output / "pipeline_results.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    logging.info("Pipeline complete. Results: %s", output / "pipeline_results.json")


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        run_pipeline(parse_args())
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        logging.error("%s", error)
        return 1
    except KeyboardInterrupt:
        logging.info("Interrupted. Completed stages remain saved; use --resume for SAC.")
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
