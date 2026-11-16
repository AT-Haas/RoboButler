"""Select BC/SAC on validation starts, then compare on identical new test starts.

This only evaluates saved actors. It does not train, load replay buffers, or
overwrite the original pipeline's best checkpoint or result files.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from importlib.metadata import PackageNotFoundError, version
import json
import logging
import math
import os
from pathlib import Path
import platform
import shutil
import subprocess
import sys

from robobutler.evaluation.policy_evaluation import SELECTION_RULE, policy_source, selection_score


from robobutler._paths import PROJECT_ROOT, source_file


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2), encoding="utf-8")


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def environment_versions():
    packages = {}
    for name in ("numpy", "torch", "stable-baselines3", "robosuite", "mujoco", "gymnasium"):
        try:
            packages[name] = version(name)
        except PackageNotFoundError:
            packages[name] = None
    return {"python": platform.python_version(), "interpreter": sys.executable,
            "packages": packages}


def paired_comparison(baseline, candidate):
    base_episodes = baseline["episodes"]
    candidate_episodes = candidate["episodes"]
    if [row["seed"] for row in base_episodes] != [row["seed"] for row in candidate_episodes]:
        raise ValueError("Paired comparisons require exactly matching ordered start seeds.")
    return_differences = []
    time_differences = []
    gains = losses = both_succeed = both_fail = 0
    for before, after in zip(base_episodes, candidate_episodes):
        return_differences.append(after["return"] - before["return"])
        if before["success"] and after["success"]:
            both_succeed += 1
            time_differences.append(after["placement_seconds"] - before["placement_seconds"])
        elif before["success"]:
            losses += 1
        elif after["success"]:
            gains += 1
        else:
            both_fail += 1
    count = len(return_differences)
    mean_difference = sum(return_differences) / count
    if count > 1:
        variance = sum((value - mean_difference) ** 2 for value in return_differences) / (count - 1)
        standard_error = math.sqrt(variance / count)
    else:
        standard_error = None
    discordant = gains + losses
    # Exact paired success test; this says nothing about other training seeds.
    tail = sum(math.comb(discordant, index) for index in range(min(gains, losses) + 1))
    paired_p = min(1.0, 2 * tail / 2 ** discordant) if discordant else 1.0
    return {
        "both_succeed": both_succeed,
        "both_fail": both_fail,
        "success_gained": gains,
        "success_lost": losses,
        "mean_raw_return_difference": mean_difference,
        "paired_return_standard_error": standard_error,
        "mean_placement_seconds_difference_both_successful":
            sum(time_differences) / len(time_differences) if time_differences else None,
        "paired_success_exact_two_sided_p": paired_p,
    }


def run_evaluation(label, source, args, split):
    directory = args.output_dir / label
    directory.mkdir(exist_ok=True)
    destination = directory / f"{split}.json"
    count = args.validation_episodes if split == "validation" else args.num_episodes
    seed = args.validation_seed if split == "validation" else args.seed
    if destination.is_file():
        cached = read_json(destination)
        if (cached.get("schema_version") == 2 and cached["policy"]["source"] == source
                and cached["start_seed"] == seed and cached["num_episodes"] == count):
            return cached
        raise ValueError(f"Cached evaluation does not match this comparison: {destination}")
    command = [
        sys.executable, "-u", "-m", "robobutler.evaluation.policy_evaluation",
        "--model-path", source["model_path"],
        "--normalization-path", source["normalization_path"],
        "--demo-dir", str(args.demo_dir),
        "--num-episodes", str(count), "--seed", str(seed),
        "--torch-threads", str(args.torch_threads),
        "--metrics-path", str(destination),
        "--trace-dir", str(directory / f"{split}_traces"),
    ]
    environment = os.environ.copy()
    environment["PYTHONUNBUFFERED"] = "1"
    environment["PYTHONIOENCODING"] = "utf-8"
    environment["OMP_NUM_THREADS"] = str(args.torch_threads)
    environment["MKL_NUM_THREADS"] = str(args.torch_threads)
    log_path = directory / f"{split}.log"
    with log_path.open("w", encoding="utf-8") as log:
        completed = subprocess.run(command, cwd=PROJECT_ROOT, env=environment,
                                   stdout=log, stderr=subprocess.STDOUT,
                                   creationflags=subprocess.CREATE_NO_WINDOW if os.name == "nt" else 0)
    if completed.returncode:
        raise RuntimeError(f"Evaluation failed for {label}; inspect {log_path}")
    return read_json(destination)


def evaluate_split(sources, args, split):
    results = {}
    # Separate simulator processes, with few Torch threads each, keep this
    # CPU-only comparison manageable. Each policy has its own output files.
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        futures = {pool.submit(run_evaluation, label, source, args, split): label
                   for label, source in sources.items()}
        for future in as_completed(futures):
            label = futures[future]
            results[label] = future.result()
            logging.info("%s %s: %d/%d placements, mean return %.2f", split, label,
                         results[label]["success_count"], results[label]["num_episodes"],
                         results[label]["mean_return"])
    return results


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline-dir", type=Path, default=Path("out/bc_sac"))
    parser.add_argument("--output-dir", type=Path, default=Path("out/bc_sac/comparison_v2"))
    parser.add_argument("--demo-dir", type=Path)
    parser.add_argument("--training-seed", type=int, default=0)
    parser.add_argument("--checkpoint-step", type=int, default=80_000)
    parser.add_argument("--num-episodes", type=int, default=50)
    parser.add_argument("--seed", type=int, default=600_000)
    parser.add_argument("--validation-episodes", type=int, default=10)
    parser.add_argument("--validation-seed", type=int, default=300_000)
    parser.add_argument("--workers", type=int, default=1,
                        help="Simulator processes in parallel; 1 uses less memory.")
    parser.add_argument("--torch-threads", type=int, default=1)
    parser.add_argument("--resume", action="store_true", help="Reuse matching completed evaluations.")
    args = parser.parse_args(argv)
    if min(args.checkpoint_step, args.num_episodes, args.validation_episodes,
           args.workers, args.torch_threads) < 1:
        parser.error("Steps, episode counts, workers and threads must be positive.")
    if min(args.training_seed, args.seed, args.validation_seed) < 0:
        parser.error("Seeds must be non-negative.")
    validation_seeds = set(range(args.validation_seed, args.validation_seed + args.validation_episodes))
    test_seeds = set(range(args.seed, args.seed + args.num_episodes))
    if validation_seeds & test_seeds:
        parser.error("Validation and test start seeds must not overlap.")
    args.pipeline_dir = args.pipeline_dir.resolve()
    args.output_dir = args.output_dir.resolve()
    if args.demo_dir is None:
        pipeline_config = read_json(args.pipeline_dir / "pipeline_config.json")
        args.demo_dir = Path(pipeline_config["demo_dir"]) if pipeline_config["demo_dir"] else args.pipeline_dir / "demos"
    args.demo_dir = args.demo_dir.resolve()
    return args


def run_comparison(args):
    environment = environment_versions()
    run_dir = args.pipeline_dir / "sac" / f"sac_seed_{args.training_seed}"
    run_id = read_json(run_dir / "config.json")["active_run_id"]
    intermediate = run_dir / "checkpoints" / run_id / f"step_{args.checkpoint_step:012d}"
    state = read_json(intermediate / "state.json")
    if (not state["complete"] or state["num_timesteps"] != args.checkpoint_step
            or state["run_id"] != run_id or state["seed"] != args.training_seed):
        raise ValueError("Intermediate checkpoint metadata does not match this SAC run.")
    directories = {"bc": args.pipeline_dir / "bc",
                   f"sac_{args.checkpoint_step}": intermediate, "sac_final": run_dir}
    sources = {label: policy_source(directory / "model.zip", directory / "vec_normalize.pkl")
               for label, directory in directories.items()}
    # Scheduling can change on resume without changing the scientific
    # comparison. Thread count remains part of the numerical configuration.
    config = {key: str(value) if isinstance(value, Path) else value
              for key, value in vars(args).items() if key not in ("resume", "workers")}
    config["sources"] = sources
    config["selection_rule"] = SELECTION_RULE
    config["evaluator_sha256"] = policy_source(source_file("robobutler.evaluation.policy_evaluation"),
                                               source_file("robobutler.evaluation.placement_diagnostics"))
    config_path = args.output_dir / "comparison_config.json"
    if args.output_dir.exists() and any(args.output_dir.iterdir()):
        saved_config = read_json(config_path) if config_path.is_file() else None
        if saved_config is not None:
            saved_config.pop("workers", None)
        if not args.resume or saved_config != config:
            raise ValueError("Output is not empty. Use a new directory or --resume with identical inputs/code.")
    else:
        args.output_dir.mkdir(parents=True, exist_ok=True)
        write_json(config_path, config)

    write_json(args.output_dir / "execution_settings.json", {"workers": args.workers,
                                                             "torch_threads": args.torch_threads})
    validation = evaluate_split(sources, args, "validation")
    # Selection happens BEFORE reading new test results. A higher test reward
    # must not retroactively determine which checkpoint was called best.
    winner = max(sources, key=lambda label: selection_score(validation[label]))
    selected_dir = args.output_dir / "selected"
    selected_dir.mkdir(exist_ok=True)
    shutil.copy2(sources[winner]["model_path"], selected_dir / "model.zip")
    shutil.copy2(sources[winner]["normalization_path"], selected_dir / "vec_normalize.pkl")
    selection = {"selected_policy": winner, "selection_rule": SELECTION_RULE,
                 "validation_start_seed": args.validation_seed,
                 "validation_episodes": args.validation_episodes,
                 "policy": validation[winner]["policy"],
                 "validation_scores": {label: list(selection_score(validation[label])) for label in sources},
                 "candidate_scope": "BC, retained intermediate checkpoint, final; not every historical checkpoint",
                 "selected_directory": str(selected_dir)}
    write_json(selected_dir / "selection.json", selection)
    write_json(selected_dir / "evaluation.json", validation[winner])
    logging.info("Validation-selected policy: %s; original best/ is unchanged.", winner)

    test = evaluate_split(sources, args, "test")
    result = {"status": "completed", "environment": environment, "selection": selection,
              "test_start_seed": args.seed, "test_episodes_per_policy": args.num_episodes,
              "validation": {label: validation[label] for label in sources},
              "test": {label: test[label] for label in sources},
              "paired_vs_bc": {label: paired_comparison(test["bc"], test[label])
                               for label in sources if label != "bc"},
              "paired_vs_selected": {label: paired_comparison(test[winner], test[label])
                                     for label in sources if label != winner},
              "limitations": ["One SAC training seed, not a multi-training-seed benchmark.",
                              "Placement times are conditional on final successful episodes.",
                              "Failure phases are geometric diagnostics, not proven causes.",
                              "Validation starts determine checkpoint selection; test starts are separate."]}
    write_json(args.output_dir / "comparison_results.json", result)
    return result


def main():
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    try:
        run_comparison(parse_args())
    except (ValueError, OSError, RuntimeError) as error:
        logging.error("%s", error)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
