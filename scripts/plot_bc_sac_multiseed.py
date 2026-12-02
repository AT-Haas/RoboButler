"""Combine matched BC-SAC runs; plot individual training seeds and mean ± SD.

Example, from the repository root:
python scripts/plot_bc_sac_multiseed.py --pipeline-dirs out/repro_seed0 out/repro_seeds_1_2 --output-dir out/repro_three_seed_report

For independent demo -> BC -> SAC runs, add --full-pipeline and list their SAC seeds.
"""

import argparse
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import EngFormatter, PercentFormatter
import numpy as np


# These values must agree before we interpret differences as training-seed
# variability. The BC policy, normalization and demonstrations are shared.
TRAINING_KEYS = (
    "model_type", "num_envs", "environment_seed_scheme", "use_single_object",
    "warmstart", "bc_model_sha256", "bc_normalization_sha256", "demo_sha256",
    "demo_ratio", "bc_weight", "actor_lr_scale", "actor_update", "bc_anchor_steps",
    "critic_warmup_steps", "entropy_coef", "frozen_normalization", "norm_reward",
    "total_timesteps", "checkpoint_freq",
)
SEED_COLORS = ("#4477aa", "#ee7733", "#228833", "#aa3377", "#66ccee")


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def hash_file(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def protocol(metrics):
    return (metrics["start_seed"], metrics["num_episodes"], metrics.get("deterministic"),
            metrics.get("success_definition"))


def check_episodes(metrics):
    episodes = metrics.get("episodes", [])
    expected = list(range(metrics["start_seed"], metrics["start_seed"] + metrics["num_episodes"]))
    if [episode["seed"] for episode in episodes] != expected:
        raise ValueError("Evaluation episode rows do not match the declared start seeds.")
    if sum(bool(episode["success"]) for episode in episodes) != metrics["success_count"]:
        raise ValueError("Evaluation success counts do not match the episode rows.")
    if any(episode["steps"] != 200 for episode in episodes):
        raise ValueError("Expected the same 200-step horizon for every evaluation episode.")


def per_seed_statistics(values):
    """Sample SD is across seed-level metrics, never across pooled episodes."""
    available = [float(value) for value in values if value is not None]
    if not available:
        return {"mean": None, "sample_sd": None, "n": 0}
    return {"mean": float(np.mean(available)),
            "sample_sd": float(np.std(available, ddof=1)) if len(available) > 1 else None,
            "n": len(available)}


def collect(pipeline_dirs, expected_seeds):
    reports = []
    per_seed = {}
    training_reference = None
    experiment_reference = None
    baseline = None
    checkpoint_names = None
    for pipeline in pipeline_dirs:
        pipeline = pipeline.resolve()
        report_path = pipeline / "pipeline_results.json"
        report = read_json(report_path)
        if report["status"] != "completed":
            raise ValueError(f"Pipeline is not complete: {pipeline}")
        config = read_json(pipeline / "pipeline_config.json")
        if config.get("bc_weights") is not None:
            raise ValueError("This report compares training seeds of one fixed BC-weight configuration, not a sweep.")
        experiment = {key: config.get(key) for key in (
            "eval_freq", "eval_episodes", "eval_seed", "held_out_eval_episodes", "final_eval_seed",
            "torch_threads", "total_timesteps", "num_envs", "bc_anchor_steps", "bc_weight",
        )}
        if experiment_reference is None:
            experiment_reference = experiment
        elif experiment_reference != experiment:
            raise ValueError("Pipeline numerical settings or evaluation protocols differ.")
        candidate_bc = report.get("bc_held_out_evaluation")
        if candidate_bc is None:
            raise ValueError(f"Missing held-out BC baseline: {pipeline}")
        check_episodes(candidate_bc)
        if baseline is None:
            baseline = candidate_bc
        else:
            # The second pipeline may have recorded another copy of the same
            # baseline. Ignore path metadata, but require identical outcomes.
            first = [(row["seed"], row["success"], row["return"]) for row in baseline["episodes"]]
            second = [(row["seed"], row["success"], row["return"]) for row in candidate_bc["episodes"]]
            if protocol(baseline) != protocol(candidate_bc) or first != second:
                raise ValueError("The supposedly shared BC test results differ.")
        for item in report["sac_evaluations"]:
            seed = item["training_seed"]
            if seed not in expected_seeds:
                raise ValueError(f"Unexpected training seed {seed}; requested {expected_seeds}.")
            run_dir = pipeline / "sac" / f"sac_seed_{seed}"
            run_config = read_json(run_dir / "config.json")
            if run_config["seed"] != seed:
                raise ValueError(f"Training seed label does not match the run configuration: {run_dir}")
            reference = {key: run_config[key] for key in TRAINING_KEYS}
            if training_reference is None:
                training_reference = reference
            elif reference != training_reference:
                raise ValueError(f"Training configuration differs for seed {seed}.")
            state = read_json(run_dir / "training_state.json")
            if state["status"] != "completed" or state["num_timesteps"] != reference["total_timesteps"]:
                raise ValueError(f"Training seed {seed} has not finished its full budget.")
            if seed in per_seed and per_seed[seed]["directory"] != run_dir:
                raise ValueError(f"Training seed {seed} appears in two input pipelines.")
            row = per_seed.setdefault(seed, {"directory": run_dir, "checkpoints": {}})
            name = item["checkpoint"]
            if name in row["checkpoints"]:
                raise ValueError(f"Duplicate checkpoint {name} for training seed {seed}.")
            metrics = item["metrics"]
            check_episodes(metrics)
            if protocol(metrics) != protocol(baseline):
                raise ValueError("Held-out start seeds or success definitions differ.")
            row["checkpoints"][name] = metrics
        reports.append({"path": str(report_path), "sha256": hash_file(report_path)})
    if sorted(per_seed) != sorted(expected_seeds):
        raise ValueError(f"Expected complete seeds {expected_seeds}, found {sorted(per_seed)}.")
    for seed, row in per_seed.items():
        names = set(row["checkpoints"])
        if checkpoint_names is None:
            checkpoint_names = names
        elif names != checkpoint_names:
            raise ValueError(f"Training seed {seed} has different evaluated checkpoints.")
    if checkpoint_names != {"best", "final"}:
        raise ValueError("This report expects validation-selected ('best') and final checkpoints for each seed.")
    return per_seed, baseline, training_reference, experiment_reference, reports


def collect_full_pipeline(pipeline_dirs, expected_seeds):
    """Keep each BC baseline paired with the SAC run it initialized."""
    if len(pipeline_dirs) != len(expected_seeds):
        raise ValueError("Full-pipeline mode requires one directory per independent run.")
    runs, sources, replicas = {}, [], []
    reference = None
    baseline = None
    used_bc_seeds, used_demo_seeds, used_datasets = set(), set(), set()
    fingerprints = {"bc_model_sha256", "bc_normalization_sha256", "demo_sha256"}
    for pipeline in pipeline_dirs:
        pipeline = pipeline.resolve()
        config = read_json(pipeline / "pipeline_config.json")
        if config.get("num_seeds") != 1 or config.get("demo_dir") or config.get("bc_dir"):
            raise ValueError("Full-pipeline runs must each generate their own demos and BC model, with one SAC seed.")
        seed = config["start_seed"]
        if seed not in expected_seeds or seed in runs:
            raise ValueError(f"Unexpected or duplicate pipeline seed: {seed}")
        # Reuse the existing completion, checkpoint and evaluation checks. Only
        # the demonstration dataset and BC checkpoint may differ between runs.
        local, bc, training, evaluation, reports = collect([pipeline], [seed])
        bc_metrics = read_json(pipeline / "bc/bc_metrics.json")
        demos = read_json(pipeline / "demos/manifest.json")
        if bc_metrics["status"] != "completed" or demos["status"] != "completed":
            raise ValueError(f"An upstream pipeline stage is incomplete: {pipeline}")
        if (bc_metrics["seed"] != config["bc_seed"]
                or demos["start_seed"] != config["demo_seed"]
                or demos["num_requested_episodes"] != config["num_demos"]
                or bc_metrics["requested_epochs"] != config["bc_epochs"]
                or bc_metrics["dataset_sha256"] != training["demo_sha256"]):
            raise ValueError(f"Demo/BC provenance does not match the pipeline configuration: {pipeline}")
        bc_settings = {key: bc_metrics[key] for key in (
            "requested_epochs", "policy_std", "learning_rate", "batch_size", "torch_threads",
            "normalization", "loss", "versions", "source_sha256",
        )}
        demo_settings = {key: demos[key] for key in (
            "num_requested_episodes", "action_noise_std", "max_episode_steps", "controller_config",
            "environment", "versions", "source_sha256",
        )}
        common_training = {key: value for key, value in training.items() if key not in fingerprints}
        settings = (common_training, evaluation, bc_settings, demo_settings, config["min_bc_success"])
        if reference is None:
            reference, baseline = settings, bc
        elif settings != reference or protocol(bc) != protocol(baseline):
            raise ValueError("Full-pipeline numerical settings, stage code or evaluation protocols differ.")
        demo_seeds = set(range(demos["start_seed"], demos["start_seed"] + demos["num_attempted_episodes"]))
        if (config["bc_seed"] in used_bc_seeds or demo_seeds & used_demo_seeds
                or training["demo_sha256"] in used_datasets):
            raise ValueError("Full-pipeline replicas must have distinct BC seeds and non-overlapping demo seeds/datasets.")
        used_bc_seeds.add(config["bc_seed"])
        used_demo_seeds.update(demo_seeds)
        used_datasets.add(training["demo_sha256"])
        local[seed]["checkpoints"]["bc"] = bc
        runs.update(local)
        sources.extend(reports)
        replicas.append({"directory": str(pipeline), "training_seed": seed,
                         "bc_seed": config["bc_seed"], "demo_start_seed": config["demo_seed"],
                         "demo_success_count": demos["success_count"],
                         "demo_attempted_count": demos["num_attempted_episodes"],
                         "fingerprints": {key: training[key] for key in sorted(fingerprints)},
                         "bc_metrics_sha256": hash_file(pipeline / "bc/bc_metrics.json"),
                         "demo_manifest_sha256": hash_file(pipeline / "demos/manifest.json")})
    if sorted(runs) != sorted(expected_seeds):
        raise ValueError(f"Expected complete pipeline seeds {expected_seeds}, found {sorted(runs)}.")
    training, evaluation, bc_settings, demo_settings, threshold = reference
    stages = {"bc": bc_settings, "demonstrations": demo_settings, "min_bc_success": threshold}
    return runs, baseline, training, evaluation, sources, replicas, stages


def learning_data(runs):
    per_seed = {}
    validation_protocol = None
    for seed, run in sorted(runs.items()):
        points = {}
        for path in sorted(run["directory"].glob("evaluation_*.json")):
            step_string = path.stem.removeprefix("evaluation_")
            if not step_string.isdigit():
                continue
            metrics = read_json(path)
            check_episodes(metrics)
            if validation_protocol is None:
                validation_protocol = protocol(metrics)
            elif protocol(metrics) != validation_protocol:
                raise ValueError("Validation curves use different start sets or success definitions.")
            points[int(step_string)] = metrics
        if not points:
            raise ValueError(f"No validation curve exists for training seed {seed}.")
        per_seed[seed] = points
    steps = sorted(set.intersection(*(set(points) for points in per_seed.values())))
    if not steps:
        raise ValueError("No common training steps; points are not interpolated.")
    if any(set(points) != set(steps) for points in per_seed.values()):
        print("Warning: curves include only shared measured training steps; no interpolation was used.")
    curves = []
    for step in steps:
        rates = [points[step]["success_rate"] for points in per_seed.values()]
        returns = [points[step]["mean_return"] for points in per_seed.values()]
        curves.append({"step": step, "success_rate": per_seed_statistics(rates),
                       "raw_return": per_seed_statistics(returns)})
    return per_seed, curves, validation_protocol


def shared_bc_replica(pipeline_dirs, training):
    """Locate the single BC run reused by a shared-checkpoint experiment."""
    shared = None
    for pipeline in pipeline_dirs:
        config = read_json(pipeline / "pipeline_config.json")
        bc_dir = Path(config["bc_dir"]) if config.get("bc_dir") else pipeline / "bc"
        path = bc_dir.resolve() / "bc_metrics.json"
        metrics = read_json(path)
        if (metrics["status"] != "completed"
                or metrics["dataset_sha256"] != training["demo_sha256"]
                or hash_file(bc_dir / "model.zip") != training["bc_model_sha256"]
                or hash_file(bc_dir / "vec_normalize.pkl") != training["bc_normalization_sha256"]):
            raise ValueError(f"BC history does not belong to the shared checkpoint: {path}")
        if shared is not None and metrics != shared[1]:
            raise ValueError("The shared BC checkpoint has inconsistent training histories.")
        shared = (path, metrics)
    path, metrics = shared
    return {"directory": str(path.parent.parent), "bc_seed": metrics["seed"], "bc_metrics_path": str(path)}


def bc_learning_data(replicas):
    """Use measured common epochs; never extend an early-stopped run."""
    per_seed = {}
    for replica in replicas:
        path = Path(replica.get("bc_metrics_path") or Path(replica["directory"]) / "bc/bc_metrics.json")
        metrics = read_json(path)
        seed = replica["bc_seed"]
        history = metrics["history"]
        if metrics["seed"] != seed or seed in per_seed:
            raise ValueError(f"BC history has an unexpected or duplicate seed: {path}")
        if not history or [row["epoch"] for row in history] != list(range(1, len(history) + 1)):
            raise ValueError(f"BC history must contain consecutive recorded epochs: {path}")
        for row in history:
            values = [row["train_loss"], row["validation_loss"]]
            if not all(np.isfinite(value) and value >= 0 for value in values):
                raise ValueError(f"BC history contains invalid losses: {path}")
        if metrics["best_epoch"] not in range(1, len(history) + 1):
            raise ValueError(f"Selected BC epoch is missing from its history: {path}")
        per_seed[seed] = {"history": history, "best_epoch": metrics["best_epoch"],
                          "metrics_path": str(path.resolve()), "metrics_sha256": hash_file(path)}
    common_epochs = min(len(row["history"]) for row in per_seed.values())
    curves = []
    for index in range(common_epochs):
        point = {"epoch": index + 1}
        for metric in ("train_loss", "validation_loss"):
            point[metric] = per_seed_statistics([row["history"][index][metric] for row in per_seed.values()])
        curves.append(point)
    return per_seed, curves


def save(figure, output, name):
    figure.savefig(output / name, dpi=180, bbox_inches="tight")
    plt.close(figure)
    print(output / name)


def style(axis):
    axis.grid(alpha=0.22)
    axis.spines[["top", "right"]].set_visible(False)
    axis.set_axisbelow(True)


def plot_learning(per_seed, curves, output, full_pipeline=False, scratch=False):
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 6), layout="constrained")
    title = "Full-pipeline variability" if full_pipeline else "SAC fine-tuning"
    if scratch:
        title = "SAC from scratch"
    multiple_runs = len(per_seed) > 1
    subtitle = "individual runs and mean ± sample SD" if multiple_runs else "one training seed"
    figure.suptitle(f"{title}: {subtitle}", fontweight="bold")
    steps = [point["step"] for point in curves]
    for index, (seed, points) in enumerate(sorted(per_seed.items())):
        color = SEED_COLORS[index % len(SEED_COLORS)]
        axes[0].plot(steps, [points[step]["success_rate"] for step in steps], color=color,
                     alpha=0.55, linewidth=1.2, marker="o", markersize=3, label=f"Seed {seed}")
        axes[1].plot(steps, [points[step]["mean_return"] for step in steps], color=color,
                     alpha=0.55, linewidth=1.2, marker="o", markersize=3)
    for metric, axis in zip(("success_rate", "raw_return"), axes):
        mean = np.asarray([row[metric]["mean"] for row in curves])
        if multiple_runs:
            sd = np.asarray([row[metric]["sample_sd"] for row in curves])
            lower, upper = mean - sd, mean + sd
            if metric == "success_rate":
                lower, upper = np.clip(lower, 0, 1), np.clip(upper, 0, 1)
            axis.fill_between(steps, lower, upper, color="#136d72", alpha=0.15)
            axis.plot(steps, mean, color="#136d72", linewidth=2.5, label="Mean ± 1 sample SD")
        style(axis)
    axes[0].set(ylabel="Validation placement rate", ylim=(-0.04, 1.06))
    axes[0].yaxis.set_major_formatter(PercentFormatter(1))
    axes[0].legend(frameon=False, fontsize=8, loc="lower left", ncol=4, bbox_to_anchor=(0, 1.01))
    xlabel = "SAC environment steps per pipeline run" if full_pipeline else "Online environment steps per training seed"
    axes[1].set(ylabel="Mean raw episode return", xlabel=xlabel)
    axes[1].xaxis.set_major_formatter(EngFormatter())
    caption = ("Spread includes new demonstrations, BC and SAC training; ±1 sample SD (not a confidence interval)."
               if full_pipeline else
               "Shaded spread is across trained seeds, not a confidence interval; success bands are bounded at 0–100%.")
    if not multiple_runs:
        caption = "One training seed; no across-seed standard deviation is available. Points are measured checkpoint evaluations."
    figure.supxlabel(caption, fontsize=8)
    save(figure, output, "learning_curves_mean_sd.png" if multiple_runs else "learning_curves.png")


def plot_bc_learning(per_seed, curves, output):
    figure, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 6), layout="constrained")
    multiple_runs = len(per_seed) > 1
    title = ("Behavior cloning: imitation loss on demonstration episodes" if multiple_runs else
             "Behavior cloning: one shared training run")
    figure.suptitle(title, fontweight="bold")
    for index, (seed, run) in enumerate(sorted(per_seed.items())):
        color = SEED_COLORS[index % len(SEED_COLORS)]
        epochs = [row["epoch"] for row in run["history"]]
        for metric, axis in zip(("train_loss", "validation_loss"), axes):
            axis.plot(epochs, [row[metric] for row in run["history"]], color=color,
                      alpha=0.55, linewidth=1.2, label=f"BC seed {seed}" if axis is axes[0] else None)
        best = run["history"][run["best_epoch"] - 1]
        axes[1].scatter(best["epoch"], best["validation_loss"], marker="*", color=color,
                        s=85, zorder=4, label="Selected BC epoch" if index == 0 else None)
    epochs = [row["epoch"] for row in curves]
    for metric, axis in zip(("train_loss", "validation_loss"), axes):
        mean = np.asarray([row[metric]["mean"] for row in curves])
        lower = mean
        if multiple_runs:
            sd = np.asarray([row[metric]["sample_sd"] for row in curves])
            lower, upper = np.maximum(mean - sd, 0), mean + sd
            axis.fill_between(epochs, lower, upper, color="#136d72", alpha=0.15)
            axis.plot(epochs, mean, color="#136d72", linewidth=2.5, label="Mean ± 1 sample SD")
        # Positive losses benefit from a log scale; retain valid zero losses
        # on a linear scale rather than silently replacing their values.
        if lower.min() > 0 and all(row[metric] > 0 for run in per_seed.values() for row in run["history"]):
            axis.set_yscale("log")
        label = "Training imitation loss" if metric == "train_loss" else "Validation imitation loss"
        if axis.get_yscale() == "log":
            label += " (log scale)"
        axis.set_ylabel(label)
        style(axis)
    axes[1].set_xlabel("BC epoch")
    axes[0].legend(frameon=False, fontsize=8, ncol=4, loc="lower left", bbox_to_anchor=(0, 1.01))
    handles, labels = axes[1].get_legend_handles_labels()
    axes[1].legend(handles[:1], labels[:1], frameon=False, fontsize=8, loc="upper right")
    caption = (f"Mean/SD use common epochs 1–{epochs[-1]} (n={len(per_seed)}); individual curves retain their recorded tails."
               if multiple_runs else
               "One BC training run shared by the SAC seeds; no across-run BC standard deviation is available.")
    figure.supxlabel(caption, fontsize=8)
    filename = "bc_learning_curves_mean_sd.png" if multiple_runs else "bc_learning_curves.png"
    save(figure, output, filename)
    return filename


def aggregate_outcomes(runs, checkpoints=("best", "final")):
    groups = {}
    for checkpoint in checkpoints:
        metrics = [run["checkpoints"][checkpoint] for _, run in sorted(runs.items())]
        groups[checkpoint] = {
            "success_rate": per_seed_statistics([row["success_rate"] for row in metrics]),
            "mean_raw_return": per_seed_statistics([row["mean_return"] for row in metrics]),
            "mean_placement_seconds_successes_only": per_seed_statistics([
                row.get("mean_placement_seconds_successes_only") for row in metrics
            ]),
            "per_seed": [{"training_seed": seed, "success_count": row["success_count"],
                          "num_episodes": row["num_episodes"], "success_rate": row["success_rate"],
                          "mean_return": row["mean_return"], "policy": row.get("policy"),
                          "placement_seconds": row.get("mean_placement_seconds_successes_only"),
                          "failure_counts": row.get("failure_counts", {})}
                         for (seed, _), row in zip(sorted(runs.items()), metrics)],
        }
    return groups


def plot_outcomes(groups, baseline, output, full_pipeline=False, scratch=False):
    figure, axes = plt.subplots(1, 3, figsize=(10, 4.4), sharey=True, layout="constrained")
    multiple_runs = len(groups["best"]["per_seed"]) > 1
    title = ("Held-out performance: dots are training seeds; diamonds are mean ± SD" if multiple_runs else
             "Held-out performance: one training seed")
    figure.suptitle(title, fontsize=11, fontweight="bold")
    # Validation selection can retain the initial actor if fine-tuning never
    # improves its score. Make this visible instead of implying SAC succeeded.
    retained_bc_seeds = []
    for row in groups["best"]["per_seed"]:
        policy = row.get("policy") or {}
        if policy.get("num_timesteps") == 0 and not scratch:
            retained_bc_seeds.append(str(row["training_seed"]))
    selected_label = "Validation-selected"
    if retained_bc_seeds:
        selected_label += "\n(BC retained: seeds " + ", ".join(retained_bc_seeds) + ")"
    labels = ("BC per pipeline" if full_pipeline else "Shared BC", selected_label, "Final SAC")
    group_names = ("bc", "best", "final")
    if scratch:
        labels = (selected_label, "Final SAC")
        group_names = ("best", "final")
    specifications = (
        ("success_rate", "success_rate", "success_rate", "Placement rate", 100),
        ("mean_placement_seconds_successes_only", "placement_seconds", "mean_placement_seconds_successes_only", "Simulated seconds (successes only)", 1),
        ("mean_raw_return", "mean_return", "mean_return", "Mean raw episode return", 1),
    )
    for axis, (key, seed_key, base_key, title, scale) in zip(axes, specifications):
        style(axis)
        axis.set_title(title, fontsize=10)
        for group_index, name in enumerate(group_names):
            if name == "bc" and not full_pipeline:
                base_value = baseline.get(base_key)
                if base_value is not None:
                    axis.scatter(scale * base_value, 0, color="#626975", marker="s", s=35)
                continue
            group = groups[name]
            for index, row in enumerate(group["per_seed"]):
                value = row[seed_key]
                if value is None:
                    continue
                offset = (index - (len(group["per_seed"]) - 1) / 2) * 0.14
                axis.scatter(scale * value, group_index + offset, s=24, color=SEED_COLORS[index % len(SEED_COLORS)],
                             label=f"Seed {row['training_seed']}" if name == "best" else None, zorder=3)
            mean, sd = group[key]["mean"], group[key]["sample_sd"]
            if mean is not None and multiple_runs:
                axis.errorbar(scale * mean, group_index, xerr=None if sd is None else scale * sd,
                              fmt="D", color="#136d72", capsize=4, markersize=5, zorder=4)
            if key == "mean_placement_seconds_successes_only" and group[key]["n"] != len(group["per_seed"]):
                axis.annotate(f"{group[key]['n']} seeds with successes", (0.02, group_index),
                              xycoords=("axes fraction", "data"), fontsize=7)
        axis.set_yticks(range(len(labels)), labels)
        axis.set_ylim(len(labels) - 0.5, -0.5)
    axes[0].set_xlim(0, 104)
    axes[0].xaxis.set_major_formatter(PercentFormatter(100))
    axes[0].legend(frameon=False, fontsize=8, loc="lower left", ncol=3)
    axes[1].set_xlim(left=0)
    caption = ("Sample SD is across independent demo + BC + SAC runs (ddof=1); dots identify the SAC training seeds."
               if full_pipeline else
               "Sample SD is across seed-level metrics (ddof=1). Shared BC is one fixed baseline, not three runs.")
    if scratch:
        caption = "Sample SD is across scratch training seeds (ddof=1), not across pooled evaluation episodes."
    if not multiple_runs:
        caption = "One training seed; no across-seed SD. Placement times include successful episodes only."
    figure.supxlabel(caption, fontsize=8)
    save(figure, output, "held_out_mean_sd.png" if multiple_runs else "held_out.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline-dirs", type=Path, nargs="+", required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+", default=[0, 1, 2])
    parser.add_argument("--full-pipeline", action="store_true",
                        help="Include independently regenerated demonstrations and BC models in the measured variability.")
    parser.add_argument("--bc-only", action="store_true",
                        help="Add the BC figure and update report data without redrawing the SAC figures.")
    args = parser.parse_args()
    if len(args.seeds) < 2 or len(set(args.seeds)) != len(args.seeds):
        parser.error("Provide at least two distinct training seeds to estimate sample SD.")
    try:
        if args.full_pipeline:
            runs, baseline, training, evaluation, sources, replicas, stages = collect_full_pipeline(args.pipeline_dirs, args.seeds)
        else:
            runs, baseline, training, evaluation, sources = collect(args.pipeline_dirs, args.seeds)
            replicas = [shared_bc_replica(args.pipeline_dirs, training)]
        bc_points, bc_curves = bc_learning_data(replicas)
        points, curves, validation = learning_data(runs)
        checkpoints = ("bc", "best", "final") if args.full_pipeline else ("best", "final")
        groups = aggregate_outcomes(runs, checkpoints)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        if not args.bc_only:
            plot_learning(points, curves, args.output_dir, args.full_pipeline)
            plot_outcomes(groups, baseline, args.output_dir, args.full_pipeline)
        bc_filename = plot_bc_learning(bc_points, bc_curves, args.output_dir)
        report = {
            "status": "completed", "training_seeds": sorted(runs), "sample_sd_ddof": 1,
            "scope": "SAC fine-tuning variability with one shared BC checkpoint and demonstration dataset",
            "training_config": training, "evaluation_config": evaluation, "source_reports": sources,
            "validation_protocol": validation, "held_out_protocol": protocol(baseline),
            "learning_curves": curves, "held_out": groups,
            "bc_learning_curves": bc_curves, "bc_learning_plot": bc_filename,
            "bc_selected_epochs": {str(seed): row["best_epoch"] for seed, row in sorted(bc_points.items())},
            "bc_history_sources": [{"seed": seed, "path": row["metrics_path"], "sha256": row["metrics_sha256"]}
                                   for seed, row in sorted(bc_points.items())],
            "limitations": [f"Only {len(runs)} training seeds provide limited evidence about training variability.",
                            "Across-seed SD is not an episode-level confidence interval or SEM.",
                            "Placement times are conditional on successful episodes.",
                            "Validation-selected checkpoints can occur at different training steps."]}
        if args.full_pipeline:
            report["scope"] = "Joint demonstration-generation, BC and SAC variability across independent pipeline runs"
            report["pipeline_replicates"] = replicas
            report["pipeline_stage_config"] = stages
            report["limitations"].append("Joint pipeline variability does not isolate the contribution of each stage.")
        else:
            report["shared_bc"] = baseline
            report["limitations"].append("The SAC seeds share one BC history; no across-run BC SD is estimated.")
        report["limitations"].append("BC curves measure imitation loss, not placement success. Training loss averages batches during the epoch; validation loss uses the end-of-epoch actor.")
        (args.output_dir / "multiseed_results.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(args.output_dir / "multiseed_results.json")
    except (OSError, KeyError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
