"""Plot per-seed BC→SAC validation curves and optional actor diagnostics."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import EngFormatter, PercentFormatter


def load_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def training_runs(pipeline, training_seed=None):
    paths = list(pipeline.glob("sac/sac_seed_*"))
    paths += list(pipeline.glob("variants/*/sac/sac_seed_*"))
    runs = []
    for path in sorted(paths):
        if not path.is_dir() or not (path / "config.json").is_file():
            continue
        config = load_json(path / "config.json")
        seed = config.get("seed")
        if training_seed is not None and training_seed != seed:
            continue
        weight = config.get("bc_weight")
        label = f"w={weight:g}, seed {seed}" if weight is not None else f"Seed {seed}"
        runs.append((path, label))
    if not runs:
        raise ValueError(f"No SAC runs matched under {pipeline}.")
    return runs


def validation_points(run, bc_evaluation):
    points = []
    for path in sorted(run.glob("evaluation_*.json")):
        suffix = path.stem.removeprefix("evaluation_")
        if suffix.isdigit():
            points.append((int(suffix), load_json(path)))
    points.sort(key=lambda point: point[0])
    if points and bc_evaluation is not None and points[0][0] > 0:
        # A reused BC gate is a valid step-zero point only on the same starts
        # with the same success definition as the rest of the validation run.
        definition = ("start_seed", "num_episodes", "success_definition")
        if all(bc_evaluation.get(key) == points[0][1].get(key) for key in definition):
            points.insert(0, (0, bc_evaluation))
    return points


def save(figure, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=180, bbox_inches="tight")
    plt.close(figure)
    print(path)


def style_axis(axis):
    axis.grid(alpha=0.24)
    axis.set_axisbelow(True)
    axis.spines[["top", "right"]].set_visible(False)
    axis.xaxis.set_major_formatter(EngFormatter())


def style_series(index):
    markers = ("o", "s", "^", "D", "v", "P")
    return {"color": plt.get_cmap("tab10")(index % 10), "marker": markers[index % len(markers)],
            "markersize": 3.7, "linewidth": 1.3}


def plot_learning_curves(runs, bc_evaluation, output):
    figure, (success, reward) = plt.subplots(2, 1, sharex=True, figsize=(8.6, 5.8), layout="constrained")
    figure.suptitle("BC→SAC validation by training step", fontweight="bold")
    series = 0
    episode_counts = set()
    for index, (run, label) in enumerate(runs):
        points = validation_points(run, bc_evaluation)
        if not points:
            print(f"No validation snapshots for {label}; no curve drawn.")
            continue
        steps, metrics = zip(*points)
        episode_counts.update(row["num_episodes"] for row in metrics)
        style = style_series(index)
        success.plot(steps, [row["success_rate"] for row in metrics], label=label, **style)
        reward.plot(steps, [row["mean_return"] for row in metrics], **style)
        series += 1
    if not series:
        plt.close(figure)
        raise ValueError("No recorded validation points. For new sweeps, use --record-plot-data.")
    success.set(ylabel="Stable placement rate", ylim=(-0.04, 1.06))
    success.yaxis.set_major_formatter(PercentFormatter(1))
    reward.set(ylabel="Mean raw episode return", xlabel="Online environment steps")
    for axis in (success, reward):
        style_axis(axis)
    counts = ", ".join(map(str, sorted(episode_counts)))
    success.legend(title=f"Validation episodes per point: {counts}", frameon=False,
                   fontsize=8, ncol=min(series, 3), loc="lower left", bbox_to_anchor=(0, 1.01))
    save(figure, output / "learning_curves.png")


def tensorboard_gradients(run):
    from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

    tags = {"sac": "train/sac_actor_grad_norm", "bc": "train/weighted_bc_actor_grad_norm"}
    series = {name: {} for name in tags}
    event_files = list((run / "tensorboard").rglob("events.out.tfevents.*"))
    for event_path in sorted(event_files, key=lambda path: path.stat().st_mtime_ns):
        events = EventAccumulator(str(event_path), size_guidance={"scalars": 0}).Reload()
        available = events.Tags().get("scalars", [])
        for name, tag in tags.items():
            if tag in available:
                series[name].update({entry.step: entry.value for entry in events.Scalars(tag)})
    return series


def plot_gradient_norms(runs, output):
    figure, (sac, bc) = plt.subplots(2, 1, sharex=True, figsize=(8.6, 5.8), layout="constrained")
    figure.suptitle("Actor gradient norms before the optimizer step", fontweight="bold")
    plotted = 0
    for index, (run, label) in enumerate(runs):
        series = tensorboard_gradients(run)
        if not (series["sac"] and series["bc"]):
            print(f"No saved gradient samples for {label}; omitted.")
            continue
        for key, axis in (("sac", sac), ("bc", bc)):
            x, y = zip(*sorted(series[key].items()))
            axis.plot(x, y, label=label, **style_series(index))
        plotted += 1
    if not plotted:
        plt.close(figure)
        print("No actor-gradient figure generated. Older logs do not contain both components.")
        return
    sac.set_ylabel("SAC gradient L2 norm")
    bc.set(ylabel="Weighted BC gradient L2 norm", xlabel="Logged environment steps")
    for axis in (sac, bc):
        style_axis(axis)
        # Keep weight-zero results visible instead of dropping them on a log axis.
        axis.set_yscale("symlog", linthresh=0.01)
    sac.legend(frameon=False, fontsize=8, ncol=min(plotted, 3), loc="lower left", bbox_to_anchor=(0, 1.01))
    save(figure, output / "actor_gradient_norms.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--pipeline-dir", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--training-seed", type=int, help="Plot only this training seed across variants.")
    parser.add_argument("--gradient-norms", action="store_true", help="Also read actor gradient samples from TensorBoard.")
    args = parser.parse_args()
    output = args.output_dir or args.pipeline_dir / "figures"
    try:
        runs = training_runs(args.pipeline_dir, args.training_seed)
        baseline = args.pipeline_dir / "bc_evaluation.json"
        plot_learning_curves(runs, load_json(baseline) if baseline.is_file() else None, output)
        if args.gradient_norms:
            plot_gradient_norms(runs, output)
    except (OSError, ValueError, ImportError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
