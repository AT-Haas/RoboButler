"""Plot held-out placement outcomes, failure phases, and optional matched rollouts."""

import argparse
from collections import Counter
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import PercentFormatter
import numpy as np


def checkpoint_label(key, metrics):
    if key == "bc":
        return "BC"
    step = metrics.get("policy", {}).get("num_timesteps")
    if key.startswith(("sac_", "step_")) and key.split("_", 1)[1].isdigit():
        step = int(key.split("_", 1)[1])
        return f"SAC at {step:,}"
    name = "Final SAC" if key in ("final", "sac_final") else "Selected checkpoint"
    return name if step is None else f"{name} ({step:,})"


def held_out_rows(report, training_seed=None):
    """Never substitute BC validation results for an absent held-out baseline."""
    if "test" in report:
        rows = [(checkpoint_label(key, metrics), metrics) for key, metrics in report["test"].items()
                if key == "bc" or training_seed is None or
                metrics.get("policy", {}).get("training_seed") == training_seed]
    else:
        rows = []
        if report.get("bc_held_out_evaluation"):
            rows.append(("BC", report["bc_held_out_evaluation"]))
        for run in report.get("sac_evaluations", []):
            if training_seed is not None and run["training_seed"] != training_seed:
                continue
            weight = run.get("bc_weight")
            tag = f"w={weight:g}, " if weight is not None and "bc_weights" in report else ""
            name = checkpoint_label(run["checkpoint"], run["metrics"])
            rows.append((f"{name}\n{tag}seed {run['training_seed']}", run["metrics"]))
    if not rows:
        raise ValueError("No held-out policies matched the requested selection.")
    starts = {(metrics["start_seed"], metrics["num_episodes"]) for _, metrics in rows}
    if len(starts) != 1:
        raise ValueError("Selected policies do not share the same held-out start seeds.")
    return rows


def wilson(successes, count):
    z = 1.959963984540054
    rate = successes / count
    denominator = 1 + z * z / count
    center = (rate + z * z / (2 * count)) / denominator
    radius = z * math.sqrt(rate * (1 - rate) / count + z * z / (4 * count * count)) / denominator
    return max(0, center - radius), min(1, center + radius)


def save(figure, path):
    path.parent.mkdir(parents=True, exist_ok=True)
    figure.savefig(path, dpi=180, bbox_inches="tight")
    plt.close(figure)
    print(path)


def style_rows(axis, rows):
    axis.set_yticks(range(len(rows)), [label for label, _ in rows])
    axis.set_ylim(len(rows) - 0.5, -0.5)
    axis.grid(axis="x", alpha=0.24)
    axis.set_axisbelow(True)
    axis.spines[["top", "right", "left"]].set_visible(False)
    axis.tick_params(axis="y", length=0)


def plot_outcomes(rows, output):
    figure, (success, time, reward) = plt.subplots(
        1, 3, sharey=True, figsize=(10, max(3.2, 0.50 * len(rows) + 1.6)), layout="constrained",
    )
    figure.suptitle("Held-out pick-and-place performance", fontweight="bold")
    style_rows(success, rows)
    success.set(title="Stable placement rate", xlabel="95% Wilson interval over starts", xlim=(0, 122))
    success.set_xticks([0, 25, 50, 75, 100])
    success.xaxis.set_major_formatter(PercentFormatter(100, decimals=0))
    time.set(title="Time to place", xlabel="Mean simulated s (successes only)", xlim=(0, 10.4))
    reward.set(title="Raw episode return", xlabel="Mean over all starts")
    for axis in (time, reward):
        axis.grid(axis="x", alpha=0.24)
        axis.set_axisbelow(True)
        axis.spines[["top", "right", "left"]].set_visible(False)
        axis.tick_params(axis="y", left=False, labelleft=False)

    for index, (_, metrics) in enumerate(rows):
        count, successes = metrics["num_episodes"], metrics["success_count"]
        rate = 100 * successes / count
        lower, upper = metrics.get("success_rate_wilson_95") or wilson(successes, count)
        success.errorbar(rate, index, xerr=[[max(0, rate - 100 * lower)], [max(0, 100 * upper - rate)]],
                         color="#136d72", fmt="o", capsize=3)
        success.text(103, index, f"{successes}/{count}", va="center", fontsize=8)
        seconds = metrics.get("mean_placement_seconds_successes_only")
        if seconds is None:
            text = "No successes" if successes == 0 else "Not recorded"
            time.text(0.25, index, text, va="center", color="#626975", fontsize=8)
        else:
            time.scatter(seconds, index, color="#136d72")
        reward.scatter(metrics["mean_return"], index, color="#136d72")

    save(figure, output / "checkpoint_outcomes.png")


def failure_counts(metrics):
    counts = Counter(metrics.get("failure_counts") or {})
    unclassified = metrics["num_episodes"] - metrics["success_count"] - sum(counts.values())
    if unclassified > 0:
        counts["not_recorded"] += unclassified
    return counts


def plot_failures(rows, output):
    figure, axis = plt.subplots(figsize=(8.2, max(3.0, 0.52 * len(rows) + 1.9)), layout="constrained")
    figure.suptitle("Where held-out episodes fail", fontweight="bold")
    style_rows(axis, rows)
    breakdowns = [failure_counts(metrics) for _, metrics in rows]
    phases = [phase for phase, _ in sum(breakdowns, Counter()).most_common()]
    rates = np.zeros(len(rows))
    for index, phase in enumerate(phases):
        width = [100 * counts[phase] / metrics["num_episodes"]
                 for counts, (_, metrics) in zip(breakdowns, rows)]
        label = phase.replace("_", " ").capitalize()
        axis.barh(range(len(rows)), width, left=rates, label=label, color=plt.get_cmap("tab10")(index % 10))
        rates += width
    axis.set_xlim(0, min(100, max(5, 1.16 * max(rates))))
    axis.set_xlabel("Share of all held-out starts (diagnostic categories)")
    axis.xaxis.set_major_formatter(PercentFormatter(100))
    if phases:
        axis.legend(loc="lower left", bbox_to_anchor=(0, 1), ncol=min(3, len(phases)), frameon=False, fontsize=8)
    for index, rate in enumerate(rates):
        offset = 4 if rate <= 96 else -4
        axis.annotate(f"{rate:g}%", (rate, index), xytext=(offset, 0), textcoords="offset points",
                      va="center", ha="left" if offset > 0 else "right", fontsize=8)
    save(figure, output / "failure_phases.png")


def plot_trace(rows, seed, output):
    figure, (height, distance) = plt.subplots(2, 1, sharex=True, figsize=(8.4, 5.0), layout="constrained")
    figure.suptitle(f"Matched rollout: start seed {seed}", fontweight="bold")
    count = 0
    for index, (label, metrics) in enumerate(rows):
        episode = next((row for row in metrics.get("episodes", []) if row["seed"] == seed), None)
        trace = Path(episode["trace_path"]) if episode and episode.get("trace_path") else None
        if trace is None or not trace.is_file():
            continue
        with np.load(trace, allow_pickle=False) as arrays:
            can = arrays["can_position"]
            eef = arrays["eef_position"]
            # Older PickPlace traces were saved at the fixed 20 Hz control rate.
            frequency = float(arrays["control_freq_hz"].item()) if "control_freq_hz" in arrays else 20.0
        seconds = np.arange(1, len(can) + 1) / frequency
        color = plt.get_cmap("tab10")(index % 10)
        outcome = "placed" if episode["success"] else episode.get("failure_phase") or "failed"
        line_label = f"{label.replace(chr(10), ' · ')} ({outcome.replace('_', ' ')})"
        height.plot(seconds, 100 * (can[:, 2] - can[0, 2]), label=line_label, color=color)
        distance.plot(seconds, 100 * np.linalg.norm(eef - can, axis=1), color=color)
        if episode.get("placement_seconds") is not None:
            height.axvline(episode["placement_seconds"], linestyle=":", color=color, alpha=0.65)
        count += 1
    if not count:
        plt.close(figure)
        raise ValueError(f"No saved trace for start seed {seed}; record held-out traces first.")
    if count < len(rows):
        print(f"Trace for seed {seed}: only {count}/{len(rows)} policies have saved trajectories.")
    height.set_title("Dotted lines mark stable placement", loc="left", fontsize=9)
    height.set_ylabel("Can rise from first step (cm)")
    distance.set(ylabel="Gripper–can distance (cm)", xlabel="Simulated time (s)")
    for axis in (height, distance):
        axis.grid(alpha=0.24)
        axis.spines[["top", "right"]].set_visible(False)
    height.legend(frameon=False, fontsize=8, loc="upper left")
    save(figure, output / f"rollout_seed_{seed}.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True, help="comparison_results.json or pipeline_results.json")
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--training-seed", type=int, help="Filter the SAC rows; keep the shared BC baseline.")
    parser.add_argument("--trace-seed", type=int, help="Also plot the available rollouts for this held-out start seed.")
    args = parser.parse_args()
    output = args.output_dir or args.results.parent / "figures"
    try:
        report = json.loads(args.results.read_text(encoding="utf-8"))
        rows = held_out_rows(report, args.training_seed)
        plot_outcomes(rows, output)
        plot_failures(rows, output)
        if args.trace_seed is not None:
            plot_trace(rows, args.trace_seed, output)
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
