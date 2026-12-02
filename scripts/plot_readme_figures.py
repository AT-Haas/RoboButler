"""Draw the README figures.

    python scripts/plot_readme_figures.py                                    # from results/data
    python scripts/plot_readme_figures.py --runs-dir out --output-dir out/figures

Without --runs-dir the figures are drawn from the copies in results/data. With it,
they are drawn from fresh runs that use the directory names of the README commands.
Needs only NumPy and Matplotlib.
"""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import PercentFormatter
import numpy as np

INK = "#1f2328"
MUTED = "#57606a"
GRID = "#e6e8eb"
RUN = "#6e7781"
MEAN = "#009199"       # BC + SAC and run means
SCRATCH = "#d95f1c"    # SAC from scratch
NO_BC = "#7f5fbf"      # BC-weight ablation without the BC term
ROLLOUT_SEED = 900052

plt.rcParams.update({"font.size": 10, "axes.edgecolor": MUTED, "axes.labelcolor": INK,
                     "xtick.color": MUTED, "ytick.color": INK})


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def clean_axes(ax, grid_axis="both"):
    ax.grid(axis=grid_axis, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)


def validation_curves(pipeline_dir):
    """Rows of [online steps, successes, episodes, mean return] per SAC seed."""
    curves = {}
    for run in sorted((pipeline_dir / "sac").glob("sac_seed_*")):
        rows = []
        for path in run.glob("evaluation_*.json"):
            m = read_json(path)
            rows.append([m["policy"]["num_timesteps"], m["success_count"], m["num_episodes"], m["mean_return"]])
        curves[str(read_json(run / "config.json")["seed"])] = sorted(rows)
    return curves


def load_published(data_dir):
    return {
        "pipelines": read_json(data_dir / "full_pipeline_results.json"),
        "scratch": read_json(data_dir / "scratch_sac_results.json"),
        "ablation": read_json(data_dir / "bc_weight_ablation_curves.json"),
        "curves": read_json(data_dir / "learning_curves.json"),
        "rollouts": {name: data_dir / "rollouts" / f"seed_{ROLLOUT_SEED}_{name}.npz" for name in ("bc", "bc_sac")},
    }


def load_runs(runs_dir):
    first = runs_dir / "full_pipeline_rep0"
    bc_sac = {}
    for rep in range(3):
        bc_sac.update(validation_curves(runs_dir / f"full_pipeline_rep{rep}"))
    scratch = {}
    for run in sorted((runs_dir / "sac_scratch_report" / "validation").glob("sac_seed_*")):
        rows = []
        for path in run.glob("evaluation_*.json"):
            m = read_json(path)
            rows.append([m["policy"]["num_timesteps"], m["success_count"], m["num_episodes"], m["mean_return"]])
        scratch[run.name.split("_")[-1]] = sorted(rows)
    return {
        "pipelines": read_json(runs_dir / "full_pipeline_report" / "multiseed_results.json"),
        "scratch": read_json(runs_dir / "sac_scratch_report" / "scratch_results.json"),
        "ablation": {"bc_weight_10": validation_curves(runs_dir / "anchor_w10"),
                     "bc_weight_0": validation_curves(runs_dir / "anchor_w0")},
        "curves": {"bc_sac": bc_sac, "sac_scratch": scratch},
        "rollouts": {"bc": first / "bc_held_out_traces" / f"seed_{ROLLOUT_SEED}.npz",
                     "bc_sac": first / "sac" / "sac_seed_3" / "best_held_out_traces" / f"seed_{ROLLOUT_SEED}.npz"},
    }


def summary(data, output):
    pipelines, scratch = data["pipelines"], data["scratch"]
    start, episodes = pipelines["held_out_protocol"][:2]
    held_out = pipelines["held_out"]
    by_checkpoint = {}
    for item in scratch["sac_evaluations"]:
        m = item["metrics"]
        if (m["start_seed"], m["num_episodes"]) != (start, episodes):
            raise ValueError("Scratch SAC was evaluated on different held-out starts.")
        by_checkpoint.setdefault(item["checkpoint"], {})[item["training_seed"]] = (
            m["success_rate"], m["mean_placement_seconds_successes_only"])
    rows = [(label, color, {r["training_seed"]: (r["success_rate"], r["placement_seconds"])
                            for r in held_out[key]["per_seed"]})
            for key, label, color in (("bc", "BC only\nno online steps", RUN),
                                      ("best", "BC + SAC\n100k online steps", MEAN))]
    rows.append(("SAC from scratch\n400k online steps", SCRATCH, by_checkpoint["final"]))
    offsets = (-0.15, 0.0, 0.15)

    fig, axes = plt.subplots(1, 2, figsize=(10, 3.2), sharey=True)
    fig.subplots_adjust(left=0.145, right=0.865, top=0.73, bottom=0.17, wspace=0.3)
    for column, ax in enumerate(axes):
        clean_axes(ax, "x")
        ax.spines["left"].set_visible(False)
        ax.tick_params(axis="y", length=0)
        ax.axvline(0, color=MUTED, linewidth=1, zorder=3)
        for y, (_, color, runs) in enumerate(rows):
            placed = [(i, pair[column]) for i, (_, pair) in enumerate(sorted(runs.items())) if pair[column] is not None]
            mean = np.mean([value for _, value in placed])
            ax.barh(y, mean, height=0.62, color=color, zorder=2)
            for i, value in placed:
                ax.scatter(value, y + offsets[i], s=30, facecolor="white", edgecolor=INK, linewidth=1.2, zorder=4)
            missing = len(placed) < len(runs)
            ax.annotate(f"{100 * mean:.1f} %" if column == 0 else f"{mean:.2f} s", (1, y),
                        xycoords=("axes fraction", "data"), xytext=(8, 2 if missing else 0),
                        textcoords="offset points", va="bottom" if missing else "center", color=INK)
            if missing:
                ax.annotate(f"{len(placed)} of {len(runs)} runs placed", (1, y), xycoords=("axes fraction", "data"),
                            xytext=(8, -2), textcoords="offset points", va="top", fontsize=8.5, color=MUTED)
    axes[0].set_ylim(len(rows) - 0.5, -0.5)
    axes[0].set_yticks(range(len(rows)))
    axes[0].set_yticklabels([label for label, _, _ in rows])
    axes[0].set_xlim(-0.03, 1.03)
    axes[0].set_xticks(np.linspace(0, 1, 6))
    axes[0].xaxis.set_major_formatter(PercentFormatter(1.0, decimals=0))
    axes[0].set_title("Stable placement rate", loc="left", fontsize=10.5, color=INK)
    axes[1].set_xlim(-0.24, 8.3)
    axes[1].set_title("Time to placement (successful episodes)", loc="left", fontsize=10.5, color=INK)
    axes[1].set_xlabel("simulated seconds", color=MUTED, fontsize=9)
    fig.suptitle(f"Held-out evaluation on {episodes} unseen start states",
                 fontsize=12, fontweight="bold", color=INK, x=0.02, y=0.97, ha="left")
    fig.text(0.02, 0.86, "Bars show the mean of 3 training runs, dots the single runs.",
             fontsize=9, color=MUTED, ha="left")
    fig.savefig(output / "summary_held_out.png", dpi=200)


def curve_panels(groups, xmax, output):
    """Validation placement rate and return over training, mean ± SD band and single runs."""
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.7), sharex=True)
    for ax, (column, title) in zip(axes, ((1, "Validation placement rate"), (3, "Validation return"))):
        clean_axes(ax)
        for runs, _, color in groups:
            seeds = sorted(runs, key=int)
            steps = [row[0] for row in runs[seeds[0]]]
            if any([row[0] for row in runs[s]] != steps for s in seeds):
                raise ValueError("Runs were evaluated at different steps.")
            values = np.array([[row[column] / (row[2] if column == 1 else 1) for row in runs[s]] for s in seeds])
            mean, sd = values.mean(axis=0), values.std(axis=0, ddof=1)
            low, high = mean - sd, mean + sd
            if column == 1:
                low, high = np.clip(low, 0, 1), np.clip(high, 0, 1)
            for run in values:
                ax.plot(steps, run, color=color, linewidth=0.8, alpha=0.35, zorder=2)
            ax.fill_between(steps, low, high, color=color, alpha=0.18, linewidth=0, zorder=1)
            ax.plot(steps, mean, color=color, linewidth=2.5, marker="o", markersize=4, zorder=3)
        ax.set_title(title, loc="left", fontsize=10.5, color=INK)
        ax.set_xlim(-0.02 * xmax, 1.02 * xmax)
        ticks = np.linspace(0, xmax, 5 if xmax > 100000 else 6)
        ax.set_xticks(ticks)
        ax.set_xticklabels(["0"] + [f"{t / 1000:.0f}k" for t in ticks[1:]])
        ax.set_xlabel("online SAC steps", color=MUTED, fontsize=9)
    axes[0].set_ylim(-0.04, 1.04)
    axes[0].yaxis.set_major_formatter(PercentFormatter(1.0, decimals=0))
    handles = [(Patch(color=c, alpha=0.18, linewidth=0), Line2D([], [], color=c, linewidth=2.5, marker="o", markersize=4))
               for _, _, c in groups]
    handles.append(Line2D([], [], color=RUN, linewidth=0.8, alpha=0.6))
    labels = [label for _, label, _ in groups] + ["single runs"]
    fig.legend(handles=handles, labels=labels, loc="upper left", ncol=3, frameon=False, fontsize=9,
               bbox_to_anchor=(0.015, 1.0))
    fig.tight_layout(rect=(0, 0, 1, 0.92))
    fig.savefig(output, dpi=200)


def ablation(data, output):
    runs = data["ablation"]
    curve_panels(((runs["bc_weight_10"], "BC weight 10 → 0 (default)", MEAN),
                  (runs["bc_weight_0"], "BC weight 0 (no BC loss)", NO_BC)),
                 100000, output / "bc_weight_ablation.png")


def learning(data, output):
    curves = data["curves"]
    curve_panels(((curves["bc_sac"], "BC + SAC (3 pipelines)", MEAN),
                  (curves["sac_scratch"], "SAC from scratch (3 runs)", SCRATCH)),
                 400000, output / "learning_curves.png")


def rollout(data, output):
    fig, (height, distance) = plt.subplots(2, 1, sharex=True, figsize=(10, 4.6))
    top = 0.0
    marks = []
    for name, label, color in (("bc", "BC", RUN), ("bc_sac", "BC + SAC", MEAN)):
        with np.load(data["rollouts"][name], allow_pickle=False) as arrays:
            can, eef = arrays["can_position"], arrays["eef_position"]
            success = arrays["task_success"].astype(bool) & ~arrays["grasped"].astype(bool)
            frequency = float(arrays["control_freq_hz"].item())
        seconds = np.arange(1, len(can) + 1) / frequency
        # Start of the final uninterrupted success-without-grasp streak.
        placed = len(success) - np.argmax(~success[::-1]) if success[-1] else None
        rise = 100 * (can[:, 2] - can[0, 2])
        top = max(top, rise.max())
        height.plot(seconds, rise, color=color, linewidth=2, label=label)
        distance.plot(seconds, 100 * np.linalg.norm(eef - can, axis=1), color=color, linewidth=2)
        if placed is not None:
            t = (placed + 1) / frequency
            for ax in (height, distance):
                ax.axvline(t, color=color, linestyle=":", linewidth=1.3)
            marks.append((t, label, color))
    for ax in (height, distance):
        clean_axes(ax)
    height.set_ylabel("can height (cm)")
    height.set_ylim(-1.5, top * 1.12)
    for t, label, color in marks:
        height.annotate(f"{label} placed\n{t:.2f} s", (t, top * 1.08), xytext=(4, 0), textcoords="offset points",
                        fontsize=8.5, color=color, va="top")
    distance.set_ylabel("gripper–can (cm)")
    distance.set_xlabel("simulated seconds", color=MUTED, fontsize=9)
    distance.set_xlim(0, 10)
    height.legend(frameon=False, fontsize=9, loc="upper right")
    fig.suptitle("Same held-out start for BC and BC + SAC (seed 3 pipeline)",
                 fontsize=12, fontweight="bold", color=INK, x=0.02, ha="left", y=0.98)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(output / "matched_rollout.png", dpi=200)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--data-dir", type=Path, default=Path("results/data"))
    parser.add_argument("--runs-dir", type=Path, help="Read fresh runs instead of results/data.")
    parser.add_argument("--output-dir", type=Path, default=Path("results/figures"))
    args = parser.parse_args()
    data = load_runs(args.runs_dir) if args.runs_dir else load_published(args.data_dir)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary(data, args.output_dir)
    ablation(data, args.output_dir)
    learning(data, args.output_dir)
    rollout(data, args.output_dir)
    print(f"Wrote figures to {args.output_dir}")


if __name__ == "__main__":
    main()
