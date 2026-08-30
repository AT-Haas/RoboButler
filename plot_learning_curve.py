import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import seaborn as sns
import os
import logging

FILES = {
    "PPO 1": "./phase1_artifacts/media/learning_curve_data/PPO_5__PPO_1.csv",
    "PPO 2": "./phase1_artifacts/media/learning_curve_data/PPO_9__PPO_2.csv",
    "SAC 1": "./phase1_artifacts/media/learning_curve_data/SAC_55__SAC_1.csv",
    "SAC 2": "./phase1_artifacts/media/learning_curve_data/SAC_48__SAC_2.csv",
    "SAC 3": "./phase1_artifacts/media/learning_curve_data/SAC_63__SAC_3.csv"
}

TITLE = "Exploratory learning curves (single runs)"
X_LABEL = "Steps"
Y_LABEL = "Mean Episode Reward"
OUTPUT_FILENAME = "./phase1_artifacts/media/learning_curves.png"

SMOOTHING_STEP_HORIZON = 30_000  # For smoother visualization
X_LIMITS = (0, 1_000_000)
Y_LIMITS = (None, None)


def get_color_mapping(files_dict):
    """
    Generates a color dictionary where:
    - PPO keys get shades of Blue
    - SAC keys get shades of Red/Orange
    """
    # 1. Identify groups and sort them to ensure consistent gradient ordering
    ppo_keys = sorted([k for k in files_dict.keys() if "PPO" in k])
    sac_keys = sorted([k for k in files_dict.keys() if "SAC" in k])

    color_map = {}

    # 2. Generate PPO Palette (Blues)
    if ppo_keys:
        blue_palette = sns.color_palette("Blues", n_colors=len(ppo_keys) + 2)[2:]   # Ask for n+2 colors and skip the first 2 to avoid very faint/invisible blues
        for i, key in enumerate(ppo_keys):
            color_map[key] = blue_palette[i]

    # 3. Generate SAC Palette (Reds/Oranges)
    if sac_keys:
        red_palette = sns.color_palette("Reds", n_colors=len(sac_keys) + 2)[2:]

        for i, key in enumerate(sac_keys):
            color_map[key] = red_palette[i]

    return color_map


def plot_learning_curve():
    # Setup logging
    logging.basicConfig(
        level=logging.INFO,
        format='%(asctime)s - %(levelname)s - %(message)s',
        datefmt='%Y-%m-%d %H:%M:%S'
    )

    # Set style
    sns.set_theme(style="whitegrid", context="paper", font_scale=1.2)
    plt.figure(figsize=(10, 6))

    # Generate specific colors for our groups
    color_map = get_color_mapping(FILES)

    # Plot in a specific order so the legend looks neat (PPO first, then SAC)
    sorted_keys = sorted(FILES.keys(), key=lambda x: ("SAC" in x, x))

    for label_name in sorted_keys:
        file_path = FILES[label_name]
        try:
            df = pd.read_csv(file_path)
            df = df.sort_values('Step')

            # 1. Calculate average steps between data points
            avg_step_diff = df['Step'].diff().mean()

            # 2. Determine how many points fit into our target horizon (e.g., 50k steps)
            # We use max(1, ...) to avoid division by zero or 0 window size
            dynamic_window = int(SMOOTHING_STEP_HORIZON / avg_step_diff) if avg_step_diff > 0 else 1
            dynamic_window = max(1, dynamic_window)

            logging.info(f"{label_name}: Avg Step Diff = {avg_step_diff:.0f} | Window Size = {dynamic_window}")

            # 3. Apply Rolling Mean
            df['Smoothed'] = df['Value'].rolling(window=dynamic_window, min_periods=1).mean()

            # Get assigned color
            color = color_map.get(label_name, 'gray')  # Default to gray if unknown

            # Raw data (faint)
            plt.plot(df['Step'], df['Value'], color=color, alpha=0.15, linewidth=1, label='_nolegend_')

            # Smoothed data (bold)
            plt.plot(df['Step'], df['Smoothed'], color=color, linewidth=2.5, label=label_name)

        except FileNotFoundError:
            logging.error(f"Error: Could not find file at {file_path}")
            continue

    # Graph Styling
    plt.title(TITLE, fontsize=16, fontweight='bold', pad=20)
    plt.xlabel(X_LABEL, fontsize=12, labelpad=10)
    plt.ylabel(Y_LABEL, fontsize=12, labelpad=10)

    # Legend Styling
    plt.legend(frameon=True, fancybox=True, framealpha=0.9, shadow=True, loc='lower right')

    plt.xlim(X_LIMITS)
    plt.ylim(Y_LIMITS)

    # Format X-axis with commas
    plt.gca().xaxis.set_major_formatter(ticker.StrMethodFormatter('{x:,.0f}'))

    plt.figtext(
        0.5,
        0.01,
        "Runs use different configurations; no uncertainty bands.",
        ha="center",
        fontsize=10,
        color="dimgray",
    )
    plt.tight_layout(rect=(0, 0.04, 1, 1))

    # Save output
    output_dir = os.path.dirname(OUTPUT_FILENAME)
    if output_dir and not os.path.exists(output_dir):
        os.makedirs(output_dir)

    logging.info(f"Saving graph to {OUTPUT_FILENAME}...")
    plt.savefig(OUTPUT_FILENAME, dpi=300, bbox_inches='tight')
    plt.close()


if __name__ == "__main__":
    plot_learning_curve()
