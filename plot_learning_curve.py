import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker
import seaborn as sns
import os


FILES = {
    "PPO (Baseline)": "./media/phase1/learning_curve_data/PPO_3.csv",
    "SAC (Experiment)": "./media/phase1/learning_curve_data/SAC_25_can_pickplace_worked_but_dropping_can.csv",
    "SAC (B)": "./media/phase1/learning_curve_data/SAC_48_eeftobin_scalar_distance_for_eeftocan_and_cantobin_batch512_entropy-2p5.csv"
}

TITLE = "Learning curves (PPO vs SAC)"
X_LABEL = "Steps"
Y_LABEL = "Average Reward"
OUTPUT_FILENAME = "phase1_artifacts/media/learning_curves.png"

SMOOTHING_WINDOW = 10

X_LIMITS = (0, 1_000_000)
Y_LIMITS = (None, None)

def plot_thesis_graph():
    sns.set_theme(style="whitegrid", context="paper", font_scale=1.2)
    plt.figure(figsize=(10, 6))

    palette = sns.color_palette("deep", len(FILES))

    for i, (label_name, file_path) in enumerate(FILES.items()):
        try:
            df = pd.read_csv(file_path)
            df = df.sort_values('Step')

            # Smoothing
            df['Smoothed'] = df['Value'].rolling(window=SMOOTHING_WINDOW, min_periods=1).mean()

            color = palette[i]

            # Raw data (faint)
            plt.plot(df['Step'], df['Value'], color=color, alpha=0.25, linewidth=1, label='_nolegend_')

            # Smoothed data (bold)
            plt.plot(df['Step'], df['Smoothed'], color=color, linewidth=2.5, label=label_name)

        except FileNotFoundError:
            print(f"Error: Could not find file at {file_path}")
            continue

    plt.title(TITLE, fontsize=16, fontweight='bold', pad=20)
    plt.xlabel(X_LABEL, fontsize=12, labelpad=10)
    plt.ylabel(Y_LABEL, fontsize=12, labelpad=10)
    plt.legend(frameon=True, fancybox=True, framealpha=0.9, shadow=True, loc='lower right')

    plt.xlim(X_LIMITS)
    plt.ylim(Y_LIMITS)

    plt.gca().xaxis.set_major_formatter(ticker.StrMethodFormatter('{x:,.0f}'))  # Format axis with comma (e.g. 100,000)

    plt.tight_layout()

    # Create directory if it doesn't exist
    output_dir = os.path.dirname(OUTPUT_FILENAME)
    if output_dir and not os.path.exists(output_dir):
        print(f"Creating directory: {output_dir}")
        os.makedirs(output_dir)

    print(f"Saving graph to {OUTPUT_FILENAME}...")
    plt.savefig(OUTPUT_FILENAME, dpi=300, bbox_inches='tight')
    plt.show()

if __name__ == "__main__":
    plot_thesis_graph()