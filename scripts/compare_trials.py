#!/usr/bin/env python3
"""
compare_trials.py
-----------------
Generates a side-by-side bar chart comparing performance metrics
across Trial 1 (default), Trial 2 (manual best), and Trial 3 (GA optimised),
reproducing Table 5 from the project report.

Usage:
    # Auto mode: reads three trial CSV files
    python3 scripts/compare_trials.py \
        results/csv_logs/trial1.csv \
        results/csv_logs/trial2.csv \
        results/csv_logs/trial3.csv

    # Manual mode: paste in the metric values directly (no CSV needed)
    python3 scripts/compare_trials.py --manual
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker

# ---------------------------------------------------------------------------
# Report values (Table 5) — used in --manual mode or as reference
# ---------------------------------------------------------------------------
REPORT_METRICS = {
    "Trial 1\n(Default)": {
        "Max Error (mm)": 220.02,
        "RMS Error (mm)": 96.57,
        "Final Residual (mm)": 7.76,
    },
    "Trial 2\n(Manual Best)": {
        "Max Error (mm)": 183.53,
        "RMS Error (mm)": 76.76,
        "Final Residual (mm)": 4.44,
    },
    "Trial 3\n(GA Optimised)": {
        "Max Error (mm)": 312.81,
        "RMS Error (mm)": 71.92,
        "Final Residual (mm)": 3.10,
    },
}

METRIC_COLORS = {
    "Max Error (mm)":        "#dc3545",
    "RMS Error (mm)":        "#0d6efd",
    "Final Residual (mm)":   "#198754",
}

SPECS = {
    "Max Error (mm)": 220.0,
    "RMS Error (mm)": 100.0,
    "Final Residual (mm)": 5.0,
}


def compute_metrics_from_csv(csv_path: Path) -> dict:
    df = pd.read_csv(csv_path)
    required = {"x", "y", "z", "eq_x", "eq_y", "eq_z", "phase"}
    missing = required - set(df.columns)
    if missing:
        print(f"[ERROR] {csv_path.name} missing columns: {missing}")
        sys.exit(1)

    error_mm = np.sqrt(
        (df["x"] - df["eq_x"]) ** 2 +
        (df["y"] - df["eq_y"]) ** 2 +
        (df["z"] - df["eq_z"]) ** 2
    ) * 1000

    imp = df[df["phase"] == "impedance_control"]
    imp_err = np.sqrt(
        (imp["x"] - imp["eq_x"]) ** 2 +
        (imp["y"] - imp["eq_y"]) ** 2 +
        (imp["z"] - imp["eq_z"]) ** 2
    ) * 1000

    return {
        "Max Error (mm)": float(error_mm.max()),
        "RMS Error (mm)": float(np.sqrt(np.mean(imp_err ** 2))),
        "Final Residual (mm)": float(error_mm.iloc[-1]),
    }


def plot_comparison(metrics: dict[str, dict]):
    trial_names = list(metrics.keys())
    metric_names = list(next(iter(metrics.values())).keys())

    n_metrics = len(metric_names)
    n_trials = len(trial_names)
    x = np.arange(n_metrics)
    width = 0.22
    offsets = np.linspace(-(n_trials - 1) / 2, (n_trials - 1) / 2, n_trials) * width

    fig, ax = plt.subplots(figsize=(11, 6))
    ax.set_title(
        "Performance Metric Comparison — Default vs Manual vs GA Optimised",
        fontsize=13, fontweight="bold", pad=12,
    )

    trial_colors = ["#6c757d", "#0d6efd", "#198754"]

    for i, (trial, values) in enumerate(metrics.items()):
        heights = [values[m] for m in metric_names]
        bars = ax.bar(
            x + offsets[i], heights, width,
            label=trial.replace("\n", " "),
            color=trial_colors[i],
            alpha=0.85,
            edgecolor="white",
            linewidth=0.8,
        )
        for bar, h in zip(bars, heights):
            ax.text(
                bar.get_x() + bar.get_width() / 2,
                bar.get_height() + 1.5,
                f"{h:.1f}",
                ha="center", va="bottom", fontsize=7.5, fontweight="bold",
                color=trial_colors[i],
            )

    # Specification lines
    spec_styles = ["--", "-.", ":"]
    for j, m in enumerate(metric_names):
        if m in SPECS:
            ax.hlines(
                SPECS[m],
                x[j] + offsets[0] - width * 0.6,
                x[j] + offsets[-1] + width * 0.6,
                colors="#dc3545",
                linestyles=spec_styles[j % 3],
                linewidth=1.4,
                label=f"Spec: {m} ≤ {SPECS[m]}" if j == 0 else f"Spec ≤ {SPECS[m]}",
            )

    ax.set_xticks(x)
    ax.set_xticklabels(metric_names, fontsize=11)
    ax.set_ylabel("Error (mm)", fontsize=11)
    ax.set_ylim(0, max(v for d in metrics.values() for v in d.values()) * 1.25)
    ax.legend(fontsize=9, loc="upper right")
    ax.grid(axis="y", alpha=0.3)
    ax.spines[["top", "right"]].set_visible(False)

    # Improvement annotations
    t1 = metrics[trial_names[0]]
    t3 = metrics[trial_names[-1]]
    for j, m in enumerate(metric_names):
        change = (t3[m] - t1[m]) / t1[m] * 100
        color = "#198754" if change < 0 else "#dc3545"
        label = f"{change:+.1f}%"
        ax.text(
            x[j] + offsets[-1],
            t3[m] + 8,
            label,
            ha="center", va="bottom", fontsize=8,
            color=color, fontweight="bold",
        )

    plt.tight_layout()
    out_path = Path("results/trial_comparison.png")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"[✓] Saved comparison chart to: {out_path}")
    plt.show()


def main():
    parser = argparse.ArgumentParser(
        description="Side-by-side metric comparison across impedance control trials."
    )
    parser.add_argument(
        "csv_files", nargs="*", type=Path,
        help="Three trial CSV files in order: trial1 trial2 trial3",
    )
    parser.add_argument(
        "--manual", action="store_true",
        help="Use the hardcoded report values (Table 5) instead of CSV files.",
    )
    parser.add_argument(
        "--names", nargs="*", default=None,
        help="Custom trial names (optional, must match number of CSV files).",
    )
    args = parser.parse_args()

    if args.manual:
        metrics = REPORT_METRICS
    elif len(args.csv_files) == 3:
        names = args.names or [
            "Trial 1\n(Default)",
            "Trial 2\n(Manual Best)",
            "Trial 3\n(GA Optimised)",
        ]
        metrics = {}
        for name, path in zip(names, args.csv_files):
            if not path.exists():
                print(f"[ERROR] File not found: {path}")
                sys.exit(1)
            metrics[name] = compute_metrics_from_csv(path)
    else:
        print("[INFO] No CSV files provided. Using report values (--manual mode).")
        metrics = REPORT_METRICS

    plot_comparison(metrics)


if __name__ == "__main__":
    main()
