#!/usr/bin/env python3
"""
plot_trial_results.py
---------------------
Reproduces the 4-panel trial result figures from the project report.

Each panel shows:
  1. End-effector position (X, Y, Z) vs time
  2. Absolute Euclidean distance from equilibrium vs time
  3. Per-axis Cartesian error vs time
  4. XY top-view trajectory

Usage:
    python3 scripts/plot_trial_results.py <csv_file> [--trial-name "Trial 1"]

Expected CSV columns:
    time_ms, x, y, z, eq_x, eq_y, eq_z, phase
    phase: "move_away" | "impedance_control" | "return_home"
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def euclidean_error(df):
    return np.sqrt(
        (df["x"] - df["eq_x"]) ** 2 +
        (df["y"] - df["eq_y"]) ** 2 +
        (df["z"] - df["eq_z"]) ** 2
    ) * 1000  # convert m -> mm


def per_axis_error(df):
    ex = (df["x"] - df["eq_x"]).abs() * 1000
    ey = (df["y"] - df["eq_y"]).abs() * 1000
    ez = (df["z"] - df["eq_z"]).abs() * 1000
    return ex, ey, ez


def phase_spans(df):
    """Return list of (start_ms, end_ms, phase_label) for background shading."""
    spans = []
    phases = df["phase"].values
    times = df["time_ms"].values
    current = phases[0]
    start = times[0]
    for i in range(1, len(phases)):
        if phases[i] != current:
            spans.append((start, times[i - 1], current))
            current = phases[i]
            start = times[i]
    spans.append((start, times[-1], current))
    return spans


PHASE_COLORS = {
    "move_away": "#fff3cd",
    "impedance_control": "#d1ecf1",
    "return_home": "#d4edda",
}

PHASE_LABELS = {
    "move_away": "Move → Away",
    "impedance_control": "Impedance Control",
    "return_home": "Return → Home",
}


def shade_phases(ax, df):
    for start, end, phase in phase_spans(df):
        color = PHASE_COLORS.get(phase, "#f8f9fa")
        ax.axvspan(start, end, alpha=0.35, color=color, linewidth=0)


# ---------------------------------------------------------------------------
# Main plotting function
# ---------------------------------------------------------------------------

def plot_trial(csv_path: Path, trial_name: str = "Trial"):
    df = pd.read_csv(csv_path)
    required = {"time_ms", "x", "y", "z", "eq_x", "eq_y", "eq_z", "phase"}
    missing = required - set(df.columns)
    if missing:
        print(f"[ERROR] CSV is missing columns: {missing}")
        sys.exit(1)

    t = df["time_ms"].values
    error_mm = euclidean_error(df)
    ex, ey, ez = per_axis_error(df)

    # Compute metrics
    imp = df[df["phase"] == "impedance_control"]
    imp_error = euclidean_error(imp)
    rms_error = np.sqrt(np.mean(imp_error ** 2))
    max_error = error_mm.max()
    final_error = error_mm.iloc[-1]

    settle_time = "> trial duration"
    SETTLE_THRESH = 1.0  # mm
    for i in range(len(imp_error) - 10):
        if (imp_error.iloc[i:i + 10] < SETTLE_THRESH).all():
            settle_time = f"{imp['time_ms'].iloc[i] / 1000:.2f} s"
            break

    # ---------------------------------------------------------------------------
    # Figure layout
    # ---------------------------------------------------------------------------
    fig, axes = plt.subplots(4, 1, figsize=(12, 14))
    fig.suptitle(trial_name, fontsize=14, fontweight="bold", y=0.98)

    # --- Panel 1: EE position ---
    ax = axes[0]
    ax.plot(t, df["x"], label="X", color="#0d6efd")
    ax.plot(t, df["y"], label="Y", color="#dc3545")
    ax.plot(t, df["z"], label="Z", color="#198754")
    ax.axhline(df["eq_x"].iloc[0], color="#0d6efd", linestyle="--", alpha=0.4, linewidth=0.8)
    ax.axhline(df["eq_y"].iloc[0], color="#dc3545", linestyle="--", alpha=0.4, linewidth=0.8)
    ax.axhline(df["eq_z"].iloc[0], color="#198754", linestyle="--", alpha=0.4, linewidth=0.8)
    shade_phases(ax, df)
    ax.set_ylabel("EE Position (m)")
    ax.set_title("End-Effector Position  (dashed = equilibrium)")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)

    # --- Panel 2: Euclidean distance ---
    ax = axes[1]
    ax.plot(t, error_mm, color="#6f42c1", label="error (mm)")
    ax.axhline(1.0, color="gray", linestyle="--", linewidth=0.9, label="Settle threshold (1.0 mm)")
    shade_phases(ax, df)
    ax.set_ylabel("|Error| (mm)")
    ax.set_title("Absolute Distance from Equilibrium")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)

    # Annotate metrics
    metric_text = (
        f"Max: {max_error:.2f} mm\n"
        f"RMS (imp.): {rms_error:.2f} mm\n"
        f"Final: {final_error:.2f} mm\n"
        f"Settle: {settle_time}"
    )
    ax.text(
        0.01, 0.97, metric_text,
        transform=ax.transAxes, fontsize=8,
        verticalalignment="top",
        bbox=dict(boxstyle="round,pad=0.3", facecolor="white", alpha=0.8),
    )

    # --- Panel 3: Per-axis error ---
    ax = axes[2]
    ax.plot(t, ex, label="err X", color="#0d6efd")
    ax.plot(t, ey, label="err Y", color="#dc3545")
    ax.plot(t, ez, label="err Z", color="#198754")
    shade_phases(ax, df)
    ax.set_ylabel("Per-Axis Error (mm)")
    ax.set_title("Per-Axis Cartesian Error from Equilibrium")
    ax.legend(loc="upper right", fontsize=9)
    ax.grid(True, alpha=0.3)

    # --- Panel 4: XY trajectory ---
    ax = axes[3]
    for phase, group in df.groupby("phase"):
        color = {"move_away": "#fd7e14", "impedance_control": "#0dcaf0", "return_home": "#198754"}.get(phase, "gray")
        ax.plot(group["x"], group["y"], color=color, linewidth=1.2,
                label=PHASE_LABELS.get(phase, phase))
    eq_x = df["eq_x"].iloc[0]
    eq_y = df["eq_y"].iloc[0]
    ax.scatter([eq_x], [eq_y], marker="*", s=150, color="black", zorder=5, label="Equilibrium")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.set_title("XY Trajectory (Top View)")
    ax.legend(loc="upper right", fontsize=9)
    ax.set_aspect("equal", "datalim")
    ax.grid(True, alpha=0.3)

    # Phase legend patches below the figure
    patches = [mpatches.Patch(color=c, alpha=0.5, label=PHASE_LABELS[p])
               for p, c in PHASE_COLORS.items()]
    fig.legend(handles=patches, loc="lower center", ncol=3, fontsize=9,
               bbox_to_anchor=(0.5, 0.0), frameon=True)

    for ax in axes[:3]:
        ax.set_xlabel("Time (ms)")

    plt.tight_layout(rect=[0, 0.03, 1, 0.97])

    out_path = csv_path.with_suffix(".png")
    plt.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"[✓] Saved plot to: {out_path}")
    plt.show()


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(
        description="Plot 4-panel trial result figures for panda-impedance-control."
    )
    parser.add_argument("csv_file", type=Path, help="Path to the trial CSV log file.")
    parser.add_argument(
        "--trial-name", default=None,
        help='Title for the figure, e.g. "Trial 2 — Manual Best (Kt=200)"'
    )
    args = parser.parse_args()

    if not args.csv_file.exists():
        print(f"[ERROR] File not found: {args.csv_file}")
        sys.exit(1)

    trial_name = args.trial_name or args.csv_file.stem
    plot_trial(args.csv_file, trial_name)


if __name__ == "__main__":
    main()
