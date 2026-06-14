#!/usr/bin/env python3
"""
plot_ga_convergence.py
----------------------
Plots genetic algorithm fitness convergence across generations.

Shows per-generation best, mean, and worst fitness values alongside
the parameter evolution (kt, kr, dt, dr) for the best individual
in each generation.

Usage:
    python3 scripts/plot_ga_convergence.py <ga_csv_file>

Expected CSV columns:
    generation, individual_id, kt, kr, dt, dr, fitness, is_elite, aborted
"""

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.ticker as ticker


def load_and_summarise(csv_path: Path) -> tuple[pd.DataFrame, pd.DataFrame]:
    df = pd.read_csv(csv_path)
    required = {"generation", "kt", "kr", "dt", "dr", "fitness", "aborted"}
    missing = required - set(df.columns)
    if missing:
        print(f"[ERROR] CSV missing columns: {missing}")
        sys.exit(1)

    # Exclude aborted/infeasible trials from statistics
    PENALTY = 1e8
    valid = df[df["fitness"] < PENALTY].copy()

    summary = (
        valid.groupby("generation")["fitness"]
        .agg(best="min", mean="mean", worst="max")
        .reset_index()
    )

    # Best individual per generation
    best_idx = valid.groupby("generation")["fitness"].idxmin()
    best_params = valid.loc[best_idx, ["generation", "kt", "kr", "dt", "dr", "fitness"]].reset_index(drop=True)

    return summary, best_params


def plot_convergence(csv_path: Path):
    summary, best_params = load_and_summarise(csv_path)
    gens = summary["generation"].values

    fig, axes = plt.subplots(3, 1, figsize=(11, 12))
    fig.suptitle("GA Optimisation Convergence", fontsize=13, fontweight="bold")

    # --- Panel 1: Fitness convergence ---
    ax = axes[0]
    ax.plot(gens, summary["best"], "o-", color="#198754", linewidth=2, markersize=4, label="Best")
    ax.plot(gens, summary["mean"], "s--", color="#0d6efd", linewidth=1.5, markersize=3, label="Mean")
    ax.plot(gens, summary["worst"], "^:", color="#dc3545", linewidth=1.2, markersize=3, label="Worst", alpha=0.7)
    ax.fill_between(gens, summary["best"], summary["worst"], alpha=0.08, color="#6f42c1")
    ax.set_xlabel("Generation")
    ax.set_ylabel("Fitness J(θ)")
    ax.set_title("Population Fitness per Generation  (lower = better)")
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)
    ax.xaxis.set_major_locator(ticker.MaxNLocator(integer=True))

    # Annotate final best
    final_best = summary["best"].iloc[-1]
    ax.annotate(
        f"Final best: {final_best:.4f}",
        xy=(gens[-1], final_best),
        xytext=(-60, 15),
        textcoords="offset points",
        fontsize=8,
        arrowprops=dict(arrowstyle="->", color="gray"),
        bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.8),
    )

    # --- Panel 2: Stiffness parameters (kt, kr) ---
    ax = axes[1]
    ax2 = ax.twinx()
    l1, = ax.plot(best_params["generation"], best_params["kt"], "o-", color="#0d6efd",
                  linewidth=2, markersize=4, label="kt (N/m)")
    l2, = ax2.plot(best_params["generation"], best_params["kr"], "s--", color="#fd7e14",
                   linewidth=2, markersize=4, label="kr (Nm/rad)")
    ax.set_xlabel("Generation")
    ax.set_ylabel("kt  (N/m)", color="#0d6efd")
    ax2.set_ylabel("kr  (Nm/rad)", color="#fd7e14")
    ax.set_title("Best Individual — Stiffness Parameters per Generation")
    ax.tick_params(axis="y", labelcolor="#0d6efd")
    ax2.tick_params(axis="y", labelcolor="#fd7e14")
    ax.grid(True, alpha=0.3)
    ax.xaxis.set_major_locator(ticker.MaxNLocator(integer=True))
    lines = [l1, l2]
    ax.legend(lines, [l.get_label() for l in lines], fontsize=9, loc="upper left")

    # --- Panel 3: Damping parameters (dt, dr) ---
    ax = axes[2]
    ax.plot(best_params["generation"], best_params["dt"], "o-", color="#6f42c1",
            linewidth=2, markersize=4, label="dt")
    ax.plot(best_params["generation"], best_params["dr"], "s--", color="#20c997",
            linewidth=2, markersize=4, label="dr")
    ax.axhline(2.0, color="gray", linestyle=":", linewidth=0.9, label="Critical damping (D=2)")
    ax.set_xlabel("Generation")
    ax.set_ylabel("Damping ratio coefficient")
    ax.set_title("Best Individual — Damping Parameters per Generation")
    ax.legend(fontsize=9)
    ax.grid(True, alpha=0.3)
    ax.xaxis.set_major_locator(ticker.MaxNLocator(integer=True))

    plt.tight_layout()
    out_path = csv_path.with_name(csv_path.stem + "_convergence.png")
    plt.savefig(out_path, dpi=150, bbox_inches="tight")
    print(f"[✓] Saved convergence plot to: {out_path}")
    plt.show()


def main():
    parser = argparse.ArgumentParser(
        description="Plot GA fitness convergence for panda-impedance-control."
    )
    parser.add_argument("ga_csv_file", type=Path, help="Path to the GA generation CSV log.")
    args = parser.parse_args()

    if not args.ga_csv_file.exists():
        print(f"[ERROR] File not found: {args.ga_csv_file}")
        sys.exit(1)

    plot_convergence(args.ga_csv_file)


if __name__ == "__main__":
    main()
