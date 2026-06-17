#!/usr/bin/env python3
"""
bench/plot_results.py
Reads bench/results.csv and generates comparison charts.

Usage:
  pip install pandas matplotlib
  python3 bench/plot_results.py
  python3 bench/plot_results.py --csv bench/results.csv --out bench/charts/
"""
import argparse
import os
import sys

try:
    import pandas as pd
    import matplotlib.pyplot as plt
    import matplotlib.ticker as mticker
except ImportError:
    print("pip install pandas matplotlib"); sys.exit(1)

ALGO_ORDER  = ["BFS", "DFS", "Dijkstra", "A*",
               "Bidirectional Dijkstra", "Jump Point Search"]
ALGO_COLORS = {
    "BFS":                    "#378ADD",
    "DFS":                    "#D85A30",
    "Dijkstra":               "#1D9E75",
    "A*":                     "#7F77DD",
    "Bidirectional Dijkstra": "#BA7517",
    "Jump Point Search":      "#D4537E",
}

def load(path):
    df = pd.read_csv(path)
    df["algorithm"] = pd.Categorical(df["algorithm"],
                                     categories=ALGO_ORDER, ordered=True)
    return df.sort_values("algorithm")

def bar_chart(ax, data, col, ylabel, title):
    algos  = data["algorithm"].tolist()
    values = data[col].tolist()
    colors = [ALGO_COLORS.get(a, "#888") for a in algos]
    bars = ax.bar(algos, values, color=colors, width=0.6, edgecolor="none")
    ax.set_ylabel(ylabel, fontsize=11)
    ax.set_title(title, fontsize=12, fontweight="bold", pad=10)
    ax.set_xticks(range(len(algos)))
    ax.set_xticklabels(algos, rotation=25, ha="right", fontsize=9)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.yaxis.set_minor_locator(mticker.AutoMinorLocator())
    # Value labels on bars
    for bar, v in zip(bars, values):
        ax.text(bar.get_x() + bar.get_width()/2, bar.get_height() * 1.01,
                f"{v:,.0f}" if v > 100 else f"{v:.3f}",
                ha="center", va="bottom", fontsize=8)

def main():
    p = argparse.ArgumentParser()
    p.add_argument("--csv",  default="bench/results.csv")
    p.add_argument("--out",  default="bench/charts")
    args = p.parse_args()

    if not os.path.exists(args.csv):
        print(f"No results file at {args.csv}. Run benchmark first:"); 
        print("  ./build/pathfinder grid --rows 50 --cols 50 --bench")
        sys.exit(1)

    os.makedirs(args.out, exist_ok=True)
    df = load(args.csv)
    graphs = df["graph"].unique()

    for graph_label in graphs:
        data = df[df["graph"] == graph_label].copy()
        data = data.groupby("algorithm", as_index=False).mean(numeric_only=True)
        data["algorithm"] = pd.Categorical(data["algorithm"],
                                            categories=ALGO_ORDER, ordered=True)
        data = data.sort_values("algorithm")

        fig, axes = plt.subplots(1, 3, figsize=(16, 5))
        fig.suptitle(f"Pathfinding benchmark — {graph_label}",
                     fontsize=14, fontweight="bold", y=1.02)

        bar_chart(axes[0], data, "nodes_visited",
                  "Nodes visited", "Nodes explored")
        bar_chart(axes[1], data, "time_ms",
                  "Time (ms)", "Runtime (lower = better)")
        bar_chart(axes[2], data, "path_cost",
                  "Path cost", "Path cost (optimal = Dijkstra/A*)")

        plt.tight_layout()
        out_path = os.path.join(args.out, f"{graph_label}_comparison.png")
        plt.savefig(out_path, dpi=150, bbox_inches="tight")
        print(f"Saved: {out_path}")
        plt.close()

    # Multi-graph comparison: nodes visited
    if len(graphs) > 1:
        fig, ax = plt.subplots(figsize=(12, 5))
        width   = 0.8 / len(graphs)
        x       = range(len(ALGO_ORDER))
        for i, gl in enumerate(graphs):
            d = df[df["graph"] == gl].groupby("algorithm", as_index=False).mean(numeric_only=True)
            d["algorithm"] = pd.Categorical(d["algorithm"],
                                             categories=ALGO_ORDER, ordered=True)
            d = d.sort_values("algorithm")
            offset = (i - len(graphs)/2 + 0.5) * width
            vals = [d[d["algorithm"]==a]["nodes_visited"].values[0]
                    if a in d["algorithm"].values else 0 for a in ALGO_ORDER]
            ax.bar([xi + offset for xi in x], vals, width=width*0.9,
                   label=gl, edgecolor="none")

        ax.set_xticks(list(x))
        ax.set_xticklabels(ALGO_ORDER, rotation=20, ha="right")
        ax.set_ylabel("Nodes visited")
        ax.set_title("Nodes explored across graph sizes")
        ax.legend()
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
        plt.tight_layout()
        out_path = os.path.join(args.out, "multi_graph_comparison.png")
        plt.savefig(out_path, dpi=150, bbox_inches="tight")
        print(f"Saved: {out_path}")

    print(f"\nAll charts saved to {args.out}/")

if __name__ == "__main__":
    main()
