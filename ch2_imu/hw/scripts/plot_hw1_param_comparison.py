#!/usr/bin/env python3
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_rows(csv_path: Path):
    grouped = defaultdict(list)
    with csv_path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            grouped[row["group"]].append(row)
    return grouped


def main():
    root = Path(__file__).resolve().parents[1]
    csv_path = root / "data" / "hw1_param_comparison.csv"
    out_path = root / "figures" / "hw1_param_comparison.png"

    grouped = load_rows(csv_path)

    fig, axes = plt.subplots(1, len(grouped), figsize=(14, 5), sharey=True)
    if len(grouped) == 1:
        axes = [axes]

    for ax, (group_name, rows) in zip(axes, sorted(grouped.items())):
        params = [r["param"] for r in rows]
        configured = np.array([float(r["configured"]) for r in rows])
        estimated = np.array([float(r["estimated"]) for r in rows])
        x = np.arange(len(params))
        width = 0.38

        ax.bar(x - width / 2, configured, width=width, label="configured")
        ax.bar(x + width / 2, estimated, width=width, label="estimated")
        ax.set_xticks(x)
        ax.set_xticklabels(params, rotation=25, ha="right")
        ax.set_yscale("log")
        ax.set_title(group_name)
        ax.grid(True, which="both", axis="y", linestyle="--", alpha=0.3)
        ax.set_ylabel("value (log scale)")

    axes[0].legend()
    fig.suptitle("HW1 Allan Parameter Comparison: configured vs estimated")
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=180)
    print(f"[INFO] Saved figure: {out_path}")


if __name__ == "__main__":
    main()
