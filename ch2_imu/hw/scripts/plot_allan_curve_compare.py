#!/usr/bin/env python3
import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def load_two_column(file_path: Path):
    # Expected format: tau sigma (space/comma/tab separated)
    data = np.loadtxt(file_path, comments="#", delimiter=None)
    if data.ndim == 1:
        data = data.reshape(1, -1)
    if data.shape[1] < 2:
        raise ValueError(f"File {file_path} does not contain at least 2 columns.")
    return data[:, 0], data[:, 1]


def main():
    parser = argparse.ArgumentParser(description="Compare Allan curves from two runs.")
    parser.add_argument("--curve-a", required=True, help="Path to curve A (tau sigma).")
    parser.add_argument("--curve-b", required=True, help="Path to curve B (tau sigma).")
    parser.add_argument("--label-a", default="group_a")
    parser.add_argument("--label-b", default="group_b")
    parser.add_argument("--out", required=True, help="Output png path.")
    args = parser.parse_args()

    tau_a, sigma_a = load_two_column(Path(args.curve_a))
    tau_b, sigma_b = load_two_column(Path(args.curve_b))

    plt.figure(figsize=(7, 5))
    plt.loglog(tau_a, sigma_a, marker="o", linewidth=1.2, markersize=3, label=args.label_a)
    plt.loglog(tau_b, sigma_b, marker="s", linewidth=1.2, markersize=3, label=args.label_b)
    plt.grid(True, which="both", linestyle="--", alpha=0.4)
    plt.xlabel("tau (s)")
    plt.ylabel("Allan deviation")
    plt.title("Allan Curve Comparison")
    plt.legend()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    plt.tight_layout()
    plt.savefig(out, dpi=180)
    print(f"[INFO] Saved figure: {out}")


if __name__ == "__main__":
    main()
