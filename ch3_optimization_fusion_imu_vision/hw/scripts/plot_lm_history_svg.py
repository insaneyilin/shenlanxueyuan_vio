#!/usr/bin/env python3
import csv
from pathlib import Path


def read_history(csv_path: Path):
    rows = []
    with csv_path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            rows.append(
                {
                    "iter": int(row["iter"]),
                    "chi": float(row["chi"]),
                    "lambda": float(row["lambda"]),
                }
            )
    return rows


def map_y(v, v_min, v_max, y0, y1):
    if v_max <= v_min:
        return (y0 + y1) * 0.5
    t = (v - v_min) / (v_max - v_min)
    return y1 - t * (y1 - y0)


def make_polyline(values, x0, x1, y0, y1):
    n = len(values)
    if n == 1:
        return f"{x0},{(y0+y1)/2}"
    vmin, vmax = min(values), max(values)
    pts = []
    for i, v in enumerate(values):
        x = x0 + i * (x1 - x0) / (n - 1)
        y = map_y(v, vmin, vmax, y0, y1)
        pts.append(f"{x:.1f},{y:.1f}")
    return " ".join(pts), vmin, vmax


def main():
    hw_root = Path(__file__).resolve().parents[1]
    csv_path = hw_root / "results" / "lm_iter_history.csv"
    out_path = hw_root / "figures" / "lm_lambda_chi_curve.svg"

    rows = read_history(csv_path)
    if not rows:
        raise RuntimeError("LM history CSV is empty.")

    iters = [r["iter"] for r in rows]
    lambdas = [r["lambda"] for r in rows]
    chis = [r["chi"] for r in rows]

    width, height = 1000, 560
    margin = 60
    left_x0, left_x1 = margin, width / 2 - 20
    right_x0, right_x1 = width / 2 + 20, width - margin
    y0, y1 = 70, height - 80

    lam_poly, lam_min, lam_max = make_polyline(lambdas, left_x0, left_x1, y0, y1)
    chi_poly, chi_min, chi_max = make_polyline(chis, right_x0, right_x1, y0, y1)

    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">')
    svg.append('<rect width="100%" height="100%" fill="white"/>')
    svg.append('<text x="500" y="32" text-anchor="middle" font-size="20" font-family="Arial">LM Iteration Curves</text>')

    # Panels
    svg.append(f'<rect x="{left_x0}" y="{y0}" width="{left_x1-left_x0}" height="{y1-y0}" fill="#f8fafc" stroke="#cbd5e1"/>')
    svg.append(f'<rect x="{right_x0}" y="{y0}" width="{right_x1-right_x0}" height="{y1-y0}" fill="#f8fafc" stroke="#cbd5e1"/>')

    # Lines
    svg.append(f'<polyline points="{lam_poly}" fill="none" stroke="#2563eb" stroke-width="2"/>')
    svg.append(f'<polyline points="{chi_poly}" fill="none" stroke="#dc2626" stroke-width="2"/>')

    # Titles
    svg.append(f'<text x="{(left_x0+left_x1)/2}" y="{height-36}" text-anchor="middle" font-size="14" font-family="Arial">Lambda vs Iteration</text>')
    svg.append(f'<text x="{(right_x0+right_x1)/2}" y="{height-36}" text-anchor="middle" font-size="14" font-family="Arial">Chi vs Iteration</text>')

    # Stats
    svg.append(f'<text x="{left_x0+8}" y="{y0+18}" font-size="11" font-family="Arial">min={lam_min:.6g}, max={lam_max:.6g}</text>')
    svg.append(f'<text x="{right_x0+8}" y="{y0+18}" font-size="11" font-family="Arial">min={chi_min:.6g}, max={chi_max:.6g}</text>')
    svg.append(f'<text x="60" y="{height-12}" font-size="11" font-family="Arial">iters: {iters[0]}..{iters[-1]}</text>')

    svg.append("</svg>")
    out_path.write_text("\n".join(svg), encoding="utf-8")
    print(f"[INFO] Saved figure: {out_path}")


if __name__ == "__main__":
    main()
