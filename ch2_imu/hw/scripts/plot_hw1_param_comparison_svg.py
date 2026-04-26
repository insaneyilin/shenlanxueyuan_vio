#!/usr/bin/env python3
import csv
import math
from collections import defaultdict
from pathlib import Path


def load_rows(csv_path: Path):
    grouped = defaultdict(list)
    with csv_path.open("r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            row["configured"] = float(row["configured"])
            row["estimated"] = float(row["estimated"])
            grouped[row["group"]].append(row)
    return grouped


def map_log_y(v, vmin, vmax, y_top, y_bottom):
    lv = math.log10(v)
    lmin = math.log10(vmin)
    lmax = math.log10(vmax)
    t = (lv - lmin) / (lmax - lmin + 1e-12)
    return y_bottom - t * (y_bottom - y_top)


def main():
    root = Path(__file__).resolve().parents[1]
    csv_path = root / "data" / "hw1_param_comparison.csv"
    out_path = root / "figures" / "hw1_param_comparison.svg"

    grouped = load_rows(csv_path)
    groups = sorted(grouped.keys())

    all_values = []
    for rows in grouped.values():
        for r in rows:
            all_values.extend([r["configured"], r["estimated"]])
    vmin = min(all_values) * 0.8
    vmax = max(all_values) * 1.2

    width, height = 1200, 540
    margin_left, margin_right = 70, 30
    margin_top, margin_bottom = 50, 70
    plot_w = width - margin_left - margin_right
    plot_h = height - margin_top - margin_bottom
    panel_w = plot_w / max(len(groups), 1)

    svg = []
    svg.append(f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}">')
    svg.append('<rect width="100%" height="100%" fill="white"/>')
    svg.append('<text x="600" y="28" text-anchor="middle" font-size="18" font-family="Arial">HW1 Allan Parameter Comparison (log scale)</text>')

    # Horizontal log ticks
    for exp in range(math.floor(math.log10(vmin)), math.ceil(math.log10(vmax)) + 1):
        tick_v = 10 ** exp
        y = map_log_y(tick_v, vmin, vmax, margin_top, margin_top + plot_h)
        svg.append(f'<line x1="{margin_left}" y1="{y:.1f}" x2="{width-margin_right}" y2="{y:.1f}" stroke="#e5e7eb"/>')
        svg.append(f'<text x="{margin_left-8}" y="{y+4:.1f}" text-anchor="end" font-size="11" font-family="Arial">1e{exp}</text>')

    colors = {"configured": "#4f46e5", "estimated": "#f97316"}

    for gi, g in enumerate(groups):
        rows = grouped[g]
        panel_x0 = margin_left + gi * panel_w
        svg.append(f'<text x="{panel_x0 + panel_w/2:.1f}" y="{height-16}" text-anchor="middle" font-size="13" font-family="Arial">{g}</text>')

        n = len(rows)
        slot = panel_w / (n + 1)
        bar_w = slot * 0.28

        for i, r in enumerate(rows, start=1):
            cx = panel_x0 + i * slot
            y_cfg = map_log_y(r["configured"], vmin, vmax, margin_top, margin_top + plot_h)
            y_est = map_log_y(r["estimated"], vmin, vmax, margin_top, margin_top + plot_h)
            y0 = margin_top + plot_h

            svg.append(f'<rect x="{cx - bar_w - 2:.1f}" y="{y_cfg:.1f}" width="{bar_w:.1f}" height="{y0-y_cfg:.1f}" fill="{colors["configured"]}" opacity="0.9"/>')
            svg.append(f'<rect x="{cx + 2:.1f}" y="{y_est:.1f}" width="{bar_w:.1f}" height="{y0-y_est:.1f}" fill="{colors["estimated"]}" opacity="0.9"/>')
            svg.append(f'<text x="{cx:.1f}" y="{margin_top + plot_h + 14}" text-anchor="middle" font-size="10" font-family="Arial">{r["param"]}</text>')

    # Legend
    lx, ly = width - 260, 45
    svg.append(f'<rect x="{lx}" y="{ly}" width="12" height="12" fill="{colors["configured"]}"/>')
    svg.append(f'<text x="{lx+18}" y="{ly+10}" font-size="12" font-family="Arial">configured</text>')
    svg.append(f'<rect x="{lx+110}" y="{ly}" width="12" height="12" fill="{colors["estimated"]}"/>')
    svg.append(f'<text x="{lx+128}" y="{ly+10}" font-size="12" font-family="Arial">estimated</text>')

    svg.append("</svg>")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text("\n".join(svg), encoding="utf-8")
    print(f"[INFO] Saved figure: {out_path}")


if __name__ == "__main__":
    main()
