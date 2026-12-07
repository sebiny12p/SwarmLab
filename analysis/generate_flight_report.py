#!/usr/bin/env python3
"""
SwarmLab / SwarmLab Lyon SwarmLab — Post-Flight Report & Publication Plot Generator
Reads any recorded SwarmLab 6-DOF + Real Hardware CSV and generates a 4-panel
high-DPI (220 DPI) figure ready for reports & slides:
  1. Top-Down XY Trajectory Overlay (Simulated vs Real Lighthouse + Wake Incursions)
  2. Altitude Z(t) & Sim-vs-Real Tracking Error (cm)
  3. Minimum Inter-Drone 3D Separation (m) vs 0.50m Safety Threshold
  4. Real Hardware Battery Voltage (V) vs 3.00V Forced-Landing Threshold
"""

import argparse
import csv
import glob
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


def find_latest_csv(search_dirs):
    candidates = []
    for d in search_dirs:
        if os.path.isdir(d):
            candidates.extend(glob.glob(os.path.join(d, "*.csv")))
    if not candidates:
        return None
    return max(candidates, key=os.path.getmtime)


def load_flight_csv(csv_path):
    per_drone = defaultdict(lambda: {
        "type": "CF", "hw_label": "",
        "t": [], "x": [], "y": [], "z": [],
        "rx": [], "ry": [], "rz": [],
        "sr_err_cm": [], "vbat": [], "in_wake": [], "lh_ok": []
    })
    flock_t = []
    flock_min_d = []
    flock_min_dxy = []
    flock_pol = []
    seen_t = set()

    with open(csv_path, "r", newline="") as f:
        reader = csv.DictReader(f)
        for row in reader:
            try:
                t = float(row["t"])
                did = int(row["drone_id"])
            except Exception:
                continue

            d = per_drone[did]
            d["type"] = row.get("type", "CF")
            lbl = row.get("hw_label", "").strip()
            if lbl:
                d["hw_label"] = lbl
            d["t"].append(t)
            d["x"].append(float(row.get("x", 0.0)))
            d["y"].append(float(row.get("y", 0.0)))
            d["z"].append(float(row.get("z", 0.0)))
            d["rx"].append(float(row.get("real_x", 0.0)))
            d["ry"].append(float(row.get("real_y", 0.0)))
            d["rz"].append(float(row.get("real_z", 0.0)))
            d["sr_err_cm"].append(float(row.get("sim_real_err_m", 0.0)) * 100.0)
            d["vbat"].append(float(row.get("vbat", 0.0)))
            d["in_wake"].append(int(float(row.get("in_wake", 0))))
            d["lh_ok"].append(int(float(row.get("hw_lh_ok", 0))))

            t_key = round(t, 4)
            if t_key not in seen_t:
                seen_t.add(t_key)
                flock_t.append(t)
                flock_min_d.append(float(row.get("min_dist_m", 0.0)))
                flock_min_dxy.append(float(row.get("min_dxy_m", 0.0)))
                flock_pol.append(float(row.get("polarization", 0.0)))

    return per_drone, flock_t, flock_min_d, flock_min_dxy, flock_pol


def generate_report(csv_path, out_png=None, open_after=False):
    per_drone, flock_t, flock_min_d, flock_min_dxy, flock_pol = load_flight_csv(csv_path)
    if not per_drone:
        print(f"[REPORT ERROR] No valid rows found in {csv_path}")
        return None

    if out_png is None:
        base, _ = os.path.splitext(csv_path)
        out_png = base + "_report.png"

    plt.style.use("dark_background")
    fig, axes = plt.subplots(2, 2, figsize=(13.5, 8.6), dpi=220)
    fig.patch.set_facecolor("#0e141f")
    for ax in axes.flat:
        ax.set_facecolor("#141c2b")
        ax.grid(True, color="#25324a", linestyle="--", linewidth=0.6, alpha=0.8)

    colors = ["#42e39a", "#38c6ff", "#ffb347", "#e879f9", "#f87171", "#facc15", "#60a5fa"]

    # 1. Top-Down XY Trajectory (Sim vs Real)
    ax_xy = axes[0, 0]
    for idx, (did, d) in enumerate(sorted(per_drone.items())):
        col = colors[idx % len(colors)]
        tag = f"#{did} {d['type']}" + (f" ({d['hw_label']})" if d["hw_label"] else "")
        ax_xy.plot(d["x"], d["y"], linestyle="--", color=col, alpha=0.65, linewidth=1.3, label=f"{tag} Sim")
        has_real = any(abs(v) > 1e-4 for v in d["rx"]) or any(abs(v) > 1e-4 for v in d["ry"])
        if has_real:
            ax_xy.plot(d["rx"], d["ry"], linestyle="-", color=col, linewidth=2.0, label=f"{tag} Real")
        # Mark wake incursions
        wx = [d["x"][i] for i, w in enumerate(d["in_wake"]) if w]
        wy = [d["y"][i] for i, w in enumerate(d["in_wake"]) if w]
        if wx:
            ax_xy.scatter(wx, wy, color="#ff4747", s=14, zorder=5, alpha=0.8)
    ax_xy.set_title("Top-Down Trajectory: Sim (dashed) vs Real Lighthouse (solid)", fontsize=10.5, color="#e6f0ff", fontweight="bold")
    ax_xy.set_xlabel("Cage X (m)")
    ax_xy.set_ylabel("Cage Y (m)")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.legend(fontsize=7.2, loc="best", framealpha=0.6)

    # 2. Altitude Z(t) & Real-vs-Sim Error
    ax_z = axes[0, 1]
    ax_err = ax_z.twinx()
    has_any_err = False
    for idx, (did, d) in enumerate(sorted(per_drone.items())):
        col = colors[idx % len(colors)]
        tag = f"#{did}" + (f" ({d['hw_label']})" if d["hw_label"] else "")
        ax_z.plot(d["t"], d["z"], color=col, linewidth=1.6, label=f"{tag} Sim Z")
        if any(e > 0.1 for e in d["sr_err_cm"]):
            has_any_err = True
            ax_err.plot(d["t"], d["sr_err_cm"], color=col, linestyle=":", linewidth=1.2, alpha=0.85)
    ax_z.set_title("Altitude Z(t) & Real-vs-Sim Deviation (dotted, right axis)", fontsize=10.5, color="#e6f0ff", fontweight="bold")
    ax_z.set_xlabel("Time (s)")
    ax_z.set_ylabel("Altitude Z (m)", color="#b9d4ff")
    if has_any_err:
        ax_err.set_ylabel("Real-vs-Sim Error (cm)", color="#ffb347")
    ax_z.legend(fontsize=7.5, loc="upper left", framealpha=0.6)

    # 3. Minimum Inter-Drone Separation
    ax_sep = axes[1, 0]
    if flock_t:
        ax_sep.plot(flock_t, flock_min_d, color="#42e39a", linewidth=2.0, label="Min 3D Clearance (m)")
        ax_sep.plot(flock_t, flock_min_dxy, color="#38c6ff", linewidth=1.3, linestyle="--", label="Min Horizontal dXY (m)")
        ax_sep.axhline(0.50, color="#ff5555", linestyle=":", linewidth=1.3, label="0.50m Safety Ref")
    ax_sep.set_title("Inter-Drone Separation Clearance Over Time", fontsize=10.5, color="#e6f0ff", fontweight="bold")
    ax_sep.set_xlabel("Time (s)")
    ax_sep.set_ylabel("Distance (m)")
    ax_sep.legend(fontsize=8, loc="best", framealpha=0.6)

    # 4. Real Battery Voltage
    ax_bat = axes[1, 1]
    any_bat = False
    for idx, (did, d) in enumerate(sorted(per_drone.items())):
        col = colors[idx % len(colors)]
        if any(v > 1.0 for v in d["vbat"]):
            any_bat = True
            tag = f"#{did}" + (f" ({d['hw_label']})" if d["hw_label"] else "")
            ax_bat.plot(d["t"], d["vbat"], color=col, linewidth=1.8, label=f"{tag} Vbat")
    if any_bat:
        ax_bat.axhline(3.00, color="#ff4d4d", linestyle="--", linewidth=1.3, label="3.00V Force-Land Limit")
        ax_bat.axhline(3.65, color="#ffb347", linestyle=":", linewidth=1.1, label="3.65V Pre-Flight Warn")
        ax_bat.set_ylim(2.7, 4.35)
        ax_bat.legend(fontsize=8, loc="best", framealpha=0.6)
    else:
        ax_bat.text(0.5, 0.5, "Virtual-Only Run\n(No Real Hardware Battery Telemetry)",
                    ha="center", va="center", transform=ax_bat.transAxes, color="#93a7c4", fontsize=11)
    ax_bat.set_title("Real Hardware Battery Voltage (V)", fontsize=10.5, color="#e6f0ff", fontweight="bold")
    ax_bat.set_xlabel("Time (s)")
    ax_bat.set_ylabel("Voltage (V)")

    title = os.path.basename(csv_path)
    dur = (max(flock_t) - min(flock_t)) if len(flock_t) >= 2 else 0.0
    min_clr = min(flock_min_d) if flock_min_d else 0.0
    tot_wake = sum(sum(d["in_wake"]) for d in per_drone.values())
    fig.suptitle(f"SwarmLab / SwarmLab SwarmLab Flight Report — {title}  |  Duration: {dur:.1f}s  |  Min Clearance: {min_clr:.2f}m  |  Wake Samples: {tot_wake}",
                 fontsize=12, color="#ffffff", fontweight="bold", y=0.98)

    plt.tight_layout(rect=[0, 0, 1, 0.95])
    fig.savefig(out_png, facecolor=fig.get_facecolor())
    plt.close(fig)
    print(f"[REPORT SAVED] {out_png}")

    if open_after and sys.platform.startswith("win"):
        try:
            os.startfile(out_png)
        except Exception:
            pass
    return out_png


def main():
    parser = argparse.ArgumentParser(description="Generate publication-ready plots from SwarmLab 6-DOF CSV logs.")
    parser.add_argument("csv_file", nargs="?", default=None, help="Path to CSV file (defaults to newest CSV in exports/)")
    parser.add_argument("--out", default=None, help="Output PNG path")
    parser.add_argument("--open", action="store_true", help="Open generated PNG automatically on Windows")
    args = parser.parse_args()

    csv_path = args.csv_file
    if not csv_path:
        repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        csv_path = find_latest_csv([
            os.path.join(repo_root, "exports"),
            os.path.join(repo_root, "simulator", "build", "exports"),
            os.path.join(repo_root, "simulator", "exports"),
        ])
    if not csv_path or not os.path.exists(csv_path):
        print("[REPORT ERROR] Could not find any recorded CSV file.")
        sys.exit(1)

    generate_report(csv_path, out_png=args.out, open_after=args.open)


if __name__ == "__main__":
    main()
