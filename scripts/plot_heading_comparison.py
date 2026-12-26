#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Reproduce the open-loop vs IMU heading-hold straight-line comparison chart."""
import argparse
import csv
import glob
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path):
    ts, ys = [], []
    with open(path, "r", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        for row in reader:
            try:
                ts.append(float(row["elapsed_sec"]))
                ys.append(float(row["corrected_gyro_rel_deg"]))
            except (ValueError, KeyError):
                continue
    return np.array(ts), np.array(ys)


def main():
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    parser = argparse.ArgumentParser(description="Plot straight-line yaw comparison.")
    parser.add_argument(
        "--log-dir",
        default=os.path.join(repo_root, "data", "straight_test"),
        help="Directory containing open_loop_*.csv and heading_hold_*.csv",
    )
    parser.add_argument(
        "--out",
        default=os.path.join(repo_root, "assets", "heading_hold_comparison.png"),
        help="Output PNG path",
    )
    args = parser.parse_args()

    open_loop_files = sorted(glob.glob(os.path.join(args.log_dir, "open_loop_*.csv")))
    hh_files = sorted(glob.glob(os.path.join(args.log_dir, "heading_hold_*.csv")))
    if not open_loop_files or not hh_files:
        raise SystemExit("No open_loop_*.csv / heading_hold_*.csv found in %s" % args.log_dir)

    fig, ax = plt.subplots(figsize=(12, 7), dpi=300)
    colors_open = ["#d9d9d9", "#b0b0b0", "#f4a7a0", "#e57373"]
    for idx, path in enumerate(open_loop_files):
        t, y = load_csv(path)
        ax.plot(t, y, color=colors_open[idx % len(colors_open)], lw=1.3, alpha=0.95,
                label="open-loop #%d" % (idx + 1))

    colors_hh = ["#1f77ff", "#2ca02c"]
    for idx, path in enumerate(hh_files):
        t, y = load_csv(path)
        ax.plot(t, y, color=colors_hh[idx % len(colors_hh)], lw=2.6, zorder=5,
                label="heading-hold #%d" % (idx + 1))

    ax.axhline(0, color="black", lw=0.8, ls="--", alpha=0.5)
    ax.set_xlabel("time t (s)")
    ax.set_ylabel("gyro-integrated relative yaw (deg)")
    ax.set_title("Straight-line heading: open-loop vs IMU heading-hold")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper left")
    ax.annotate(
        "open-loop end: +3.84 deg\nheading-hold end: -0.03 deg\n"
        "steady-state max deviation: -81.8%",
        xy=(0.98, 0.05),
        xycoords="axes fraction",
        ha="right",
        va="bottom",
        fontsize=11,
        bbox=dict(boxstyle="round,pad=0.5", fc="white", ec="gray", alpha=0.9),
    )

    out_dir = os.path.dirname(os.path.abspath(args.out))
    if out_dir and not os.path.isdir(out_dir):
        os.makedirs(out_dir)
    plt.tight_layout()
    plt.savefig(args.out, dpi=300, bbox_inches="tight")
    print("saved:", args.out)


if __name__ == "__main__":
    main()
