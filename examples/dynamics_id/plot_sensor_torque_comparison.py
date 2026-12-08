#!/usr/bin/env python3
"""Plot sensor, drive torque (when present), and identified gravity from the read-only CSV."""

import argparse
import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
from matplotlib import pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("image", type=Path)
    parser.add_argument("--title", help="Override the title inferred from the arm in the CSV")
    args = parser.parse_args()

    joints = {}
    with args.csv_file.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        has_drive_torque = 'drive_torque_nm' in (reader.fieldnames or [])
        for row in reader:
            joints.setdefault(row["joint"], []).append(row)
    arm = next(iter(joints), "").partition("_")[0]
    joint_names = [f"{arm}_Joint{i}" for i in range(1, 8)]
    if arm not in {"Left", "Right"} or set(joints) != set(joint_names):
        parser.error("expected samples for all seven joints of one arm")

    fig, axes = plt.subplots(4, 2, figsize=(12, 8), sharex=True, layout="constrained")
    for name, ax in zip(joint_names, axes.flat):
        rows = joints[name]
        times = [float(row["time_s"]) for row in rows]
        measured = [float(row["sensor_nm"]) for row in rows]
        predicted = [float(row["model_gravity_nm"]) for row in rows]
        usable = [
            m - p
            for row, m, p in zip(rows, measured, predicted)
            if row["stationary"] == "1" and float(row["sensor_mv"]) != 0
        ]
        ax.plot(times, measured, color="#087e8b", linewidth=1.3, label="Sensor")
        ax.plot(times, predicted, color="#ce6024", linestyle="--", linewidth=1.3, label="Model gravity")
        if has_drive_torque:
            drive_torque = [float(row["drive_torque_nm"]) for row in rows]
            ax.plot(times, drive_torque, color="#5267ad", linewidth=1.15, label="Drive actual torque")
        if all(float(row["sensor_mv"]) == 0 for row in rows):
            detail = "sensor PDO stayed at 0 mV"
        elif usable:
            mean = sum(usable) / len(usable)
            rms = math.sqrt(sum(e * e for e in usable) / len(usable))
            detail = f"static Δ mean {mean:+.2f} · RMS {rms:.2f} N·m"
        else:
            detail = "no usable static samples"
        ax.set_title(f"{name}  |  {detail}", loc="left", fontsize=9)
        ax.set_ylabel("N·m")
        ax.grid(alpha=0.22)
    legend_ax = axes.flat[-1]
    legend_ax.set_axis_off()
    handles, labels = axes.flat[0].get_legend_handles_labels()
    legend_ax.legend(handles, labels, loc="center", frameon=False)
    for ax in (axes[3, 0], axes[2, 1]):
        ax.set_xlabel("Time (s)")
        ax.tick_params(labelbottom=True)
    title = args.title or f"{arm} arm · measured torque vs. identified gravity"
    fig.suptitle(title, fontweight="bold")
    fig.savefig(args.image, dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    main()
