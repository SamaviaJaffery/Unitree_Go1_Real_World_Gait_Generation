#!/usr/bin/env python3
"""Plot one Go1 canter diagnostic CSV without opening a display."""

import argparse
import csv
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt


LEGS = ("FR", "FL", "RR", "RL")
JOINTS = ("Hip", "Thigh", "Knee")
SPEED_LIMIT = 12
LEG_COLORS = ("tab:blue", "tab:orange", "tab:green", "tab:purple")
VELOCITY_SIGNALS = (
    ("dq_raw_target", "Raw IK target", "tab:orange", ":"),
    ("dq_command", "Sent target", "tab:green", "--"),
    ("dq_measured", "Measured", "tab:blue", "-"),
)


def read_recording(path):
    columns = {"elapsed_s", "segment", "fault", "vx_command_world", "vy_command_world",
               "com_vx", "com_vy"}
    for leg in LEGS:
        columns.update((f"contact_{leg}", f"foot_force_raw_{leg}"))
    for signal in ("dq_measured", "dq_raw_target", "dq_command", "tau_command", "tau_estimated"):
        columns.update(f"{signal}_{i}" for i in range(12))

    with path.open(newline="") as stream:
        header = next(csv.reader(stream), [])
        if "elapsed_s" not in header or "dq_measured_0" not in header:
            raise ValueError("expected a canter diagnostic CSV with joint feedback")
        if not any(line.strip() for line in stream):
            raise ValueError("recording has no samples")

    indices = [i for i, name in enumerate(header) if name in columns]
    samples = np.loadtxt(path, delimiter=",", skiprows=1, usecols=indices, ndmin=2)
    return {header[i]: samples[:, j] for j, i in enumerate(indices)}


def plot_recording(path):
    data = read_recording(path)
    t = data["elapsed_s"]
    segment = data.get("segment", np.zeros(t.size))
    boundaries = np.where(np.diff(segment) != 0)[0] + 1
    # Break lines across exits from canter while retaining the first sample of each segment.
    timeline = np.insert(t, boundaries, np.nan)
    fault_indices = np.flatnonzero(data.get("fault", np.zeros(t.size)) > 0)
    fault_times = t[fault_indices]

    def plot(ax, column, label, **kwargs):
        if column in data and np.isfinite(data[column]).any():
            ax.plot(timeline, np.insert(data[column], boundaries, np.nan),
                    label=label, marker="." if t.size == 1 else None, **kwargs)

    def save(fig, axes, suffix):
        for ax in axes:
            for fault_time in fault_times:
                ax.axvline(fault_time, color="tab:red", linewidth=0.8, alpha=0.6)
            ax.grid(alpha=0.2)
        fig.tight_layout()
        output = path.with_name(f"{path.stem}-{suffix}.png")
        fig.savefig(output, dpi=150)
        plt.close(fig)
        print(f"Plot: {output}")

    def joint_speed(ax, joint):
        for signal, label, color, style in VELOCITY_SIGNALS:
            plot(ax, f"{signal}_{joint}", label, color=color, linestyle=style, linewidth=1)
        for limit in (-SPEED_LIMIT, SPEED_LIMIT):
            ax.axhline(limit, color="tab:red", linestyle="--", linewidth=0.7, alpha=0.6,
                       label="±12 rad/s cutoff" if limit > 0 else None)

    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(12, 8))
    fig.suptitle("Canter overview · vertical red lines mark faults")
    for direction, color in zip(("x", "y"), LEG_COLORS):
        plot(axes[0], f"com_v{direction}", f"Estimated v{direction}", color=color)
        plot(axes[0], f"v{direction}_command_world", f"Command v{direction}",
             color=color, linestyle="--")
    axes[0].set_ylabel("CoM velocity (m/s)")
    for offset, (leg, color) in enumerate(zip(LEGS, LEG_COLORS)):
        column = f"contact_{leg}"
        if column in data:
            values = np.insert(data[column], boundaries, np.nan)
            axes[1].step(timeline, offset + 0.65 * values, where="post", color=color)
        plot(axes[2], f"foot_force_raw_{leg}", leg, color=color)
    axes[1].set_yticks(np.arange(len(LEGS)) + 0.32)
    axes[1].set_yticklabels(LEGS)
    axes[1].set_ylabel("Scheduled stance")
    axes[2].set_ylabel("Foot force (raw counts)")
    axes[2].set_xlabel("Elapsed time (s)")
    for ax in (axes[0], axes[2]):
        if ax.lines:
            ax.legend(loc="upper right", ncol=2)
    save(fig, axes, "overview")

    fig, axes = plt.subplots(4, 3, sharex=True, figsize=(13, 10))
    fig.suptitle("Joint velocities (rad/s) · vertical red lines mark faults")
    for joint, ax in enumerate(axes.flat):
        ax.set_title(f"{LEGS[joint // 3]} {JOINTS[joint % 3]}")
        joint_speed(ax, joint)
    axes[0, 0].legend(fontsize=8, loc="upper right")
    for ax in axes[-1]:
        ax.set_xlabel("Elapsed time (s)")
    save(fig, axes.flat, "joint-speeds")

    if fault_indices.size:
        last_fault = fault_indices[-1]
        # Pick the fastest joint in the fault sample, even for older recordings.
        speeds = [abs(data[signal][last_fault]) if signal in data else np.nan
                  for signal in (f"dq_measured_{i}" for i in range(12))]
        joint = int(np.nanargmax(speeds)) if np.isfinite(speeds).any() else 0
        fig, axes = plt.subplots(2, 1, sharex=True, figsize=(10, 6))
        fig.suptitle(f"Last fault · {LEGS[joint // 3]} {JOINTS[joint % 3]}")
        joint_speed(axes[0], joint)
        axes[0].set_ylabel("Joint velocity (rad/s)")
        plot(axes[1], f"tau_command_{joint}", "Sent torque")
        plot(axes[1], f"tau_estimated_{joint}", "Estimated motor torque")
        axes[1].set_ylabel("Torque (N·m)")
        axes[1].set_xlabel("Elapsed time (s)")
        # Limit the window to the fault rather than squeezing a short event into the full run.
        axes[1].set_xlim(t[last_fault] - 0.25, t[last_fault] + 0.02)
        for ax in axes:
            if ax.lines:
                ax.legend(loc="upper left")
        save(fig, axes, "fault")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    try:
        plot_recording(args.recording)
    except (OSError, ValueError) as error:
        parser.exit(1, f"Could not plot {args.recording}: {error}\n")
