#!/usr/bin/env python3
"""Plot a leader-follower experiment exported by RUN_EXPERIMENTS.md."""

import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


# Positions in each robot's body frame, in metres (bluerov2.scn).
TAG_POSITION = np.array([-0.40, 0.0, 0.0])
CAMERA_POSITION = np.array([0.16, -0.0725, 0.15])
FOLLOW_DISTANCE = 1.0
TAG_OUTWARD_DIRECTION = np.array([-1.0, 0.0, 0.0])

# Do not interpolate a desired position across long gaps in leader odometry.
MAX_LEADER_GAP_SECONDS = 5.0


def read_csv(path):
    with path.open(newline="") as file:
        return list(csv.DictReader(file))


def world_position(row, offset):
    """Apply a body-frame offset to the world position and orientation."""
    position = np.array([float(row[f"{axis}_m"]) for axis in "xyz"])
    quaternion = np.array([float(row[f"q{axis}"]) for axis in "xyzw"])
    norm = np.linalg.norm(quaternion)
    if norm == 0:
        raise ValueError("Odometry contains a zero-length orientation quaternion")
    quaternion /= norm
    vector, w = quaternion[:3], quaternion[3]
    cross = 2 * np.cross(vector, offset)
    return position + offset + w * cross + np.cross(vector, cross)


def tracking_error(leader, follower):
    """Calculate ground-truth distance from the camera to the desired point."""
    leader = sorted(leader, key=lambda row: float(row["time_s"]))
    follower = sorted(follower, key=lambda row: float(row["time_s"]))
    leader_times = np.array([float(row["time_s"]) for row in leader])
    follower_times = np.array([float(row["time_s"]) for row in follower])

    desired_offset = TAG_POSITION + FOLLOW_DISTANCE * TAG_OUTWARD_DIRECTION
    desired_positions = np.array([world_position(row, desired_offset) for row in leader])
    camera_positions = np.array([world_position(row, CAMERA_POSITION) for row in follower])

    # Interpolate the desired world position at each follower timestamp.
    desired_at_follower = np.column_stack([
        np.interp(follower_times, leader_times, desired_positions[:, axis])
        for axis in range(3)
    ])
    errors = np.linalg.norm(desired_at_follower - camera_positions, axis=1)

    # Mark samples outside the recording or in long odometry gaps as unknown.
    right = np.clip(np.searchsorted(leader_times, follower_times), 0, len(leader_times) - 1)
    left = np.maximum(right - 1, 0)
    within_recording = (follower_times >= leader_times[0]) & (follower_times <= leader_times[-1])
    exact_sample = follower_times == leader_times[right]
    short_gap = leader_times[right] - leader_times[left] <= MAX_LEADER_GAP_SECONDS
    errors[~(within_recording & (exact_sample | short_gap))] = np.nan
    return follower_times, errors


def plot_paths(leader, follower, plane, output_dir):
    fig, ax = plt.subplots()
    x_column = f"{plane[0]}_m"
    y_column = f"{plane[1]}_m"
    ax.plot([float(row[x_column]) for row in leader],
            [float(row[y_column]) for row in leader], label="Leader")
    ax.plot([float(row[x_column]) for row in follower],
            [float(row[y_column]) for row in follower], label="Follower")
    ax.set_xlabel(f"World {plane[0]} (m)")
    ax.set_ylabel(f"World {plane[1]} (m)")
    ax.set_title("Robot centre paths")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / "paths.png", dpi=150)
    plt.close(fig)


def plot_tracking_error(leader, follower, output_dir):
    times, errors = tracking_error(leader, follower)
    if not np.isfinite(errors).any():
        raise ValueError("No matching leader and follower odometry times")
    fig, ax = plt.subplots()
    ax.plot(times, errors)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Distance from setpoint (m)")
    ax.set_title("Ground-truth tracking error")
    ax.grid(True)
    fig.tight_layout()
    fig.savefig(output_dir / "tracking_error.png", dpi=150)
    plt.close(fig)


def plot_detections(detections, output_dir):
    fig, ax = plt.subplots()
    if detections:
        ax.scatter(
            [float(row["time_s"]) for row in detections],
            [int(row["tag_0_detected"]) for row in detections],
            s=12,
        )
    else:
        ax.text(0.5, 0.5, "No detection messages recorded", ha="center",
                va="center", transform=ax.transAxes)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Tag 0 detected")
    ax.set_yticks([0, 1], ["No", "Yes"])
    ax.set_ylim(-0.2, 1.2)
    ax.set_title("AprilTag detections")
    ax.grid(True)
    fig.tight_layout()
    fig.savefig(output_dir / "detections.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_dir", type=Path, help="Directory containing exported CSV files")
    parser.add_argument("--plane", choices=("xy", "xz", "yz"), default="xy",
                        help="World-coordinate plane for the path plot (default: xy)")
    args = parser.parse_args()

    leader = read_csv(args.csv_dir / "leader.csv")
    follower = read_csv(args.csv_dir / "follower.csv")
    detections = read_csv(args.csv_dir / "detections.csv")
    if not leader or not follower:
        raise ValueError("Both leader.csv and follower.csv must contain odometry data")

    plot_paths(leader, follower, args.plane, args.csv_dir)
    plot_tracking_error(leader, follower, args.csv_dir)
    plot_detections(detections, args.csv_dir)
    print(f"Saved paths.png, tracking_error.png and detections.png in {args.csv_dir}")


if __name__ == "__main__":
    main()
