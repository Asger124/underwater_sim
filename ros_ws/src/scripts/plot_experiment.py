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
    return follower_times, errors, desired_at_follower, camera_positions


def plot_paths(leader, follower, plane, desired_positions, output_dir):
    """Plot robot paths with desired setpoint overlaid."""
    fig, ax = plt.subplots(figsize=(10, 8))
    x_column = f"{plane[0]}_m"
    y_column = f"{plane[1]}_m"
    
    ax.plot([float(row[x_column]) for row in leader],
            [float(row[y_column]) for row in leader], label="Leader")
    ax.plot([float(row[x_column]) for row in follower],
            [float(row[y_column]) for row in follower], label="Follower")
    
    # Plot desired setpoint path as dotted line
    if desired_positions is not None:
        plane_indices = [ord(c) - ord('x') for c in plane]
        ax.plot(desired_positions[:, plane_indices[0]],
                desired_positions[:, plane_indices[1]], 
                label="Desired setpoint", linestyle='--', linewidth=1)
    
    ax.set_xlabel(f"World {plane[0]} (m)")
    ax.set_ylabel(f"World {plane[1]} (m)")
    ax.set_title("Robot paths")
    ax.set_aspect("equal", adjustable="datalim")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / "paths.png", dpi=150)
    plt.close(fig)


def plot_tracking_error(leader, follower, output_dir):
    """Plot tracking error with RMSE calculation."""
    times, errors, _, _ = tracking_error(leader, follower)
    
    valid_errors = errors[np.isfinite(errors)]
    if len(valid_errors) == 0:
        raise ValueError("No matching leader and follower odometry times")
    
    rmse = np.sqrt(np.mean(valid_errors ** 2))
    
    fig, ax = plt.subplots()
    ax.plot(times, errors)
    ax.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Error from setpoint (m)")
    ax.set_title(f"Tracking error (RMSE: {rmse:.4f} m)")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(output_dir / "tracking_error.png", dpi=150)
    plt.close(fig)


def plot_error_components(leader, follower, output_dir, specific_axis=None):
    """Plot X, Y, Z error components separately to analyze directional errors.
    
    Args:
        leader: Leader odometry data
        follower: Follower odometry data
        output_dir: Output directory for plots
        specific_axis: If specified (0, 1, or 2 for X, Y, Z), plot only that axis.
                      If None, plot all three axes.
    """
    leader = sorted(leader, key=lambda row: float(row["time_s"]))
    follower = sorted(follower, key=lambda row: float(row["time_s"]))
    leader_times = np.array([float(row["time_s"]) for row in leader])
    follower_times = np.array([float(row["time_s"]) for row in follower])

    desired_offset = TAG_POSITION + FOLLOW_DISTANCE * TAG_OUTWARD_DIRECTION
    desired_positions = np.array([world_position(row, desired_offset) for row in leader])
    camera_positions = np.array([world_position(row, CAMERA_POSITION) for row in follower])

    desired_at_follower = np.column_stack([
        np.interp(follower_times, leader_times, desired_positions[:, axis])
        for axis in range(3)
    ])
    
    component_errors = desired_at_follower - camera_positions
    
    right = np.clip(np.searchsorted(leader_times, follower_times), 0, len(leader_times) - 1)
    left = np.maximum(right - 1, 0)
    within_recording = (follower_times >= leader_times[0]) & (follower_times <= leader_times[-1])
    exact_sample = follower_times == leader_times[right]
    short_gap = leader_times[right] - leader_times[left] <= MAX_LEADER_GAP_SECONDS
    valid_mask = within_recording & (exact_sample | short_gap)
    
    for axis in range(3):
        component_errors[~valid_mask, axis] = np.nan
    
    axis_names = ['X', 'Y', 'Z']
    
    if specific_axis is not None:
        # Single axis plot
        fig, ax = plt.subplots()
        errors = component_errors[:, specific_axis]
        valid = np.isfinite(errors)
        
        rmse = np.sqrt(np.mean(errors[valid] ** 2)) if np.any(valid) else 0
        
        ax.plot(follower_times, errors)
        ax.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
        ax.set_ylabel(f"{axis_names[specific_axis]} error (m)")
        ax.set_xlabel("Time (s)")
        ax.set_title(f"{axis_names[specific_axis]}-axis error (RMSE: {rmse:.4f} m)")
        ax.grid(True, alpha=0.3)
        
        fig.tight_layout()
        filename = f"error_{axis_names[specific_axis].lower()}.png"
        fig.savefig(output_dir / filename, dpi=150)
        plt.close(fig)
        return filename
    else:
        # All three axes in subplots
        fig, axes = plt.subplots(3, 1)
        
        for axis, ax in enumerate(axes):
            errors = component_errors[:, axis]
            valid = np.isfinite(errors)
            
            rmse = np.sqrt(np.mean(errors[valid] ** 2)) if np.any(valid) else 0
            
            ax.plot(follower_times, errors)
            ax.axhline(y=0, color='k', linestyle='-', linewidth=0.5)
            ax.set_ylabel(f"{axis_names[axis]} error (m)")
            ax.set_title(f"{axis_names[axis]}-axis (RMSE: {rmse:.4f} m)")
            ax.grid(True, alpha=0.3)
        
        axes[-1].set_xlabel("Time (s)")
        fig.tight_layout()
        fig.savefig(output_dir / "error_components.png", dpi=150)
        plt.close(fig)
        return "error_components.png"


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
    parser.add_argument("--error-axis", choices=("x", "y", "z", "all"), default="all",
                        help="Which axis to plot for error analysis: x, y, z, or all (default: all)")
    args = parser.parse_args()

    leader = read_csv(args.csv_dir / "leader.csv")
    follower = read_csv(args.csv_dir / "follower.csv")
    detections = read_csv(args.csv_dir / "detections.csv")
    if not leader or not follower:
        raise ValueError("Both leader.csv and follower.csv must contain odometry data")

    # Get desired positions for paths plot
    _, _, desired_positions, _ = tracking_error(leader, follower)
    
    plot_paths(leader, follower, args.plane, desired_positions, args.csv_dir)
    plot_tracking_error(leader, follower, args.csv_dir)
    
    # Plot error components with optional specific axis
    axis_map = {"x": 0, "y": 1, "z": 2, "all": None}
    specific_axis = axis_map[args.error_axis]
    error_filename = plot_error_components(leader, follower, args.csv_dir, specific_axis)
    
    plot_detections(detections, args.csv_dir)
    print(f"Saved paths.png, tracking_error.png, {error_filename} and detections.png in {args.csv_dir}")


if __name__ == "__main__":
    main()
