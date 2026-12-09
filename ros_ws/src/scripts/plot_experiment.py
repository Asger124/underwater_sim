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


def find_motion_start(leader, min_velocity=0.01, min_duration=2.0):
    """Find when the leader starts moving significantly.
    
    Args:
        leader: Leader odometry data
        min_velocity: Minimum velocity threshold (m/s)
        min_duration: Minimum duration of sustained motion (seconds)
    
    Returns:
        Time (seconds) when motion starts, or 0 if no sustained motion found
    """
    leader = sorted(leader, key=lambda row: float(row["time_s"]))
    
    times = np.array([float(row["time_s"]) for row in leader])
    positions = np.array([[float(row[f"{axis}_m"]) for axis in "xyz"] for row in leader])
    
    # Calculate velocities
    if len(times) < 2:
        return 0
    
    dt = np.diff(times)
    displacements = np.linalg.norm(np.diff(positions, axis=0), axis=1)
    velocities = displacements / np.maximum(dt, 0.001)  # Avoid division by zero
    
    # Find first point where velocity exceeds threshold for sustained duration
    motion_mask = velocities >= min_velocity
    
    for i in range(len(motion_mask)):
        if np.any(motion_mask[i:]):
            # Check if motion continues for min_duration
            future_times = times[i+1:]
            future_motions = motion_mask[i:]
            
            # Find contiguous motion period
            motion_end = np.where(~future_motions)[0]
            if len(motion_end) > 0:
                motion_duration = future_times[motion_end[0]] - times[i]
            else:
                motion_duration = future_times[-1] - times[i]
            
            if motion_duration >= min_duration:
                return float(times[i])
    
    return 0


def find_motion_start_by_thrusters(thrusters, threshold=0.001):
    """Find when thruster commands first appear (mission start).
    
    Args:
        thrusters: Thruster command data
        threshold: Minimum command value to consider as active
    
    Returns:
        Time (seconds) when first thruster command appears, or 0 if none found
    """
    thrusters = sorted(thrusters, key=lambda row: float(row["time_s"]))
    
    for row in thrusters:
        commands = [float(row[f"thruster_{i}_setpoint"]) for i in range(1, 9)]
        if any(abs(cmd) >= threshold for cmd in commands):
            return float(row["time_s"])
    
    return 0


def find_motion_end_by_thrusters(thrusters, threshold=0.001, min_duration=1.0):
    """Find when thruster commands stop changing (mission ends).
    
    Args:
        thrusters: Thruster command data
        threshold: Minimum change in any thruster to consider as active
        min_duration: Minimum duration of no changes to declare mission end (seconds)
    
    Returns:
        Time (seconds) when thrusters stop commanding, or last timestamp if no clear end
    """
    thrusters = sorted(thrusters, key=lambda row: float(row["time_s"]))
    
    times = np.array([float(row["time_s"]) for row in thrusters])
    
    # Extract thruster commands
    commands = []
    for row in thrusters:
        cmd = np.array([float(row[f"thruster_{i}_setpoint"]) for i in range(1, 9)])
        commands.append(cmd)
    commands = np.array(commands)
    
    if len(times) < 2:
        return float(times[-1]) if len(times) > 0 else 0
    
    # Calculate change in commands
    command_diffs = np.linalg.norm(np.diff(commands, axis=0), axis=1)
    
    # Find first point where commands stop changing significantly
    is_active = command_diffs >= threshold
    
    # Look for sustained period of no changes
    min_points = max(1, int(min_duration * 10))  # Rough estimate based on ~10Hz data
    
    # Find the last time there's activity (from the end, search backwards)
    for i in range(len(is_active) - 1, min_points - 1, -1):
        if np.any(is_active[max(0, i - min_points):i]):
            # Found the last activity period, return a bit after
            return float(times[min(i + 1, len(times) - 1)])
    
    # If no clear end, return last time
    return float(times[-1])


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


def plot_paths(leader, follower, plane, output_dir, trim_start_s=0, trim_end_s=None):
    """Plot robot paths with desired setpoint overlaid."""
    fig, ax = plt.subplots()
    x_column = f"{plane[0]}_m"
    y_column = f"{plane[1]}_m"
    
    if trim_end_s is None:
        trim_end_s = float('inf')
    
    # Trim data to mission window
    leader_trimmed = [row for row in leader if trim_start_s <= float(row["time_s"]) <= trim_end_s]
    follower_trimmed = [row for row in follower if trim_start_s <= float(row["time_s"]) <= trim_end_s]
    
    leader_x = [float(row[x_column]) for row in leader_trimmed]
    leader_y = [float(row[y_column]) for row in leader_trimmed]
    
    follower_x = [float(row[x_column]) for row in follower_trimmed]
    follower_y = [float(row[y_column]) for row in follower_trimmed]
    
    ax.plot(leader_x, leader_y, label="Leader")
    ax.plot(follower_x, follower_y, label="Follower")
    
    # Plot desired setpoint path (1 m behind the tag)
    if leader_trimmed:
        # Desired offset is 1 m in the backward direction (TAG_OUTWARD_DIRECTION)
        desired_offset = FOLLOW_DISTANCE * TAG_OUTWARD_DIRECTION
        desired_positions = np.array([world_position(row, desired_offset) for row in leader_trimmed])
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


def plot_tracking_error(leader, follower, output_dir, trim_start_s=0, trim_end_s=None):
    """Plot tracking error with RMSE calculation."""
    if trim_end_s is None:
        trim_end_s = float('inf')
    
    times, errors, _, _ = tracking_error(leader, follower)
    
    # Trim data
    mask = (times >= trim_start_s) & (times <= trim_end_s)
    times = times[mask]
    errors = errors[mask]
    
    if len(times) == 0:
        print(f"Warning: No data in trim range [{trim_start_s}, {trim_end_s}]")
        trim_end_s = float('inf')
        mask = times >= trim_start_s
        times, errors, _, _ = tracking_error(leader, follower)
        times = times[mask]
        errors = errors[mask]
    
    # Normalize time to start at 0
    times = times - trim_start_s
    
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


def plot_error_components(leader, follower, output_dir, specific_axis=None, trim_start_s=0, trim_end_s=None):
    """Plot X, Y, Z error components separately to analyze directional errors."""
    if trim_end_s is None:
        trim_end_s = float('inf')
    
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
    
    # Trim data
    trim_mask = (follower_times >= trim_start_s) & (follower_times <= trim_end_s)
    follower_times = follower_times[trim_mask]
    component_errors = component_errors[trim_mask]
    
    # Normalize time to start at 0
    follower_times = follower_times - trim_start_s
    
    axis_names = ['X', 'Y', 'Z']
    
    # Always plot all three axes in subplots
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


def plot_detections(detections, output_dir, trim_start_s=0, trim_end_s=None):
    """Plot AprilTag detections with aggregation for readability."""
    if trim_end_s is None:
        trim_end_s = float('inf')
    
    # Trim data
    detections_trimmed = [row for row in detections if trim_start_s <= float(row["time_s"]) <= trim_end_s]
    
    if not detections_trimmed:
        fig, ax = plt.subplots()
        ax.text(0.5, 0.5, "No detection messages recorded", ha="center",
                va="center", transform=ax.transAxes)
        ax.set_xlabel("Time (s)")
        ax.set_ylabel("Tag 0 detected")
        ax.set_title("AprilTag detections")
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(output_dir / "detections.png", dpi=150)
        plt.close(fig)
        return
    
    times = np.array([float(row["time_s"]) for row in detections_trimmed])
    detected = [int(row["tag_0_detected"]) for row in detections_trimmed]
    
    # Normalize time to start at 0
    times = times - trim_start_s
    
    # Aggregate data: take mean over windows to reduce point density
    window_size = max(1, len(times) // 100)  # Keep ~100 points max
    if window_size > 1:
        aggregated_times = []
        aggregated_detected = []
        for i in range(0, len(times), window_size):
            window_end = min(i + window_size, len(times))
            aggregated_times.append(np.mean(times[i:window_end]))
            aggregated_detected.append(np.mean(detected[i:window_end]))
        times = aggregated_times
        detected = aggregated_detected
    
    fig, ax = plt.subplots()
    ax.scatter(times, detected, s=20, alpha=0.6)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Tag 0 detected")
    ax.set_yticks([0, 1], ["No", "Yes"])
    ax.set_ylim(-0.2, 1.2)
    ax.set_title("AprilTag detections")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    fig.savefig(output_dir / "detections.png", dpi=150)
    plt.close(fig)


def plot_speed(leader, follower, output_dir, trim_start_s=0, trim_end_s=None):
    """Plot speed/velocity of both leader and follower robots."""
    if trim_end_s is None:
        trim_end_s = float('inf')
    
    leader = sorted(leader, key=lambda row: float(row["time_s"]))
    follower = sorted(follower, key=lambda row: float(row["time_s"]))
    
    def calculate_speed(data):
        """Calculate speed from position data."""
        times = np.array([float(row["time_s"]) for row in data])
        positions = np.array([[float(row[f"{axis}_m"]) for axis in "xyz"] for row in data])
        
        if len(times) < 2:
            return times, np.array([])
        
        dt = np.diff(times)
        displacements = np.linalg.norm(np.diff(positions, axis=0), axis=1)
        speeds = displacements / np.maximum(dt, 0.001)
        
        # Prepend first point (assume zero speed)
        speeds = np.concatenate([[0], speeds])
        return times, speeds
    
    leader_times, leader_speeds = calculate_speed(leader)
    follower_times, follower_speeds = calculate_speed(follower)
    
    # Trim data
    leader_mask = (leader_times >= trim_start_s) & (leader_times <= trim_end_s)
    leader_times = leader_times[leader_mask]
    leader_speeds = leader_speeds[leader_mask]
    
    follower_mask = (follower_times >= trim_start_s) & (follower_times <= trim_end_s)
    follower_times = follower_times[follower_mask]
    follower_speeds = follower_speeds[follower_mask]
    
    # Normalize time to start at 0
    leader_times = leader_times - trim_start_s
    follower_times = follower_times - trim_start_s
    
    fig, ax = plt.subplots()
    ax.plot(leader_times, leader_speeds, label="Leader")
    ax.plot(follower_times, follower_speeds, label="Follower")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Speed (m/s)")
    ax.set_title("Robot speeds")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(output_dir / "speed.png", dpi=150)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv_dir", type=Path, help="Directory containing exported CSV files")
    parser.add_argument("--plane", choices=("xy", "xz", "yz"), default="xy",
                        help="World-coordinate plane for the path plot (default: xy)")
    parser.add_argument("--trim-start", type=float, default=None,
                        help="Trim data to start from this time in seconds (default: auto-detect)")
    args = parser.parse_args()

    leader = read_csv(args.csv_dir / "leader.csv")
    follower = read_csv(args.csv_dir / "follower.csv")
    detections = read_csv(args.csv_dir / "detections.csv")
    leader_thrusters = read_csv(args.csv_dir / "leader_thrusters.csv")
    
    if not leader or not follower:
        raise ValueError("Both leader.csv and follower.csv must contain odometry data")

    # Find motion start time using thruster commands
    if args.trim_start is not None:
        trim_start_s = args.trim_start
    else:
        trim_start_s = find_motion_start_by_thrusters(leader_thrusters)
        if trim_start_s <= 0:
            # Fallback to velocity-based detection if no thruster commands
            trim_start_s = find_motion_start(leader)
    
    # Find motion end time by looking at when thruster commands stop
    trim_end_s = find_motion_end_by_thrusters(leader_thrusters)
    # Add a 2-second buffer to ensure we have tracking data after thrusters stop
    trim_end_s = min(trim_end_s + 2.0, float('inf'))
    
    # Plot paths
    plot_paths(leader, follower, args.plane, args.csv_dir, trim_start_s, trim_end_s)
    
    plot_tracking_error(leader, follower, args.csv_dir, trim_start_s, trim_end_s)
    plot_error_components(leader, follower, args.csv_dir, None, trim_start_s, trim_end_s)
    plot_detections(detections, args.csv_dir, trim_start_s, trim_end_s)
    plot_speed(leader, follower, args.csv_dir, trim_start_s, trim_end_s)
    
    print(f"Saved paths.png, tracking_error.png, error_components.png, detections.png and speed.png in {args.csv_dir}")
    print(f"Data trimmed from {trim_start_s:.1f}s to {trim_end_s:.1f}s")


if __name__ == "__main__":
    main()
