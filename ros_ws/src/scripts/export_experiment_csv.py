#!/usr/bin/env python3
"""Export an experiment ROS bag to the CSV files used by plot_experiment.py."""

import argparse
import csv
import math
from pathlib import Path

import rosbag2_py
from apriltag_msgs.msg import AprilTagDetectionArray
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from std_msgs.msg import Float64MultiArray


def write_odometry(writer, msg, time_s):
    position = msg.pose.pose.position
    orientation = msg.pose.pose.orientation
    velocity = msg.twist.twist.linear
    header_time_s = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
    speed = math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)

    writer.writerow([
        time_s, header_time_s,
        position.x, position.y, position.z,
        orientation.x, orientation.y, orientation.z, orientation.w,
        velocity.x, velocity.y, velocity.z, speed,
    ])


def write_detection(writer, msg, time_s):
    header_time_s = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
    tag = next((detection for detection in msg.detections if detection.id == 0), None)

    writer.writerow([
        time_s, header_time_s, int(tag is not None), len(msg.detections),
        tag.centre.x if tag else "",
        tag.centre.y if tag else "",
        tag.decision_margin if tag else "",
    ])


def export_bag(bag_path, output_path):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    output_path.mkdir(parents=True, exist_ok=True)
    paths = {
        "leader": output_path / "leader.csv",
        "follower": output_path / "follower.csv",
        "leader_thrusters": output_path / "leader_thrusters.csv",
        "follower_thrusters": output_path / "follower_thrusters.csv",
        "detections": output_path / "detections.csv",
    }
    if any(path.exists() for path in paths.values()):
        raise FileExistsError(f"CSV files already exist in {output_path}; choose another directory")

    odom_fields = [
        "time_s", "header_time_s", "x_m", "y_m", "z_m",
        "qx", "qy", "qz", "qw", "vx_m_s", "vy_m_s", "vz_m_s", "speed_m_s",
    ]
    counts = {name: 0 for name in paths}
    with (
        paths["leader"].open("x", newline="") as leader_file,
        paths["follower"].open("x", newline="") as follower_file,
        paths["leader_thrusters"].open("x", newline="") as leader_thruster_file,
        paths["follower_thrusters"].open("x", newline="") as follower_thruster_file,
        paths["detections"].open("x", newline="") as detection_file,
    ):
        odom_writers = {
            "/bluerov2/odometry": ("leader", csv.writer(leader_file)),
            "/bluerov2_2/odometry": ("follower", csv.writer(follower_file)),
        }
        for _, writer in odom_writers.values():
            writer.writerow(odom_fields)

        thruster_writers = {
            "/bluerov2/setpoint/pwm": ("leader_thrusters", csv.writer(leader_thruster_file)),
            "/bluerov2_2/setpoint/pwm": ("follower_thrusters", csv.writer(follower_thruster_file)),
        }
        for _, writer in thruster_writers.values():
            writer.writerow(["time_s"] + [f"thruster_{i}_setpoint" for i in range(1, 9)])

        detection_writer = csv.writer(detection_file)
        detection_writer.writerow([
            "time_s", "header_time_s", "tag_0_detected",
            "detection_count", "center_x_px", "center_y_px", "decision_margin",
        ])

        bag_start_ns = None
        while reader.has_next():
            topic, data, bag_time_ns = reader.read_next()
            if bag_start_ns is None:
                bag_start_ns = bag_time_ns
            time_s = (bag_time_ns - bag_start_ns) / 1e9

            if topic in odom_writers:
                name, writer = odom_writers[topic]
                msg = deserialize_message(data, Odometry)
                write_odometry(writer, msg, time_s)
                counts[name] += 1
            elif topic in thruster_writers:
                name, writer = thruster_writers[topic]
                msg = deserialize_message(data, Float64MultiArray)
                if len(msg.data) != 8:
                    raise ValueError(f"{topic} has {len(msg.data)} setpoints; expected 8")
                writer.writerow([time_s, *msg.data])
                counts[name] += 1
            elif topic == "/detections":
                msg = deserialize_message(data, AprilTagDetectionArray)
                write_detection(detection_writer, msg, time_s)
                counts["detections"] += 1

    print(f"CSV files written to {output_path}")
    for name, count in counts.items():
        print(f"  {name}.csv: {count} rows")
    if not counts["leader"] or not counts["follower"]:
        raise ValueError("Bag is missing leader or follower odometry; the plots require both")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path, help="Recorded MCAP bag directory")
    parser.add_argument("output", type=Path, help="Directory for CSV files")
    args = parser.parse_args()
    export_bag(args.bag, args.output)


if __name__ == "__main__":
    main()
