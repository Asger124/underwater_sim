import csv
import os
from pathlib import Path
import subprocess
import sys

import rosbag2_py
from apriltag_msgs.msg import AprilTagDetection, AprilTagDetectionArray
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from std_msgs.msg import Float64MultiArray


ROOT = Path(__file__).parents[1]
EXPORT = ROOT / "ros_ws/src/scripts/export_experiment_csv.py"
PLOT = ROOT / "ros_ws/src/scripts/plot_experiment.py"


def create_bag(path):
    writer = rosbag2_py.SequentialWriter()
    writer.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"),
        rosbag2_py.ConverterOptions("", ""),
    )
    for topic, type_name in (
        ("/bluerov2/odometry", "nav_msgs/msg/Odometry"),
        ("/bluerov2_2/odometry", "nav_msgs/msg/Odometry"),
        ("/bluerov2/setpoint/pwm", "std_msgs/msg/Float64MultiArray"),
        ("/detections", "apriltag_msgs/msg/AprilTagDetectionArray"),
    ):
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=topic, type=type_name, serialization_format="cdr"
        ))

    odom = Odometry()
    odom.pose.pose.orientation.w = 1.0
    odom.twist.twist.linear.x = 3.0
    odom.twist.twist.linear.y = 4.0
    detections = AprilTagDetectionArray()
    tag = AprilTagDetection()
    tag.id = 0
    detections.detections.append(tag)
    thrusters = Float64MultiArray()
    thrusters.data = [0.1] * 8
    for timestamp, topic, message in (
        (1_000_000_000, "/bluerov2/odometry", odom),
        (2_000_000_000, "/bluerov2_2/odometry", odom),
        (3_000_000_000, "/bluerov2/odometry", odom),
        (3_100_000_000, "/detections", detections),
        (3_200_000_000, "/bluerov2/setpoint/pwm", thrusters),
        (3_300_000_000, "/detections", AprilTagDetectionArray()),
    ):
        writer.write(topic, serialize_message(message), timestamp)
    del writer


def test_export_and_plot_with_ros_bag(tmp_path):
    bag = tmp_path / "bag"
    output = tmp_path / "csv"
    create_bag(bag)

    subprocess.run([sys.executable, str(EXPORT), str(bag), str(output)], check=True)
    with (output / "leader.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))
    assert [float(row["time_s"]) for row in rows] == [0.0, 2.0]
    assert float(rows[0]["speed_m_s"]) == 5.0
    with (output / "detections.csv").open(newline="") as file:
        assert [row["tag_0_detected"] for row in csv.DictReader(file)] == ["1", "0"]
    with (output / "leader_thrusters.csv").open(newline="") as file:
        assert next(csv.DictReader(file))["thruster_8_setpoint"] == "0.1"

    subprocess.run(
        [sys.executable, str(PLOT), str(output), "--plane", "xy"],
        check=True, env={**os.environ, "MPLBACKEND": "Agg"},
    )
    for name in ("paths.png", "tracking_error.png", "detections.png"):
        assert (output / name).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")

    result = subprocess.run(
        [sys.executable, str(EXPORT), str(bag), str(output)], capture_output=True, text=True
    )
    assert result.returncode != 0
    assert "already exist" in result.stderr
