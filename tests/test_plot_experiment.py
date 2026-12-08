import csv
import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest


SCRIPT = Path(__file__).parents[1] / "ros_ws/src/scripts/plot_experiment.py"
spec = importlib.util.spec_from_file_location("plot_experiment", SCRIPT)
plot_experiment = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plot_experiment)


def pose(time, position, quaternion=(0, 0, 0, 1)):
    return dict(zip(
        ["time_s", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw"],
        [time, *position, *quaternion],
    ))


def write_csv(path, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def test_tracking_error_uses_camera_and_rotated_leader_offset():
    yaw_90 = (0, 0, math.sqrt(0.5), math.sqrt(0.5))
    leader = [pose(0, (0, 0, 0), yaw_90), pose(2, (2, 0, 0), yaw_90)]
    # At t=1 the desired camera position is (1, -1.4, 0).
    follower = [pose(1, (0.84, -1.3275, -0.15))]

    times, errors, _, _ = plot_experiment.tracking_error(leader, follower)

    assert times.tolist() == [1]
    assert errors[0] == pytest.approx(0, abs=1e-12)
    follower[0]["x_m"] += 0.3
    assert plot_experiment.tracking_error(leader, follower)[1][0] == pytest.approx(0.3)


def test_tracking_error_does_not_extrapolate_or_fill_long_gaps():
    leader = [pose(1, (0, 0, 0)), pose(11, (0, 0, 0))]
    follower = [pose(t, (0, 0, 0)) for t in (0, 1, 5, 11, 12)]

    _, errors, _, _ = plot_experiment.tracking_error(leader, follower)

    assert np.isnan(errors[[0, 2, 4]]).all()
    assert np.isfinite(errors[[1, 3]]).all()


def test_plot_command_creates_plots_with_default_all_axes(tmp_path):
    write_csv(tmp_path / "leader.csv", [pose(0, (1, 0, 0)), pose(2, (2, 0, 0))])
    write_csv(tmp_path / "follower.csv", [pose(1, (0, 0, 0))])
    write_csv(tmp_path / "detections.csv", [
        {"time_s": 0.5, "tag_0_detected": 1},
        {"time_s": 1.5, "tag_0_detected": 0},
    ])

    subprocess.run(
        [sys.executable, str(SCRIPT), str(tmp_path), "--plane", "xz"],
        check=True, env={**os.environ, "MPLBACKEND": "Agg"},
    )

    for name in ("paths.png", "tracking_error.png", "error_components.png", "detections.png"):
        assert (tmp_path / name).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")


def test_plot_command_creates_single_axis_plot(tmp_path):
    write_csv(tmp_path / "leader.csv", [pose(0, (1, 0, 0)), pose(2, (2, 0, 0))])
    write_csv(tmp_path / "follower.csv", [pose(1, (0, 0, 0))])
    write_csv(tmp_path / "detections.csv", [
        {"time_s": 0.5, "tag_0_detected": 1},
        {"time_s": 1.5, "tag_0_detected": 0},
    ])

    subprocess.run(
        [sys.executable, str(SCRIPT), str(tmp_path), "--error-axis", "x"],
        check=True, env={**os.environ, "MPLBACKEND": "Agg"},
    )

    for name in ("paths.png", "tracking_error.png", "error_x.png", "detections.png"):
        assert (tmp_path / name).read_bytes().startswith(b"\x89PNG\r\n\x1a\n")
