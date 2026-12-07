# Run an experiment

The commands use `run_02` as an example bag name and `run_02_csv` as its
export directory. **Replace both names throughout for each run.** The bag must
not already exist; the exporter will not overwrite CSV files.

## 1. Build the workspace

```bash
cd ~/RP/underwater_sim/ros_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select apriltag_ros stonefish_bluerov2
source install/setup.bash
```

## 2. Start ArduSub

**Terminal 1: leader**

```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduSub --model JSON --sim-address=127.0.0.1 -I0
```

**Terminal 2: follower**

```bash
cd ~/ardupilot
Tools/autotest/sim_vehicle.py -v ArduSub --model JSON --sim-address=127.0.0.1 -I1
```

## 3. Start Stonefish

**Terminal 3**

```bash
cd ~/RP/underwater_sim
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
ros2 launch stonefish_bluerov2 bluerov2_sim.py
```

## 4. Start AprilTag detection

**Terminal 4**

```bash
cd ~/RP/underwater_sim
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
ros2 run apriltag_ros apriltag_node --ros-args \
  -r image_rect:=/bluerov2_2/left/image_color \
  -r camera_info:=/bluerov2_2/left/camera_info \
  --params-file ros_ws/src/stonefish_bluerov2/config/tags.yaml
```

In another terminal, confirm tag ID `0` is detected and the transform exists;
stop each check with `Ctrl+C`:

```bash
source /opt/ros/jazzy/setup.bash
source ~/RP/underwater_sim/ros_ws/install/setup.bash
ros2 topic echo /detections
ros2 run tf2_ros tf2_echo bluerov2_2/camera_left leader_tag_frame
```

## 5. Record a bag

**Terminal 5:** replace `run_02` with your new bag name.

```bash
cd ~/RP/underwater_sim
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
mkdir -p experiment_bags
ros2 bag record -s mcap --storage-preset-profile zstd_fast -o experiment_bags/run_02 \
  --topics /bluerov2/odometry /bluerov2_2/odometry \
  /bluerov2/setpoint/pwm /bluerov2_2/setpoint/pwm \
  /detections /tf /tf_static /rosout
```

## 6. Start the follower

**Terminal 6:** this arms the follower.

```bash
cd ~/RP/underwater_sim
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash
export PYTHONPATH="$HOME/ardupilot/modules/mavlink:$PYTHONPATH"
python3 ros_ws/src/stonefish_bluerov2/scripts/follower_pid_controller.py
```

## 7. Run a leader mission

**Terminal 7:** set up the mission environment:

```bash
cd ~/RP/underwater_sim/ros_ws/src/stonefish_bluerov2/scripts/experimentMissions
export PYTHONPATH="$HOME/ardupilot/modules/mavlink:$PYTHONPATH"
```

Choose **one** mission; each arms the leader:

Forward:

```bash
python3 straightLine.py
```

Forward and side-to-side:

```bash
python3 lateralSideToSide.py
```

Up and down:

```bash
python3 verticalUpDown.py
```

Missions are open-loop. Stop the follower with `Ctrl+C` if it loses the tag
or moves unexpectedly; the controller can reuse stale tag data.

When finished, stop the follower, then stop the bag recorder with `Ctrl+C`.
Check the bag has odometry and detection messages:

```bash
ros2 bag info experiment_bags/run_02
```

## 8. Export and plot

In Terminal 5 or a new terminal, replace `run_02` with your bag name and
`run_02_csv` with your desired CSV output directory. If the CSV files were
already exported successfully, skip the export command and run only the plot
and open commands:

```bash
cd ~/RP/underwater_sim
source /opt/ros/jazzy/setup.bash
source ros_ws/install/setup.bash

python3 ros_ws/src/scripts/export_experiment_csv.py experiment_bags/run_02 experiment_bags/run_02_csv
python3 ros_ws/src/scripts/plot_experiment.py experiment_bags/run_02_csv --plane xy
xdg-open experiment_bags/run_02_csv
```

Choose the path-plot plane with `--plane xy`, `xz`, or `yz`. The CSV directory
contains `paths.png`, `tracking_error.png`, and `detections.png`; plotting again
overwrites these images. Tracking error uses Stonefish odometry and the current
camera/tag offsets, with a 1 m tag-relative setpoint. Detection points represent
received messages; gaps do not necessarily mean tag loss.
