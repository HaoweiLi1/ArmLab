# ArmLab Launch and Recordings

[ArmLab](../README.md) · [Setup](../install_scripts/README.md) · [System Guide](../docs/SYSTEM.md)

Run these commands from `ArmLab/launch/`. The control station resolves its
source files and Interbotix imports relative to this directory.

## Recorded Joint States

Inspect the [recording metadata](rosbag2_2024_09_10-14_27_48/metadata.yaml)
without starting the drivers or commanding the arm.

```bash
ros2 bag info rosbag2_2024_09_10-14_27_48
```

| Topic | Type | Messages | Duration |
|---|---|---:|---:|
| `/rx200/joint_states` | `sensor_msgs/msg/JointState` | 77,094 | 771.078 s |

The bag stores joint feedback in SQLite. The **Replay** button uses the
waypoints recorded in the current GUI session and does not read this bag.

## Live Station

[launch_armlab.sh](launch_armlab.sh) opens three GNOME Terminal tabs for
the L515, AprilTag detector and RX200 driver. Check the output in each tab,
then start the [control station](launch_control_station.sh).

```bash
bash launch_armlab.sh
ros2 topic list
bash launch_control_station.sh
```

- **Video**, **Depth**, **Tags** and **User 2** show the color image, depth
  display, tag overlay and annotated grid. Check that tags 1–4 are visible
  before selecting **Calibrate**. The camera uses the first calibration
  for the rest of the session.
- **INITIALIZE ARM** enables torque, requests the home pose and opens the
  gripper. **Direct Control**, **Execute** and **Replay** can move the arm.
  See [waypoint behavior](../docs/SYSTEM.md#waypoints-and-gripper-control).
- For normal shutdown, select **SLEEP ARM** and wait for the robot to reach
  its sleep pose before closing the GUI and stopping the driver tabs with
  `Ctrl+C`.

## Individual Nodes

To inspect a single component, run its command in a separate terminal.
Skip any node already running through the combined launcher.

### RealSense L515

```bash
ros2 launch realsense2_camera rs_l515_launch.py
```

### AprilTag Detection

```bash
ros2 run apriltag_ros apriltag_node --ros-args \
    -r image_rect:=/camera/color/image_raw \
    -r camera_info:=/camera/color/camera_info \
    --params-file "$(ros2 pkg prefix apriltag_ros)/share/apriltag_ros/cfg/tags_Standard41h12.yaml"
```

### RX200 Driver

```bash
ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=rx200
```

### Checkerboard Calibration

This tool estimates camera intrinsics using a 6 × 8 pattern with 25 mm
squares. The GUI’s **Calibrate** button estimates the camera pose from tags.

```bash
cd ~/image_pipeline
source install/setup.bash
ros2 run camera_calibration cameracalibrator --size 6x8 --square 0.025 \
    --no-service-check --ros-args \
    -r image:=/camera/color/image_raw \
    -p camera:=/camera
```
