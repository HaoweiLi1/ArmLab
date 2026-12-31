# Workstation Setup

[ArmLab](../README.md) · [System Guide](../docs/SYSTEM.md) · [Launch](../launch/README.md)

The course workstation used ROS 2 Humble, an Interbotix RX200, an Intel
RealSense L515 and a PyQt5 desktop. The PoX implementation also uses SciPy.
The launchers open GNOME Terminal tabs.
The instructions below describe the original lab environment.

## Workspace Layout

Keep the checkout alongside the Interbotix workspace. From `ArmLab/launch/`,
[rxarm.py](../src/rxarm.py) looks for the arm modules under
`../../interbotix_ws/src/`.

| Path | Contents |
|---|---|
| `~/ArmLab` | This repository |
| `~/interbotix_ws` | RX200 drivers and Python modules |
| `~/ros2_ws` | RealSense ROS 2 wrapper |
| `~/image_pipeline` | Checkerboard calibration tools |

## Installation Order

**Review the scripts before running them.** They use administrator privileges,
upgrade system packages, change package sources and append workspace setup
commands to `~/.bashrc`. The original package versions may be unavailable.

Run each step from `~/ArmLab/install_scripts` using Bash. Check the output
before continuing.

1. [Dependencies](install_Dependencies.sh) installs development tools, VS Code,
   Qt, ROS 2 Humble and AprilTag support. It pins RealSense packages to the
   2.54.2 series, places them on hold and builds wrapper version 4.54.1.
2. [Interbotix](install_Interbotix.sh) pins setuptools to 58.2.0, downloads
   the upstream installer over the local `xsarm_amd64_install.sh` and runs it
   for Humble. At the installer prompts, the team skipped the optional
   AprilTag and MATLAB integrations.
3. [Launch files](install_LaunchFiles.sh) copies the
   [L515 launch file](config/rs_l515_launch.py) and
   [Standard41h12 settings](config/tags_Standard41h12.yaml) into the installed
   ROS packages. Rebuilding those packages can replace these copies.

```bash
cd ~/ArmLab/install_scripts
bash install_Dependencies.sh
bash install_Interbotix.sh
bash install_LaunchFiles.sh
```

Open a fresh terminal for [camera calibration](install_Calibration.sh).
This step builds the Humble branch of `image_pipeline` in the home directory.

```bash
cd ~/ArmLab/install_scripts
bash install_Calibration.sh
```

## Station Check

Set `ROS_DOMAIN_ID` to the assigned station number in `~/.bashrc`. Every
terminal on the station should use the same value. After the course setup
reboot, verify the environment before [launching the nodes](../launch/README.md).

```bash
printenv ROS_DISTRO ROS_DOMAIN_ID
ros2 pkg prefix realsense2_camera
ros2 pkg prefix apriltag_ros
ros2 pkg prefix interbotix_xsarm_control
python3 -c 'import cv2, numpy, scipy, rclpy, cv_bridge, PyQt5'
```
