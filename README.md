<div align="center">

# ArmLab

**Depth-Based Block Detection and Product-of-Exponentials Kinematics for the RX200**

Haowei Li · Haozhe Zheng · Shambhavi Singh<br>
ROB 550 · Robotic Systems Laboratory · University of Michigan

[Project Report](Report.pdf) · [Quick Start](#quick-start) · [Calibration](#workspace-calibration) · [Manipulation](#block-manipulation) · [Basketball Shooter](#basketball-shooter) · [System Guide](docs/SYSTEM.md)

[<img src="media/camera/Color1.png" width="48%" alt="Twelve colored blocks in two rows on the RX200 work surface">](media/camera/Color1.png)
[<img src="media/camera/Depth1.png" width="48%" alt="Colorized depth preview of the workspace">](media/camera/Depth1.png)

*RealSense L515 · Color image and depth preview*

</div>

## Overview

The **depth-pox** branch pairs an RX200 arm with an overhead RealSense L515.
The control station finds block contours in the depth image and computes the
gripper pose from five joint angles using the product of exponentials (PoX).
Operators can select points in the camera view for grasping and placement
and record a gripper state with each pose.

The [main branch](https://github.com/HaoweiLi1/ArmLab/tree/main) uses HSV
segmentation and a Denavit–Hartenberg model. In the [final competition](Report.pdf#page=8),
our team stacked **eight large blocks** with a taught sequence. We placed
first in the competition.

## Quick Start

Compare camera calibration methods offline with Python 3, NumPy and OpenCV.
The [calibration script](src/solve_extrinsics.py) contains twelve measured
points and needs no camera or arm.

```bash
git clone --branch depth-pox --single-branch https://github.com/HaoweiLi1/ArmLab.git
cd ArmLab
python3 src/solve_extrinsics.py
```

Each sample pairs a pixel and its depth with a reference point on or above
the board. The script prints the reference coordinates, the transforms and
the reconstructed points. Compare the same column across the output tables
to follow one sample through the different methods.

For the physical system, see [workstation setup](install_scripts/README.md)
and [launch instructions](launch/README.md).

## Workspace Calibration

<div align="center">

[<img src="media/camera/Original.png" width="48%" alt="Four tag centers marked in green in the original image">](media/camera/Original.png)
[<img src="media/camera/Rectified.png" width="48%" alt="Four tag centers marked in red after the perspective warp">](media/camera/Rectified.png)

*Left · Measured AprilTag centers &nbsp; / &nbsp; Right · Rectified board*

</div>

The four tag centers define a perspective warp for the display. Three of
those centers, together with aligned depth, locate the board in 3D. When
the operator clicks the rectified view, the station reverses the warp before
reading depth at the original pixel.

## Block Manipulation

| Stage | Implementation |
|---|---|
| Detection | Keep depths from 947 to 974 mm inside the workspace and exclude the arm base. |
| Classification | Use mean HSV for color and contour area for size. The large-block threshold is 700 px². |
| Tool pose | Combine the five joint rotations with the home transform to obtain XYZ and Z-Y-Z angles. |
| Grab and Drop | Solve for a downward approach at the selected point and move the gripper through a sequence of heights. |
| Teaching | Record five joint angles and an open or closed gripper state at each waypoint. |

**Execute Learned Path** loads a preset sequence of 40 poses in place of
the recorded waypoints. Each group of four starts with a pickup routine.
The [system guide](docs/SYSTEM.md#waypoints-and-gripper-control) distinguishes
this sequence from the ten poses behind **Execute**.

<div align="center">

[<img src="media/Joint_position_rosbag.png" width="58%" alt="Five joint angles over three block exchange cycles">](media/Joint_position_rosbag.png)
[<img src="media/ee_pose.png" width="37%" alt="Gripper trajectory between the block locations">](media/ee_pose.png)

*Teach and repeat · [Three block exchange cycles](Report.pdf#page=5)*

</div>

The two [ROS 2 recordings](launch/README.md#recorded-joint-states) contain
18,996 and 77,094 joint states. Both record the arm’s feedback independently
of the teaching controls.

## Basketball Shooter

We built a spring launcher for the free throw event. A geared base controls
yaw, and holes in the curved supports set the launch angle. We scored baskets
in manual trials. During the event, the RX200 could not load the tube.

<div align="center">

[<img src="media/shooter/Design.png" width="44%" alt="CAD model of the geared base, cradle and launch tube">](docs/SHOOTER.md)
[<img src="media/shooter/Side.png" width="39%" alt="Printed launcher with the tube inclined in its cradle">](docs/SHOOTER.md)

*Basketball shooter · [Design and prototype](docs/SHOOTER.md)*

</div>

## Development

| Component | Source |
|---|---|
| Camera | [Live detector](src/camera.py) · [Height-based detector](src/block_detector.py) · [Frame capture](src/get_pic.py) |
| Calibration | [Extrinsic transforms](src/solve_extrinsics.py) · [Camera examples](media/camera/) |
| Motion | [Kinematics](src/kinematics.py) · [RX200 interface](src/rxarm.py) · [State machine](src/state_machine.py) |
| Interface | [Control station](src/control_station.py) · [Qt resources](src/resource/README.md) |
