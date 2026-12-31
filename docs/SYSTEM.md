# ArmLab System Guide

[ArmLab](../README.md) · [Setup](../install_scripts/README.md) · [Launch](../launch/README.md) · [Project Report](../Report.pdf)

The [control station](../src/control_station.py) connects three Qt workers.
`VideoThread` updates the camera views, `RXArmThread` converts joint feedback
into a pose, and `StateMachineThread` handles requests from the operator.

## From a Pixel to a Block

1. **Locate the board.** [Camera](../src/camera.py) starts with measured
   camera parameters. The color camera’s `CameraInfo` message updates the
   intrinsic matrix. **Calibrate** calls `solvePnP` with the four tag centers
   and their known positions on the board. The resulting transform maps board
   coordinates into the camera frame.
2. **Find candidate blocks.** The grid view projects points at 50 mm intervals
   and applies a perspective warp based on the four tags. The detector
   masks the board boundary and the arm base, then searches six HSV ranges
   for compact, roughly square contours.
3. **Recover the height.** The detector maps the center of each rotated
   rectangle back to the original color image. It reads the aligned depth
   there, back-projects the pixel through the camera intrinsics and applies
   the inverse of the board-to-camera transform.

| Tag ID | 1 | 2 | 3 | 4 |
|---|---:|---:|---:|---:|
| Board X (mm) | −250 | 250 | 250 | −250 |
| Board Y (mm) | −25 | −25 | 275 | 275 |

The [tag configuration](../install_scripts/config/tags_Standard41h12.yaml)
lists IDs 1 through 8. The camera’s center array has four rows indexed by
`id - 1`. The control station expects only tags **1–4** in view. Calibration
uses the stored centers once per camera instance.

<details>
<summary>Four calibration checks from the control station</summary>

[<img src="../media/-300,-75,0.png" width="48%" alt="World coordinate readout on the left side of the board">](../media/-300,-75,0.png)
[<img src="../media/0,175,6.png" width="48%" alt="World coordinate readout on the central stack">](../media/0,175,6.png)
[<img src="../media/300,-75,6.png" width="48%" alt="World coordinate readout near the lower right tag">](../media/300,-75,6.png)
[<img src="../media/300,325,2.png" width="48%" alt="World coordinate readout near the upper right tag">](../media/300,325,2.png)

</details>

`blockDetector()` returns a color, rotated rectangle, size and 3D center
for each accepted block. The video thread displays the annotated grid. The
operator controls the arm separately from the detector.

## From Joint Feedback to Tool Pose

[RXArm](../src/rxarm.py) reads the first five positions from each joint
message. [FK_dh](../src/kinematics.py) updates rows 0, 3, 5, 6 and 8 of the
built-in DH table. Fixed rows account for the offsets between joint frames.
The final transform gives position in millimetres and Z-Y-X yaw, pitch and
roll in radians.

<div align="center">

[<img src="../media/robarm.PNG" width="56%" alt="RX200 link dimensions, joint axes and gripper frame">](../media/robarm.PNG)
[<img src="../media/IK.png" width="38%" alt="Shoulder, elbow and wrist geometry in the radial plane">](../media/IK.png)

*Left · RX200 reference frames &nbsp; / &nbsp; Right · Geometric inverse kinematics*

</div>

The [report](../Report.pdf#page=5) describes a product-of-exponentials model.
The GUI uses the nine-row DH table in `RXArm`. The two CSVs in [config](../config/)
contain placeholder values. The PoX functions in this checkout are stubs.

## From Tool Pose to Joint Angles

`IK_geometric` accepts `[x, y, z, yaw, pitch, roll]` and returns one set of
five joint angles. Base yaw starts along +Y. The solver moves 174.15 mm back
from the tool tip to locate the wrist, then solves the shoulder and elbow in
the radial plane. The approach flags determine the tool inclination. Only yaw
from the input orientation affects the result.

| Approach | Arguments |
|---|---|
| Vertical | Default |
| Horizontal | `horizontal=True` takes precedence over `vertical` |
| 45° | `vertical=False, horizontal=False` |

## Waypoints and Gripper Control

The [state machine](../src/state_machine.py) keeps two sequences in memory.
**Execute** sends the ten built-in waypoints. **Record** appends the current
five arm angles to a separate list and **Replay** sends those poses in order.
The gripper buttons act independently. The competition report describes a
teaching workflow that also records gripper actions.

Both loops send a waypoint before updating the motion timing for the next
command. **Execute** pauses for three seconds between commands. **Replay**
scales its pause with the largest change in joint angle.

## ROS 2 Topics

| Topic | Consumer | Data |
|---|---|---|
| `/camera/color/image_raw` | Camera and AprilTag node | Color image |
| `/camera/aligned_depth_to_color/image_raw` | Camera | Depth at each color pixel |
| `/camera/color/camera_info` | Camera and AprilTag node | Intrinsics |
| `/detections` | Camera | Tag IDs, centers and corners |
| `/rx200/joint_states` | RXArm thread | Positions, velocities and efforts |

## Branch Comparison

The [`depth-pox` branch](https://github.com/HaoweiLi1/ArmLab/tree/depth-pox)
preserves a second implementation from the course. The two branches share
the original report and the longer joint recording.

| Component | `main` | `depth-pox` |
|---|---|---|
| Detection | HSV masks on the warped grid, followed by depth lookup | Depth mask from 947 to 974 mm, followed by HSV classification |
| Forward kinematics | Nine-row DH model with Z-Y-X orientation readout | Product of exponentials with screw axes and Z-Y-Z orientation readout |
| Inverse kinematics | XYZ and yaw with vertical, horizontal or 45° approaches | XYZ with a downward approach and fixed wrist rotation |
| Teaching | Record and replay five joint angles | Record joint angles and gripper states, with a separate preset sequence for execution |
| Interaction | Manual sliders, gripper buttons and waypoint playback | Grab and Drop controls for the last clicked image point |

In the [PoX arm interface](https://github.com/HaoweiLi1/ArmLab/blob/depth-pox/src/rxarm.py),
**Execute Learned Path** replaces the recorded lists with 40 preset waypoints
and 40 gripper states. It runs a pickup routine before each group of four.

The branch also includes sample RGB and depth images, calibration scripts
and a second recording with 18,996 joint states.
