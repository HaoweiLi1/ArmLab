# ArmLab System Guide

[ArmLab](../README.md) · [Setup](../install_scripts/README.md) · [Launch](../launch/README.md) · [Project Report](../Report.pdf)

The [control station](../src/control_station.py) connects three Qt workers.
`VideoThread` prepares the camera views, `RXArmThread` converts joint
feedback to a tool pose, and `StateMachineThread` handles calibration and
the built-in motion sequence. The GUI calls Grab, Drop and the teaching
routines directly.

## Camera Frames and Calibration

[Calibrate](../src/state_machine.py) fits two transforms from the latest
[AprilTag detections](../src/camera.py).

| Tag ID | 1 | 2 | 3 | 4 |
|---|---:|---:|---:|---:|
| Board X (mm) | −250 | 250 | 250 | −250 |
| Board Y (mm) | −25 | −25 | 275 | 275 |

- **Display warp.** The homography pairs four centers in message order with
  (430, 560), (880, 560), (880, 290) and (430, 290) pixels. The order matters.
- **Board pose.** The first three detections supply the image coordinates
  and depths. Their IDs select points on the board at Z = 0. The camera
  back-projects each pixel, then uses the two triangles and their normals
  to estimate the board-to-camera transform.

The [offline comparison](../src/solve_extrinsics.py) uses its own camera
parameters and twelve recorded correspondences. It compares a nominal pose,
PnP with and without RANSAC, two affine methods, a rigid fit by singular
value decomposition and an AprilTag bundle estimate.

## From Depth to a Contour

The live detector intersects a 947–974 mm depth mask with the work area,
then removes the base of the arm. It keeps contours with areas from 250 px²
up to, but excluding, 1,750 px². The centroid comes from image moments.
Each accepted detection stores the pixel position, contour, color and size.

[BlockDetector](../src/block_detector.py) is a separate implementation for
stacks. It subtracts measured depth from a reference depth and finds the most
frequent height inside each contour. A narrow band around that height isolates
the top surface for a rotated rectangle fit.

[Frame capture](../src/get_pic.py) saves the latest color frame and a colorized
depth preview when the operator presses **S**. The preview is for display.
The detector and cursor calculations use the aligned depth stream in millimetres.

[<img src="../media/camera/Color2.png" width="48%" alt="Second workspace color capture">](../media/camera/Color2.png)
[<img src="../media/camera/Depth2.png" width="48%" alt="Second colorized depth capture">](../media/camera/Depth2.png)

## From a Click to a Grasp

`Gui.mouse2world` applies the inverse homography to a display pixel and
normalizes the result. It samples depth at that pixel in the original image,
back-projects through the camera intrinsics and inverts the board-to-camera
transform. The returned values are board X, Y, Z and camera depth.

The [geometric solver](../src/kinematics.py) places the wrist 174.15 mm above
the target. The waist points along +Y at zero rotation. The solver works in
the radial plane and keeps wrist rotation at zero.

| Command | First target | Second target | Last target |
|---|---:|---:|---:|
| Grab | Z | Z − 50 mm | Z + 100 mm |
| Drop | Z + 85 mm | Z + 5 mm | Z + 155 mm |

All heights are relative to the clicked point’s board coordinate Z. Grab
and Drop use the last click independently of the detector’s contour list.

## From Joint Feedback to Tool Pose

[RXArm](../src/rxarm.py) reads the first five joint positions in radians.
[FK_pox](../src/kinematics.py) multiplies the five screw exponentials in
waist-to-wrist order, then applies the home transform. At zero joint angles,
the tool position is **(0, 424.15, 304.57) mm**. SciPy converts the rotation
matrix to extrinsic Z-Y-Z angles in radians.

[<img src="../media/robarm.PNG" width="56%" alt="RX200 dimensions and joint axes">](../media/robarm.PNG)
[<img src="../media/IK.png" width="38%" alt="Shoulder, elbow and wrist geometry">](../media/IK.png)

## Waypoints and Gripper Control

| Control | Behavior |
|---|---|
| Start Teaching | Clear both in-memory lists. |
| Record Waypoint with Gripper Open or Closed | Append the latest five arm angles and the selected state, 0 for open or 1 for closed. |
| Execute | Send the ten built-in poses in the state machine, with a three-second pause after each command. |
| Execute Learned Path | Replace both lists with 40 preset poses and gripper states. Run a four-pose pickup before each group of four placement poses. |

The preset sequence pauses for two seconds after each pose. The ROS bags
store feedback separately from these command lists.

## ROS 2 Topics

| Topic | Data |
|---|---|
| `/camera/color/image_raw` | Color image |
| `/camera/aligned_depth_to_color/image_raw` | Depth at each color pixel |
| `/camera/color/camera_info` | Camera intrinsics |
| `/detections` | AprilTag IDs, centers and corners |
| `/rx200/joint_states` | Joint positions, velocities and efforts |
