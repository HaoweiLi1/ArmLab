<div align="center">

# ArmLab

**RGB-D Block Detection and Manipulation with the Interbotix ReactorX-200**

Haowei Li · Haozhe Zheng · Shambhavi Singh<br>
ROB 550 · Robotic Systems Laboratory · University of Michigan

[Project Report](Report.pdf) · [Quick Start](#quick-start) · [Competition](#competition-results) · [Basketball Shooter](#basketball-shooter) · [Experiments](#experimental-results) · [System Guide](docs/SYSTEM.md) · [Development](#development)

[<img src="media/detection_results.png" width="84%" alt="Overhead view of twelve blocks labeled by color and size around the RX200">](Report.pdf#page=6)

*Block detection · Six colors, two sizes and four AprilTags*

</div>

## Overview

**ArmLab** pairs a five-axis RX200 arm with an overhead RealSense L515 camera.
Four AprilTags locate the work surface in the camera image. The detector finds
blocks by color and shape, then uses depth to estimate each center in the
robot’s coordinate frame.

The PyQt5 control station displays the camera views, joint angles and gripper
pose. An operator can move individual joints and replay a recorded sequence
of joint angles. For the final competition, our team taught the arm a sequence
of joint motions and gripper actions that stacked **eight large blocks**.

## Quick Start

Try [geometric inverse kinematics](src/kinematics.py) with Python 3 and NumPy.
This example runs offline and sends no robot commands.

```bash
git clone --depth 1 https://github.com/HaoweiLi1/ArmLab.git
cd ArmLab/src
python3 - <<'PY'
import numpy as np
from kinematics import IK_geometric

pose = [250, 250, 30, 0, 0, 0]
print(np.round(IK_geometric(pose), 4).tolist())
PY
```

For a vertical approach to **(250, 250, 30) mm** with zero yaw, the solver
returns `[-0.7854, 0.6167, -0.4437, 1.4, 2.3562]` radians in waist, shoulder,
elbow, wrist angle and wrist rotation order. It checks wrist reach but does
not check joint limits or collisions.

For the physical robot, see [workstation setup](install_scripts/README.md)
and [launch instructions](launch/README.md).

## Competition Results

Our team placed **first in the ROB 550 final competition**.
The [competition report](Report.pdf#page=8) describes all four events.

| Event | Task | Outcome |
|---|---|---|
| Sort ’n Stack! | Sort blocks by size and stack them in rainbow order | Position errors prevented completion within the time limit. |
| Line ’em Up! | Arrange blocks in rainbow order | Detection errors left the blocks misaligned. |
| To the Sky! | Build the tallest tower | A taught sequence stacked **eight large blocks**. |
| Free Throw | Load and launch a miniature basketball | The prototype scored in manual trials. The arm could not load the launcher during the event. |

## Basketball Shooter

For the free throw event, we built a **3D-printed basketball launcher**.
The RX200 was meant to aim the launcher by pushing a handle on its geared
base. We set the elevation by hand using the holes in the curved supports.

<div align="center">

[<img src="media/shooter/Design.png" width="44%" alt="CAD assembly showing the geared base, curved supports and launch tube">](media/shooter/Design.png)
[<img src="media/shooter/Side.png" width="39%" alt="Side view of the printed prototype with the launch tube tilted in its cradle">](media/shooter/Side.png)

*Left · CAD assembly &nbsp; / &nbsp; Right · Printed prototype*

</div>

The [manual trials](Report.pdf#page=8) showed that the spring could launch
a ball into the hoop. Loading was the limiting step. The gripper had to
place the ball directly into the narrow tube, and an operator still had to
reset and release the spring.

[Mechanism and photographs](docs/SHOOTER.md) · [Design drawings](Report.pdf#page=5)

## Experimental Results

### Teach and Replay

The arm swapped two blocks using a third position as a temporary holding
point. The [report](Report.pdf#page=5) follows three cycles of the same motion.
The repeated changes in the five joint angles trace the gripper’s path between
the pickup and placement points.

<div align="center">

[<img src="media/Joint_position_rosbag.png" width="58%" alt="Waist, shoulder, elbow and two wrist angles over repeated block transfers">](media/Joint_position_rosbag.png)
[<img src="media/ee_pose.png" width="37%" alt="Three-dimensional end-effector path between the block locations">](media/ee_pose.png)

*Left · Joint feedback &nbsp; / &nbsp; Right · End-effector trajectory*

</div>

The [ROS 2 recording](launch/README.md#recorded-joint-states) contains
**77,094 joint states** over **12 min 51 s**. It includes neither camera
frames nor AprilTag detections.

### Workspace Calibration

<div align="center">

[<img src="media/grid_points.png" width="48%" alt="Projected grid intersections on the work surface">](media/grid_points.png)
[<img src="media/0,175,6.png" width="48%" alt="Cursor over the top of a block stack with its depth and world coordinates">](media/0,175,6.png)

*Left · Projected grid at 50 mm intervals &nbsp; / &nbsp; Right · Depth and world coordinates*

</div>

In the recorded example on the right, the crosshair marks pixel **(658, 414)**
at a depth of **780 mm**. The display reads **(5.13, 175.15, 217.02) mm**.
The [reference position](Report.pdf#page=7) was **(0, 175, 210) mm**.

The table summarizes the course experiments. The [current control station](docs/SYSTEM.md)
uses AprilTag pose estimation, HSV segmentation and a DH model for forward
kinematics.

| Experiment | Reported result | Source |
|---|---|---|
| Camera calibration | Across 20 reference points, the errors were X 0.436 ± 3.896 cm, Y 0.445 ± 1.268 cm and Z −1.46 ± 2.65 cm. | [Fig. 10](Report.pdf#page=7) · [Errors](Report.pdf#page=8) |
| Block detection | The detector processed about 2 frames per second. Position errors increased near the workspace edges. | [Error heatmap](media/heatmap.png) · [Fig. 9](Report.pdf#page=6) |
| Forward kinematics | At the reference point (0, 175, 100) mm, the model returned (4, 170, 96) mm. Table I compares three poses. | [Table I](Report.pdf#page=6) |

## Development

| Component | Source | Role |
|---|---|---|
| Vision | [Camera](src/camera.py) | AprilTag calibration, grid projection and HSV block detection |
| Kinematics | [Arm geometry](src/kinematics.py) · [RX200 interface](src/rxarm.py) | Joint feedback, DH forward kinematics and geometric inverse kinematics |
| Motion | [State machine](src/state_machine.py) | Manual control, built-in waypoints and recorded sequences |
| Interface | [Control station](src/control_station.py) · [Qt resources](src/resource/README.md) | Live images, pose readouts and operator controls |

The [system guide](docs/SYSTEM.md) traces a pixel to a block position and
joint feedback to the gripper pose. The [branch comparison](docs/SYSTEM.md#branch-comparison)
covers the depth detector, PoX model and teaching controls on
[`depth-pox`](https://github.com/HaoweiLi1/ArmLab/tree/depth-pox).
