"""RX200 motion commands, gripper sequences and joint feedback."""

import numpy as np
from functools import partial
from kinematics import FK_dh, FK_pox, get_pose_from_T
import time
import csv
import sys, os
from scipy.spatial.transform import Rotation

from builtins import super
from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from resource.config_parse import parse_dh_param_file
from sensor_msgs.msg import JointState
import rclpy
from rclpy.executors import SingleThreadedExecutor

sys.path.append(
    "../../interbotix_ws/src/interbotix_ros_toolboxes/interbotix_xs_toolbox/interbotix_xs_modules/interbotix_xs_modules/xs_robot"
)
from arm import InterbotixManipulatorXS
from mr_descriptions import ModernRoboticsDescription as mrd

D2R = np.pi / 180.0
R2D = 180.0 / np.pi


def _ensure_initialized(func):
    """Skip the wrapped call until initialization completes."""

    def func_out(self, *args, **kwargs):
        if self.initialized:
            return func(self, *args, **kwargs)
        else:
            print("WARNING: Trying to use the RXArm before initialized")

    return func_out


class RXArm(InterbotixManipulatorXS):
    """Control the five arm joints and the gripper through Interbotix."""

    def __init__(self, dh_config_file=None):
        super().__init__(robot_model="rx200")
        self.joint_names = self.arm.group_info.joint_names
        self.num_joints = 5
        self.gripper_state = True
        self.initialized = False
        self.position_cmd = None
        self.moving_time = 2.0
        self.accel_time = 0.5
        self.position_fb = None
        self.velocity_fb = None
        self.effort_fb = None
        self.dh_params = []
        self.dh_config_file = dh_config_file
        if dh_config_file is not None:
            self.dh_params = RXArm.parse_dh_param_file(dh_config_file)
        self.M_matrix = []
        self.S_list = []
        self.learned_waypoints = []
        self.learned_gripper_states = []
        self.stop_executing_waypoints = 0

    def initialize(self):
        """Enable torque, request the home pose and open the gripper."""
        self.initialized = False
        time.sleep(0.25)
        self.position = [0.0] * self.num_joints
        self.position_fb = [0.0] * self.num_joints
        self.velocity_fb = [0.0] * self.num_joints
        self.effort_fb = [0.0] * self.num_joints

        self.estop = False
        self.enable_torque()
        self.moving_time = 2.0
        self.accel_time = 0.5
        self.arm.go_to_home_pose(
            moving_time=self.moving_time, accel_time=self.accel_time, blocking=False
        )
        self.gripper.release()
        self.initialized = True
        return self.initialized

    def sleep(self):
        self.moving_time = 2.0
        self.accel_time = 1.0
        self.arm.go_to_home_pose(
            moving_time=self.moving_time, accel_time=self.accel_time, blocking=True
        )
        self.arm.go_to_sleep_pose(
            moving_time=self.moving_time, accel_time=self.accel_time, blocking=False
        )
        self.initialized = False

    def set_positions(self, joint_positions):
        """Send a nonblocking joint command with the current timing settings."""
        self.arm.set_joint_positions(
            joint_positions,
            moving_time=self.moving_time,
            accel_time=self.accel_time,
            blocking=False,
        )

    def set_moving_time(self, moving_time):
        self.moving_time = moving_time

    def set_accel_time(self, accel_time):
        self.accel_time = accel_time

    def disable_torque(self):
        self.core.robot_set_motor_registers("group", "all", "Torque_Enable", 0)

    def enable_torque(self):
        self.core.robot_set_motor_registers("group", "all", "Torque_Enable", 1)

    def get_positions(self):
        return self.position_fb

    def get_velocities(self):
        return self.velocity_fb

    def get_efforts(self):
        return self.effort_fb

    def start_teaching(self):
        """Clear both lists for a new teaching session."""
        self.learned_waypoints = []
        self.learned_gripper_states = []
        print("Turn OFF Torque to move to new waypoint manually!")

    def record_waypoint(self, gripper_state_waypoint):
        """Pair the latest joint positions with a requested gripper state."""
        # Pair each pose with its gripper command (0 open, 1 closed).
        self.learned_waypoints.append(self.get_positions())
        self.learned_gripper_states.append(gripper_state_waypoint)
        try:
            file1 = open("myfile.txt", "a")
            file1.write(gripper_state_waypoint)
            file1.close()
        except:
            pass
        print("position", self.get_positions())
        print("gripper state", gripper_state_waypoint)
        print("all learned waypoints", self.learned_waypoints)
        print("all gripper states", self.learned_gripper_states)

    def execute_pickup_waypoints(self):
        """Run the four pickup poses used before each placement."""
        waypoints = [
            [-1.282408, -0.04601942, 1.33456337, -1.10600019, -0.07669904],
            [-1.282408, 0.50161171, 1.35910702, -1.63062167, -0.07823303],
            [-1.28394198, 0.51081562, 1.35910702, -1.65823328, -0.07056312],
            [-1.27627206, -0.46019426, 1.32842743, -0.69796127, -0.01840777],
        ]

        gripper_states = [0, 0, 1, 1]
        for i in range(len(waypoints)):
            self.set_positions(waypoints[i])
            if gripper_states[i] != gripper_states[i - 1]:
                if gripper_states[i] == 0:
                    self.gripper.release()
                else:
                    self.gripper.grasp()
            time.sleep(2)

    def execute_learned_waypoints(self):
        """Replace the recorded lists with the preset placement sequence and execute it."""
        self.learned_waypoints = [
            [-0.01994175, -0.26537868, 0.50467968, -0.14726216, 0.1043107],
            [-0.00460194, 0.55836904, 1.03850508, -1.46188378, 0.00613592],
            [-0.00460194, 0.56143701, 1.03850508, -1.46495163, 0.01227185],
            [-0.00613592, -0.59365058, 0.68722343, 0.00306796, -0.02147573],
            [-0.00460194, -0.59825253, 0.72403896, -0.04755341, -0.02147573],
            [0.0, 0.33440781, 1.06765068, -1.28854394, -0.00153398],
            [0.0, 0.33900976, 1.06765068, -1.30541766, 0.0],
            [-0.02454369, -0.63353407, 0.79000014, -0.14726216, -0.05368933],
            [-0.02454369, -0.57984477, 0.7946021, -0.18561168, -0.05215535],
            [-0.01380583, 0.05062137, 1.10753417, -1.09219432, -0.01073787],
            [-0.01380583, 0.06135923, 1.10600019, -1.10753417, -0.01380583],
            [-0.01380583, -0.48627192, 0.65040785, -0.13652429, 0.00306796],
            [-0.01380583, -0.50621367, 0.65807778, -0.14266022, 0.00306796],
            [-0.01380583, -0.1518641, 1.03390312, -0.77312636, -0.04755341],
            [-0.01380583, -0.15339808, 1.03390312, -0.77159238, -0.04755341],
            [-0.01380583, -0.64273798, 0.62893212, 0.06902914, -0.04908739],
            [-0.01380583, -0.641204, 0.63506806, 0.04601942, -0.04908739],
            [-0.01840777, -0.34821364, 0.97714579, -0.53075737, 0.06596117],
            [-0.01840777, -0.32213598, 0.97714579, -0.56450492, -0.04295146],
            [-0.01840777, -0.58137876, 0.54456317, 0.02607767, -0.04141748],
            [-0.00920388, -0.58291274, 0.55836904, 0.03067962, -0.04141748],
            [-0.01073787, -0.42644668, 0.83601958, -0.30526218, -0.04755341],
            [-0.01073787, -0.42491269, 0.83448559, -0.30679616, -0.04755341],
            [-0.01073787, -0.50314569, 0.26077673, 0.24850489, -0.04755341],
            [-0.01073787, -0.51541758, 0.27918452, 0.240835, -0.04755341],
            [-0.02607767, -0.50774765, 0.71176708, -0.11351458, 0.02914564],
            [-0.02607767, -0.51234961, 0.71176708, -0.1119806, 0.05062137],
            [-0.02607767, -0.4632622, 0.1441942, 0.32673791, 0.05675729],
            [-0.0398835, -0.35128161, -0.03374758, 0.42951465, -0.02300971],
            [-0.0398835, -0.47093213, 0.50467968, 0.079767, -0.03067962],
            [-0.0398835, -0.47706804, 0.50467968, 0.08130098, -0.03067962],
            [-0.0398835, -0.398835, -0.02914564, 0.36048549, -0.03067962],
            [-0.0398835, -0.27765054, -0.29912627, 0.6166603, -0.02147573],
            [-0.0398835, -0.44792241, 0.24390295, 0.32366997, -0.01994175],
            [-0.0398835, -0.45252433, 0.24543694, 0.3282719, -0.01994175],
            [-0.0398835, -0.26077673, -0.29452431, 0.60745639, -0.01994175],
            [-0.05215535, -0.24543694, -0.46172822, 0.70409721, -0.01994175],
            [-0.05215535, -0.38656318, 0.02454369, 0.4632622, -0.02147573],
            [-0.05215535, -0.3850292, 0.02454369, 0.46172822, -0.02147573],
            [-0.05215535, -0.13192235, -0.69796127, 0.74704868, -0.02147573],
        ]
        self.learned_gripper_states = [
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
            1,
            1,
            0,
            0,
        ]
        for i in range(len(self.learned_waypoints)):
            # Each group of four placement poses starts with the same pickup routine.
            if i % 4 == 0:
                self.execute_pickup_waypoints()
            self.set_positions(self.learned_waypoints[i])
            if i > 0:
                if self.learned_gripper_states[i] != self.learned_gripper_states[i - 1]:
                    if self.learned_gripper_states[i] == 0:
                        self.gripper.release()
                    else:
                        self.gripper.grasp()
            time.sleep(2)

    def get_ee_pose(self):
        """Return XYZ in millimetres and extrinsic Z-Y-Z angles in radians."""
        joint_angles = self.position_fb

        # The home transform gives the tool pose at zero joint angles in millimetres.
        m_mat = np.array(
            [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 424.15],
                [0.0, 0.0, 1.0, 304.57],
                [0.0, 0.0, 0.0, 1.0],
            ]
        )

        # One space-frame screw axis per joint, ordered from waist to wrist.
        s_lst = np.array(
            [
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0, -104.57, 0.0],
                [-1.0, 0.0, 0.0, 0.0, -304.57, 50],
                [-1.0, 0.0, 0.0, 0.0, -304.57, 250],
                [0.0, 1.0, 0.0, -304.57, 0.0, 0.0],
            ]
        )

        H = FK_pox(joint_angles, m_mat, s_lst)

        x = H[0][3]
        y = H[1][3]
        z = H[2][3]

        rotation_matrix = H[:3, :3]

        r = Rotation.from_matrix(rotation_matrix)

        # Lowercase zyz selects extrinsic rotations about fixed axes in SciPy.
        phi, theta, psi = r.as_euler("zyz", degrees=False)
        self.ee_pose_var = x, y, z, phi, theta, psi

        return [x, y, z, phi, theta, psi]

    def parse_pox_param_file(self):
        """Return the failure code for the unused file loader."""
        return -1

    def parse_dh_param_file(self):
        print("Parsing DH config file...")
        dh_params = parse_dh_param_file(self.dh_config_file)
        print("DH config file parse exit.")
        return dh_params

    def get_dh_parameters(self):
        return self.dh_params


class RXArmThread(QThread):
    """Convert joint feedback into joint and tool pose readouts."""

    updateJointReadout = pyqtSignal(list)
    updateEndEffectorReadout = pyqtSignal(list)

    def __init__(self, rxarm, parent=None):
        QThread.__init__(self, parent=parent)
        self.rxarm = rxarm
        self.node = rclpy.create_node("rxarm_thread")
        self.subscription = self.node.create_subscription(
            JointState, "/rx200/joint_states", self.callback, 10
        )
        self.subscription
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

    def callback(self, data):
        # The first five entries describe the arm. The gripper has separate controls.
        self.rxarm.position_fb = np.asarray(data.position)[0:5]
        self.rxarm.velocity_fb = np.asarray(data.velocity)[0:5]
        self.rxarm.effort_fb = np.asarray(data.effort)[0:5]
        self.updateJointReadout.emit(self.rxarm.position_fb.tolist())
        self.updateEndEffectorReadout.emit(self.rxarm.get_ee_pose())
        if __name__ == "__main__":
            print(self.rxarm.position_fb)

    def run(self):
        try:
            while rclpy.ok():
                self.executor.spin_once(timeout_sec=0.02)
        finally:
            self.node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    rclpy.init()
    # Running this module directly sends arm and gripper commands.
    rxarm = RXArm()
    print(rxarm.joint_names)
    armThread = RXArmThread(rxarm)
    armThread.start()
    try:
        joint_positions = [-1.0, 0.5, 0.5, 0, 1.57]
        rxarm.initialize()

        rxarm.arm.go_to_home_pose()
        rxarm.set_gripper_pressure(0.5)
        rxarm.set_joint_positions(joint_positions, moving_time=2.0, accel_time=0.5, blocking=True)
        rxarm.gripper.grasp()
        rxarm.arm.go_to_home_pose()
        rxarm.gripper.release()
        rxarm.sleep()

    except KeyboardInterrupt:
        print("Shutting down")

    rclpy.shutdown()
