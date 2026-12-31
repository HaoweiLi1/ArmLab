"""Interbotix RX200 commands and ROS 2 joint feedback for the control station."""

import numpy as np
from functools import partial
from kinematics import FK_dh, FK_pox, get_pose_from_T
import time
import csv
import sys, os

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
    """Skip the wrapped call while the arm is uninitialized."""

    def func_out(self, *args, **kwargs):
        if self.initialized:
            return func(self, *args, **kwargs)
        else:
            print("WARNING: Trying to use the RXArm before initialized")

    return func_out


class RXArm(InterbotixManipulatorXS):
    """Expose five arm joints and the gripper through the Interbotix interface."""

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

        # Nine [theta, d, a, alpha] rows include fixed frame changes between the five joints.
        self.dh_params = np.array(
            [
                [0, 103.91, 0, 0],
                [np.pi / 2, 0, 0, np.pi / 2],
                [np.pi / 2, 0, 0, 0],
                [0, 0, 200, 0],
                [-np.pi / 2, 0, 50, 0],
                [0, 0, 200, 0],
                [0, 0, 174.15, 0],
                [np.pi / 2, 0, 0, np.pi / 2],
                [0, 0, 0, 0],
            ]
        )
        self.link = 5
        self.dh_config_file = dh_config_file
        if dh_config_file is not None:
            self.dh_params = RXArm.parse_dh_param_file(dh_config_file)
        self.M_matrix = []
        self.S_list = []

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
        # The home move blocks, but the sleep command returns before the arm settles.
        self.arm.go_to_sleep_pose(
            moving_time=self.moving_time, accel_time=self.accel_time, blocking=False
        )
        self.initialized = False

    def set_positions(self, joint_positions):
        """Send a nonblocking joint command using the current motion and acceleration times."""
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

    def get_ee_pose(self):
        """Compute [x, y, z, yaw, pitch, roll] from feedback in millimetres and radians."""
        pos = get_pose_from_T(FK_dh(self.dh_params, self.get_positions(), self.link))

        return pos.tolist()

    def parse_pox_param_file(self):
        """Return the failure code for the unimplemented PoX loader."""
        return -1

    def parse_dh_param_file(self):
        print("Parsing DH config file...")
        dh_params = parse_dh_param_file(self.dh_config_file)
        print("DH config file parse exit.")
        return dh_params

    def get_dh_parameters(self):
        return self.dh_params


class RXArmThread(QThread):
    """Convert joint feedback into joint and end-effector readouts."""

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
        # The first five entries describe arm joints. The gripper is controlled separately.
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
    # Running this module directly sends motion and gripper commands.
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
