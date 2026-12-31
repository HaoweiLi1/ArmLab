#!/usr/bin/python
"""PyQt5 controls for the RX200, including teaching and click-based manipulation."""

import os, sys

script_path = os.path.dirname(os.path.realpath(__file__))

import argparse
import cv2
import numpy as np
import rclpy
import time
from functools import partial

from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
from PyQt5.QtGui import QPixmap, QImage, QCursor
from PyQt5.QtWidgets import QApplication, QWidget, QLabel, QMainWindow, QFileDialog

from resource.ui import Ui_MainWindow
from rxarm import RXArm, RXArmThread
from camera import Camera, VideoThread
import camera as camera
from state_machine import StateMachine, StateMachineThread
from apriltag_msgs.msg import *
from kinematics import IK_geometric

D2R = np.pi / 180.0
R2D = 180.0 / np.pi


class Gui(QMainWindow):
    """Connect operator controls to the arm, camera and state machine."""

    def __init__(self, parent=None, dh_config_file=None):
        QWidget.__init__(self, parent)
        self.ui = Ui_MainWindow()
        self.ui.setupUi(self)
        # Readouts and sliders follow the same base-to-wrist order as joint feedback.
        self.joint_readouts = [
            self.ui.rdoutBaseJC,
            self.ui.rdoutShoulderJC,
            self.ui.rdoutElbowJC,
            self.ui.rdoutWristAJC,
            self.ui.rdoutWristRJC,
        ]
        self.joint_slider_rdouts = [
            self.ui.rdoutBase,
            self.ui.rdoutShoulder,
            self.ui.rdoutElbow,
            self.ui.rdoutWristA,
            self.ui.rdoutWristR,
        ]
        self.joint_sliders = [
            self.ui.sldrBase,
            self.ui.sldrShoulder,
            self.ui.sldrElbow,
            self.ui.sldrWristA,
            self.ui.sldrWristR,
        ]
        self.camera = Camera()
        print("Creating rx arm...")
        if dh_config_file is not None:
            self.rxarm = RXArm(dh_config_file=dh_config_file)
        else:
            self.rxarm = RXArm()
        print("Done creating rx arm instance.")
        self.sm = StateMachine(self.rxarm, self.camera)
        self.ui.videoDisplay.setMouseTracking(True)
        self.ui.videoDisplay.mouseMoveEvent = self.trackMouse
        self.ui.videoDisplay.mousePressEvent = self.calibrateMousePress

        nxt_if_arm_init = lambda next_state: self.sm.set_next_state(next_state)
        self.ui.btn_estop.clicked.connect(self.estop)
        self.ui.btn_init_arm.clicked.connect(self.initRxarm)
        self.ui.btn_torq_off.clicked.connect(lambda: self.rxarm.disable_torque())
        self.ui.btn_torq_on.clicked.connect(lambda: self.rxarm.enable_torque())
        self.ui.btn_sleep_arm.clicked.connect(lambda: self.rxarm.sleep())

        self.ui.btnUser1.setText("Calibrate")
        self.ui.btnUser1.clicked.connect(partial(nxt_if_arm_init, "calibrate"))
        self.ui.btnUser2.setText("Open Gripper")
        self.ui.btnUser2.clicked.connect(lambda: self.rxarm.gripper.release())
        self.ui.btnUser3.setText("Close Gripper")
        self.ui.btnUser3.clicked.connect(lambda: self.rxarm.gripper.grasp())
        self.ui.btnUser4.setText("Execute")
        self.ui.btnUser4.clicked.connect(partial(nxt_if_arm_init, "execute"))
        self.ui.btnUser5.setText("Start Teaching")
        self.ui.btnUser5.clicked.connect(lambda: self.rxarm.start_teaching())
        self.ui.btnUser6.setText("Record Waypoint with Gripper Open")
        self.ui.btnUser6.clicked.connect(lambda: self.rxarm.record_waypoint(0))
        self.ui.btnUser7.setText("Record Waypoint with Gripper Closed")
        self.ui.btnUser7.clicked.connect(lambda: self.rxarm.record_waypoint(1))
        self.ui.btnUser8.setText("Execute Learned Path")
        self.ui.btnUser8.clicked.connect(lambda: self.rxarm.execute_learned_waypoints())
        self.ui.btnUser9.setText("Stop Executing")
        self.ui.btnUser9.clicked.connect(lambda: self.rxarm.stop_executing_waypoints(1))
        self.ui.btnUser10.setText("Stop Executing")
        self.ui.btnUser10.clicked.connect(lambda: self.rxarm.stop_executing_waypoints(1))
        self.ui.btnUser11.setText("Grab")
        self.ui.btnUser11.clicked.connect(lambda: self.grabBlock())
        self.ui.btnUser12.setText("Drop")
        self.ui.btnUser12.clicked.connect(lambda: self.dropBlock())
        for sldr in self.joint_sliders:
            sldr.valueChanged.connect(self.sliderChange)
        self.ui.sldrMoveTime.valueChanged.connect(self.sliderChange)
        self.ui.sldrAccelTime.valueChanged.connect(self.sliderChange)
        self.ui.chk_directcontrol.stateChanged.connect(self.directControlChk)
        self.ui.rdoutStatus.setText("Waiting for input")
        self.ui.SliderFrame.setEnabled(False)

        self.StateMachineThread = StateMachineThread(self.sm)
        self.StateMachineThread.updateStatusMessage.connect(self.updateStatusMessage)
        self.StateMachineThread.start()
        self.VideoThread = VideoThread(self.camera)
        self.VideoThread.updateFrame.connect(self.setImage)
        self.VideoThread.start()
        self.ArmThread = RXArmThread(self.rxarm)
        self.ArmThread.updateJointReadout.connect(self.updateJointReadout)
        self.ArmThread.updateEndEffectorReadout.connect(self.updateEndEffectorReadout)
        self.ArmThread.start()

    @pyqtSlot(str)
    def updateStatusMessage(self, msg):
        self.ui.rdoutStatus.setText(msg)

    @pyqtSlot(list)
    def updateJointReadout(self, joints):
        for rdout, joint in zip(self.joint_readouts, joints):
            rdout.setText(str("%+.2f" % (joint * R2D)))

    @pyqtSlot(list)
    def updateEndEffectorReadout(self, pos):
        self.ui.rdoutX.setText(str("%+.2f mm" % (pos[0])))
        self.ui.rdoutY.setText(str("%+.2f mm" % (pos[1])))
        self.ui.rdoutZ.setText(str("%+.2f mm" % (pos[2])))
        self.ui.rdoutPhi.setText(str("%+.2f rad" % (pos[3])))
        self.ui.rdoutTheta.setText(str("%+.2f rad" % (pos[4])))
        self.ui.rdoutPsi.setText(str("%+.2f rad" % (pos[5])))

    @pyqtSlot(QImage, QImage, QImage, QImage)
    def setImage(self, rgb_image, depth_image, tag_image, grid_image):
        if self.ui.radioVideo.isChecked():
            self.ui.videoDisplay.setPixmap(QPixmap.fromImage(rgb_image))
        if self.ui.radioDepth.isChecked():
            self.ui.videoDisplay.setPixmap(QPixmap.fromImage(depth_image))
        if self.ui.radioUsr1.isChecked():
            self.ui.videoDisplay.setPixmap(QPixmap.fromImage(tag_image))
        if self.ui.radioUsr2.isChecked():
            self.ui.videoDisplay.setPixmap(QPixmap.fromImage(grid_image))

    def estop(self):
        self.rxarm.disable_torque()
        self.sm.set_next_state("estop")

    def sliderChange(self):
        for rdout, sldr in zip(self.joint_slider_rdouts, self.joint_sliders):
            rdout.setText(str(sldr.value()))

        self.ui.rdoutMoveTime.setText(str(self.ui.sldrMoveTime.value() / 10.0) + "s")
        self.ui.rdoutAccelTime.setText(str(self.ui.sldrAccelTime.value() / 20.0) + "s")
        self.rxarm.set_moving_time(self.ui.sldrMoveTime.value() / 10.0)
        self.rxarm.set_accel_time(self.ui.sldrAccelTime.value() / 20.0)

        if self.rxarm.initialized:
            joint_positions = np.array([sldr.value() * D2R for sldr in self.joint_sliders])
            self.rxarm.set_positions(joint_positions[0 : self.rxarm.num_joints])

    def directControlChk(self, state):
        if state == Qt.Checked and self.rxarm.initialized:
            self.sm.set_next_state("manual")
            self.ui.SliderFrame.setEnabled(True)
        else:
            self.sm.set_next_state("idle")
            self.ui.SliderFrame.setEnabled(False)
            self.ui.chk_directcontrol.setChecked(False)

    def trackMouse(self, mouse_event):
        """Show depth and board coordinates at the cursor."""
        pt = mouse_event.pos()
        if self.camera.DepthFrameRaw.any() != 0:
            x = pt.x()
            y = pt.y()
            world_ = self.mouse2world(x, y)
            self.ui.rdoutMousePixels.setText("(%.0f,%.0f,%.0f)" % (x, y, world_[-1]))

            self.ui.rdoutMouseWorld.setText(
                "(%.2f, %.2f, %.2f)" % (world_[0], world_[1], world_[2])
            )

    def mouse2world(self, x, y):
        """Return board XYZ and the camera depth at a display pixel, all in millimetres."""
        extrinsic_matrix = self.camera.extrinsic_matrix
        H = self.camera.homography_matrix
        K = self.camera.intrinsic_matrix
        world_ = [0, 0, 0]

        uv1 = np.array([[x], [y], [1]])

        # Undo the display warp before looking up depth in the original camera frame.
        uv1_o = np.linalg.inv(H) @ uv1
        uv1_o = uv1_o / float(uv1_o[2])
        z = self.camera.DepthFrameRaw[int(uv1_o[1])][int(uv1_o[0])]

        normalized_camera_coords = np.linalg.inv(K) @ (uv1_o * z)
        cam_hom = np.vstack((normalized_camera_coords, [1]))
        world_hom = np.linalg.inv(extrinsic_matrix) @ cam_hom
        world_ = world_hom
        # The cursor readout uses camera depth alongside the three board coordinates.
        world_[3] = z
        return world_

    def grabBlock(self):
        """Approach the selected point, close the gripper and lift."""
        self.rxarm.gripper.release()
        x = self.camera.last_click[0]
        y = self.camera.last_click[1]
        w_pt = self.mouse2world(x, y)
        w_pt[2] = w_pt[2]
        pts = IK_geometric(w_pt)
        self.rxarm.set_positions(pts)
        time.sleep(2)

        # The descent and lift are relative to the preceding target.
        w_pt[2] = w_pt[2] - 50
        pts = IK_geometric(w_pt)
        self.rxarm.set_positions(pts)
        self.rxarm.gripper.grasp()
        time.sleep(2)

        w_pt[2] = w_pt[2] + 150
        pts = IK_geometric(w_pt)
        self.rxarm.set_positions(pts)

    def dropBlock(self):
        """Approach from above, release the block and retract."""
        x = self.camera.last_click[0]
        y = self.camera.last_click[1]
        w_pt = self.mouse2world(x, y)
        # Approach 85 mm above the selected point, then descend to 5 mm above it.
        w_pt[2] = w_pt[2] + 85
        pts = IK_geometric(w_pt)
        self.rxarm.set_positions(pts)
        time.sleep(2)

        w_pt[2] = w_pt[2] - 80
        pts = IK_geometric(w_pt)
        self.rxarm.set_positions(pts)
        time.sleep(2)

        w_pt[2] = w_pt[2] + 150
        pts = IK_geometric(w_pt)
        self.rxarm.gripper.release()
        self.rxarm.set_positions(pts)

    def calibrateMousePress(self, mouse_event):
        """Save the most recent display pixel for Grab and Drop."""
        pt = mouse_event.pos()
        self.camera.last_click[0] = pt.x()
        self.camera.last_click[1] = pt.y()
        self.camera.new_click = True
        print(self.camera.last_click)

    def initRxarm(self):
        self.ui.SliderFrame.setEnabled(False)
        self.ui.chk_directcontrol.setChecked(False)
        self.rxarm.enable_torque()
        self.sm.set_next_state("initialize_rxarm")


def main(args=None):
    app = QApplication(sys.argv)
    app_window = Gui(dh_config_file=args["dhconfig"])
    app_window.show()

    app_window.VideoThread.setPriority(QThread.HighPriority)
    app_window.ArmThread.setPriority(QThread.NormalPriority)
    app_window.StateMachineThread.setPriority(QThread.LowPriority)

    sys.exit(app.exec_())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--dhconfig", required=False, help="path to DH parameters csv file")
    main(args=vars(ap.parse_args()))
