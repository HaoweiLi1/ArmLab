"""Dispatch control station requests and publish the arm state."""

from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
import time
import numpy as np
import rclpy
import pdb


class StateMachine:
    """Handle initialization, direct control, calibration and the built-in motion sequence."""

    def __init__(self, rxarm, camera):
        self.rxarm = rxarm
        self.camera = camera
        self.status_message = "State: Idle"
        self.current_state = "idle"
        self.next_state = "idle"
        self.waypoints = [
            [-np.pi / 2, -0.5, -0.3, 0.0, 0.0],
            [0.75 * -np.pi / 2, 0.5, 0.3, -np.pi / 3, np.pi / 2],
            [0.5 * -np.pi / 2, -0.5, -0.3, np.pi / 2, 0.0],
            [0.25 * -np.pi / 2, 0.5, 0.3, -np.pi / 3, np.pi / 2],
            [0.0, 0.0, 0.0, 0.0, 0.0],
            [0.25 * np.pi / 2, -0.5, -0.3, 0.0, np.pi / 2],
            [0.5 * np.pi / 2, 0.5, 0.3, -np.pi / 3, 0.0],
            [0.75 * np.pi / 2, -0.5, -0.3, 0.0, np.pi / 2],
            [np.pi / 2, 0.5, 0.3, -np.pi / 3, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0],
        ]

    def set_next_state(self, state):
        self.next_state = state

    def run(self):
        # A handler can change the state before the next check in this pass.
        if self.next_state == "initialize_rxarm":
            self.initialize_rxarm()

        if self.next_state == "idle":
            self.idle()

        if self.next_state == "estop":
            self.estop()

        if self.next_state == "execute":
            self.execute()

        if self.next_state == "calibrate":
            self.calibrate()

        if self.next_state == "detect":
            self.detect()

        if self.next_state == "manual":
            self.manual()

    def manual(self):
        self.status_message = "State: Manual - Use sliders to control arm"
        self.current_state = "manual"

    def idle(self):
        self.status_message = "State: Idle - Waiting for input"
        self.current_state = "idle"

    def estop(self):
        self.status_message = "EMERGENCY STOP - Check rxarm and restart program"
        self.current_state = "estop"
        self.rxarm.disable_torque()

    def execute(self):
        """Send the ten built-in waypoints with a three-second pause after each command."""
        self.status_message = "State: Execute - Executing motion plan"
        for wp in self.waypoints:
            self.rxarm.set_positions(wp)
            time.sleep(3)

        self.next_state = "idle"

    def calibrate(self):
        """Estimate the display warp and the board-to-camera transform from the current tags."""
        self.current_state = "calibrate"
        self.next_state = "idle"

        self.camera.find_homography_matrix()
        self.camera.find_calibration_matrix()
        self.camera.cameraCalibrated = True
        self.status_message = "Calibration - Completed Calibration"

    def detect(self):
        """Placeholder for a state request. The video thread runs the detector."""
        time.sleep(1)

    def initialize_rxarm(self):
        self.current_state = "initialize_rxarm"
        self.status_message = "RXArm Initialized!"
        if not self.rxarm.initialize():
            print("Failed to initialize the rxarm")
            self.status_message = "State: Failed to initialize the rxarm!"
            time.sleep(5)
        self.next_state = "idle"


class StateMachineThread(QThread):
    """Publish the status after each pass through the state handlers."""

    updateStatusMessage = pyqtSignal(str)

    def __init__(self, state_machine, parent=None):
        QThread.__init__(self, parent=parent)
        self.sm = state_machine

    def run(self):
        while True:
            self.sm.run()
            self.updateStatusMessage.emit(self.sm.status_message)
            time.sleep(0.05)
