"""Dispatch control station requests and replay RX200 joint waypoints."""

from PyQt5.QtCore import QThread, Qt, pyqtSignal, pyqtSlot, QTimer
import time
import numpy as np
import rclpy


class StateMachine:
    """Share the arm and camera between GUI requests and the state machine worker."""

    def __init__(self, rxarm, camera):
        self.rxarm = rxarm
        self.camera = camera
        self.status_message = "State: Idle"
        self.current_state = "idle"
        self.next_state = "idle"

        # Record stores five joint angles per row. Gripper commands are separate.
        self.demo_waypoints = np.zeros(shape=(0, 5))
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
        """Set the next state for the worker thread to read."""
        self.next_state = state

    def run(self):
        """Check states in order. A transition can match a later check in the same pass."""
        if self.next_state == "initialize_rxarm":
            self.initialize_rxarm()

        if self.next_state == "idle":
            self.idle()

        if self.next_state == "estop":
            self.estop()

        if self.next_state == "execute":
            self.execute()

        if self.next_state == "record":
            self.record()

        if self.next_state == "replay":
            self.replay()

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
        """Send the built-in waypoints with a three-second pause between commands."""
        self.status_message = "State: Execute - Executing motion plan"
        for waypoint in self.waypoints:
            curpoint = self.rxarm.get_positions()
            diff = 2 * np.max(np.abs(curpoint - waypoint))
            # This command uses the previous timing settings. The updates below affect the next move.
            self.rxarm.set_positions(waypoint)
            self.rxarm.set_accel_time(diff / 4)
            self.rxarm.set_moving_time(diff)
            time.sleep(3)
            print("diff: ", diff)
        self.next_state = "idle"

    def record(self):
        self.current_state = "record"
        self.status_message = "State: Record - Recording motion waypoint"
        self.demo_waypoints = np.vstack([self.demo_waypoints, self.rxarm.get_positions()])
        print(self.demo_waypoints)
        print("")
        self.next_state = "idle"

    def replay(self):
        self.current_state = "replay"
        self.status_message = "State: Replay - Replaying recorded motion"
        # The largest angle change sets this pause and the duration of the next move.
        for waypoint in self.demo_waypoints:
            curpoint = self.rxarm.get_positions()
            diff = 2 * np.max(np.abs(curpoint - waypoint))
            self.rxarm.set_positions(waypoint)
            self.rxarm.set_moving_time(diff)
            self.rxarm.set_accel_time(diff / 4)
            time.sleep(diff)
            print("waypoint: ", waypoint)
            print("diff: ", diff)

        self.next_state = "idle"

    def calibrate(self):
        """Run the tag calibration once per camera instance."""
        self.current_state = "calibrate"
        self.next_state = "idle"

        if self.camera.cameraCalibrated == False:
            self.camera.loadCameraCalibration()
            self.camera.cameraCalibrated = True
        self.status_message = "Calibration - Completed Calibration"

    def detect(self):
        """Placeholder state. The video thread runs block detection."""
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
    """Publish status after each state handler returns."""

    updateStatusMessage = pyqtSignal(str)

    def __init__(self, state_machine, parent=None):
        QThread.__init__(self, parent=parent)
        self.sm = state_machine

    def run(self):
        while True:
            self.sm.run()
            self.updateStatusMessage.emit(self.sm.status_message)
            time.sleep(0.05)
