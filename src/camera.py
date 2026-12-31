#!/usr/bin/env python3

"""RGB-D frames, AprilTag calibration and block detection for the control station."""

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, MultiThreadedExecutor

import cv2
import time
import numpy as np
from PyQt5.QtGui import QImage
from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
from apriltag_msgs.msg import *
from cv_bridge import CvBridge, CvBridgeError


class Camera:
    """Keep the latest sensor frames and the transforms between the board and camera."""

    COLOR_DEFINITIONS = {
        "RED": np.array([(165, 50, 80), (179, 255, 255)], dtype=np.uint8),
        "ORANGE": np.array([(2, 70, 80), (15, 255, 255)], dtype=np.uint8),
        "YELLOW": np.array([(16, 100, 90), (30, 255, 255)], dtype=np.uint8),
        "GREEN": np.array([(50, 50, 55), (90, 255, 255)], dtype=np.uint8),
        "BLUE": np.array([(95, 50, 50), (108, 255, 200)], dtype=np.uint8),
        "PURPLE": np.array([(109, 30, 20), (165, 255, 255)], dtype=np.uint8),
    }

    def __init__(self):
        self.VideoFrame = np.zeros((720, 1280, 3)).astype(np.uint8)
        self.GridFrame = np.zeros((720, 1280, 3)).astype(np.uint8)
        self.TagImageFrame = np.zeros((720, 1280, 3)).astype(np.uint8)
        self.DepthFrameRaw = np.zeros((720, 1280)).astype(np.uint16)
        self.DepthFrameHSV = np.zeros((720, 1280, 3)).astype(np.uint8)
        self.DepthFrameRGB = np.zeros((720, 1280, 3)).astype(np.uint8)

        self.cameraCalibrated = False
        self.intrinsic_matrix = np.eye(3)
        self.extrinsic_matrix = np.eye(4)
        self.last_click = np.array([0, 0])
        self.new_click = False
        self.rgb_click_points = np.zeros((5, 2), int)
        self.depth_click_points = np.zeros((5, 2), int)

        self.grid_x_points = np.arange(-450, 500, 50)
        self.grid_y_points = np.arange(-175, 525, 50)
        self.grid_points = np.array(np.meshgrid(self.grid_x_points, self.grid_y_points))
        self.tag_detections = np.array([])
        self.tag_locations = [[-250, -25], [250, -25], [250, 275]]
        self.block_contours = np.array([])
        self.block_detections = np.array([])

        # Board coordinates in millimetres. Rows correspond to tag IDs 1 through 4.
        self.april_tag_locations = np.array([[-250, -25], [250, -25], [250, 275], [-250, 275]])
        self.board_corners = np.array(
            [[-595.6, -185, 0], [595.6, -185, 0], [595.6, 485, 0], [-595.6, 485, 0]]
        )

        self.image_tag_locations = np.zeros([4, 2])
        self.distortionMatrix = np.array([])
        self.rgbHomographyMatrix = np.array([])
        self.rgbhomographyMatrixInv = np.eye(3)
        self.depthHomographyMatrix = np.array([])
        self.depthHomographyMatrixInv = np.array([])
        self.loadManualCameraCalibration()

    def processVideoFrame(self):
        cv2.drawContours(self.VideoFrame, self.block_contours, -1, (255, 0, 255), 3)

    def ColorizeDepthFrame(self):
        """Map raw depth to display colors without changing the samples used for 3D lookup."""
        self.DepthFrameHSV[..., 0] = self.DepthFrameRaw >> 1
        self.DepthFrameHSV[..., 1] = 0xFF
        self.DepthFrameHSV[..., 2] = 0x9F
        self.DepthFrameRGB = cv2.cvtColor(self.DepthFrameHSV, cv2.COLOR_HSV2RGB)

    def loadVideoFrame(self):
        self.VideoFrame = cv2.cvtColor(
            cv2.imread("data/rgb_image.png", cv2.IMREAD_UNCHANGED), cv2.COLOR_BGR2RGB
        )

    def loadDepthFrame(self):
        self.DepthFrameRaw = cv2.imread("data/raw_depth.png", 0).astype(np.uint16)

    def convertQtVideoFrame(self):
        try:
            frame = cv2.resize(self.VideoFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtGridFrame(self):
        try:
            frame = cv2.resize(self.GridFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtDepthFrame(self):
        try:
            img = QImage(
                self.DepthFrameRGB,
                self.DepthFrameRGB.shape[1],
                self.DepthFrameRGB.shape[0],
                QImage.Format_RGB888,
            )
            return img
        except:
            return None

    def convertQtTagImageFrame(self):
        try:
            frame = cv2.resize(self.TagImageFrame, (1280, 720))
            img = QImage(frame, frame.shape[1], frame.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def getAffineTransform(self, coord1, coord2):
        """Fit an affine transform to the first three point pairs."""
        pts1 = coord1[0:3].astype(np.float32)
        pts2 = coord2[0:3].astype(np.float32)
        print(cv2.getAffineTransform(pts1, pts2))
        return cv2.getAffineTransform(pts1, pts2)

    def loadManualCameraCalibration(self):
        """Seed the camera model with measured offsets before live calibration."""
        self.intrinsic_matrix = np.array([[892.877, 0, 656.044], [0, 893.414, 383], [0, 0, 1]])

        # Convert the measured tilt to radians. Translations stay in millimetres.
        xRot = 172
        xRot = xRot * np.pi / 180.0
        xTrans = 20
        yTrans = 187
        zTrans = 1000

        self.extrinsic_matrix = np.array(
            [
                [1, 0, 0, xTrans],
                [0, np.cos(xRot), np.sin(xRot), yTrans],
                [0, np.sin(xRot), np.cos(xRot), zTrans],
                [0, 0, 0, 1],
            ]
        )

    def loadCameraCalibration(self):
        """Estimate the board-to-camera transform from the stored tag centers."""
        self.solveExtrinsicPnP()

    def blockDetector(self):
        """Annotate the grid and return color, rotated rectangle, size and world XYZ per block."""
        rgbImage = self.GridFrame.copy()
        hsvImage = cv2.cvtColor(rgbImage, cv2.COLOR_RGB2HSV)

        uvBlockInfo = []
        worldBlockInfo = []

        for color_name, (lower, upper) in self.COLOR_DEFINITIONS.items():
            # Red straddles the two ends of OpenCV's hue range.
            if color_name == "RED":
                thresh = cv2.inRange(hsvImage, lower, upper) | cv2.inRange(
                    hsvImage, np.array([0, 40, 40]), np.array([3, 255, 255])
                )
            else:
                thresh = cv2.inRange(hsvImage, lower, upper)

            mask = np.zeros_like(thresh)
            # Restrict the search to the board and exclude the arm base in the warped view.
            cv2.rectangle(mask, (100, 12), (1170, 700), 255, cv2.FILLED)
            cv2.rectangle(mask, (550, 390), (723, 720), 0, cv2.FILLED)

            kernel = np.ones((6, 6), np.uint8)
            thresh = cv2.morphologyEx(thresh, cv2.MORPH_OPEN, kernel)

            thresh = cv2.bitwise_and(thresh, mask)

            contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            for contour in contours:
                contourArea = cv2.contourArea(contour)
                if contourArea > 700 and contourArea < 5000:
                    convexHull = cv2.convexHull(contour, returnPoints=False)
                    convexityDefects = cv2.convexityDefects(contour, convexHull)

                    concave = False
                    for i in range(convexityDefects.shape[0]):
                        s, e, f, d = convexityDefects[i, 0]
                        # OpenCV reports defect depth in units of 1/256 pixel.
                        if d > 20 * 256:
                            concave = True

                    rect = cv2.minAreaRect(contour)
                    _, (width, height), _ = rect
                    aspect_ratio = min(width, height) / max(width, height)

                    if concave is False and aspect_ratio < 1.45 and aspect_ratio > 0.65:
                        minRect = cv2.minAreaRect(contour)
                        # The gap between the two area bands leaves ambiguous sizes unclassified.
                        if contourArea > 650 and contourArea < 1200:
                            uvBlockInfo.append((color_name, minRect, "SMALL"))
                        elif contourArea > 1500 and contourArea < 5000:
                            uvBlockInfo.append((color_name, minRect, "LARGE"))

        print(uvBlockInfo)
        for color_name, minRect, size in uvBlockInfo:
            boxCorners = np.intp(cv2.boxPoints(minRect))
            centerX = np.mean(boxCorners, axis=0)[0]
            centerY = np.mean(boxCorners, axis=0)[1]
            theta = minRect[2]
            # Depth is aligned to the original RGB frame. Undo the grid warp before indexing it.
            unwarpedCenterPoint = self.homographyUnwarpPoints([centerX, centerY])
            depth = self.DepthFrameRaw[int(unwarpedCenterPoint[1])][int(unwarpedCenterPoint[0])]
            worldPoint = self.imageToWorld(unwarpedCenterPoint[0], unwarpedCenterPoint[1], depth)
            worldBlockInfo.append((color_name, minRect, size, worldPoint))

        for color_name, minRect, size, worldPoint in worldBlockInfo:
            boxCorners = np.intp(cv2.boxPoints(minRect))
            centerX = np.mean(boxCorners, axis=0)[0]
            centerY = np.mean(boxCorners, axis=0)[1]
            theta = minRect[2]
            cv2.drawContours(self.GridFrame, [boxCorners], 0, (255, 255, 0), 2)
            cv2.circle(self.GridFrame, (int(centerX), int(centerY)), 3, (0, 0, 255), -1)
            cv2.putText(
                self.GridFrame,
                f"{color_name}",
                (boxCorners[0][0], boxCorners[0][1] - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 0),
                2,
            )
            cv2.putText(
                self.GridFrame,
                f"th:{int(theta)}",
                (boxCorners[3][0], boxCorners[3][1] + 20),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (255, 255, 0),
                2,
            )
        print(worldBlockInfo)
        return worldBlockInfo

    def detectBlocksInDepthImage(self):
        """Reserved for depth-only detection. The live detector uses color contours."""
        pass

    def projectGridInRGBImage(self):
        """Project the 50 mm board grid onto the color image before warping the display."""
        self.GridFrame = self.VideoFrame.copy()
        self.calcRGBHomographyMatrix()

        for x in self.grid_x_points:
            for y in self.grid_y_points:
                uvPoint = self.worldToImage(x, y, 0)
                cv2.circle(self.GridFrame, (uvPoint[0][0], uvPoint[1][0]), 4, (255, 255, 0), -1)

        if self.rgbHomographyMatrix is not None:
            self.GridFrame = self.homographyWarpFrame(self.GridFrame)

    def drawTagsInRGBImage(self, msg):
        """Cache tag centers by ID and draw detections on a separate copy of the RGB frame."""
        modified_image = self.VideoFrame.copy()

        # Only board IDs 1 through 4 have rows in the calibration array.
        for detection in msg.detections:
            self.image_tag_locations[detection.id - 1] = [detection.centre.x, detection.centre.y]
            cv2.circle(
                modified_image,
                (int(detection.centre.x), int(detection.centre.y)),
                6,
                (255, 255, 0),
                -1,
            )

            cv2.rectangle(
                modified_image,
                (int(detection.corners[0].x - 10), int(detection.corners[0].y + 10)),
                (int(detection.corners[2].x + 10), int(detection.corners[2].y - 10)),
                (255, 255, 0),
                3,
            )

            cv2.putText(
                modified_image,
                "ID:" + str(detection.id),
                [int(detection.centre.x + 30), int(detection.centre.y - 30)],
                cv2.FONT_HERSHEY_SIMPLEX,
                1.5,
                (255, 255, 0),
                3,
            )
        self.TagImageFrame = modified_image

    def imageToWorld(self, u, v, d):
        """Back-project an RGB pixel at depth d, then invert the board-to-camera transform."""
        cameraPosition = (d * np.linalg.inv(self.intrinsic_matrix)) @ np.array([[u], [v], [1]])
        worldPosition = np.linalg.inv(self.extrinsic_matrix) @ np.vstack((cameraPosition, [1]))
        return worldPosition[0:3]

    def worldToImage(self, x, y, z):
        cameraPosition = self.extrinsic_matrix @ np.array([[x], [y], [z], [1]])
        uv = 1 / cameraPosition[2] * self.intrinsic_matrix @ cameraPosition[0:3]
        return np.array(uv[0:2, :], np.int32)

    def solveExtrinsicPnP(self):
        """Fit the board-to-camera transform with all four tag centers at z = 0 mm."""
        [_, Rot, T] = cv2.solvePnP(
            np.hstack(((self.april_tag_locations), (np.array([[0], [0], [0], [0]])))).astype(
                "float32"
            ),
            np.array(self.image_tag_locations[:, 0:2], dtype=np.float32),
            self.intrinsic_matrix,
            self.distortionMatrix,
        )

        R, _ = cv2.Rodrigues(Rot)

        self.extrinsic_matrix = np.vstack(((np.hstack((R, T))), ([0, 0, 0, 1])))

    def calcRGBHomographyMatrix(self):
        """Fit the planar warp using a common depth of 1000 mm for the four tag rays."""
        sourcePoints = np.array([])
        for tag in self.image_tag_locations:
            if sourcePoints.any():
                sourcePoints = np.vstack(
                    (sourcePoints, self.imageToWorld(tag[0], tag[1], 1000).T[:, 0:2])
                )
            else:
                sourcePoints = self.imageToWorld(tag[0], tag[1], 1000).T[:, 0:2]
        sourcePoints = np.array(sourcePoints, dtype=np.float32)
        destPoints = np.array(self.april_tag_locations, dtype=np.float32)

        if sourcePoints.any():
            self.rgbHomographyMatrix = cv2.findHomography(sourcePoints, destPoints)[0]

    def homographyWarpFrame(self, frame):
        if self.rgbHomographyMatrix.any():
            return cv2.warpPerspective(frame, self.rgbHomographyMatrix, (1280, 720))

    def homographyUnwarpPoints(self, point):
        if self.rgbHomographyMatrix is not None:
            self.rgbhomographyMatrixInv = np.linalg.inv(self.rgbHomographyMatrix)
        return cv2.perspectiveTransform(np.array([[point]]), self.rgbhomographyMatrixInv)[0][0][:]


class ImageListener(Node):
    def __init__(self, topic, camera):
        super().__init__("image_listener")
        self.topic = topic
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(data, data.encoding)
        except CvBridgeError as e:
            print(e)
        self.camera.VideoFrame = cv_image


class TagDetectionListener(Node):
    def __init__(self, topic, camera):
        super().__init__("tag_detection_listener")
        self.topic = topic
        self.tag_sub = self.create_subscription(AprilTagDetectionArray, topic, self.callback, 10)
        self.camera = camera

    def callback(self, msg):
        self.camera.tag_detections = msg
        if np.any(self.camera.VideoFrame != 0):
            self.camera.drawTagsInRGBImage(msg)


class CameraInfoListener(Node):
    def __init__(self, topic, camera):
        super().__init__("camera_info_listener")
        self.topic = topic
        self.tag_sub = self.create_subscription(CameraInfo, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        # Live CameraInfo replaces the initial focal lengths and principal point.
        self.camera.intrinsic_matrix = np.reshape(data.k, (3, 3))


class DepthListener(Node):
    def __init__(self, topic, camera):
        super().__init__("depth_listener")
        self.topic = topic
        self.bridge = CvBridge()
        self.image_sub = self.create_subscription(Image, topic, self.callback, 10)
        self.camera = camera

    def callback(self, data):
        try:
            cv_depth = self.bridge.imgmsg_to_cv2(data, data.encoding)
        except CvBridgeError as e:
            print(e)
        self.camera.DepthFrameRaw = cv_depth
        self.camera.ColorizeDepthFrame()


class VideoThread(QThread):
    updateFrame = pyqtSignal(QImage, QImage, QImage, QImage)

    def __init__(self, camera, parent=None):
        QThread.__init__(self, parent=parent)
        self.camera = camera
        image_topic = "/camera/color/image_raw"
        depth_topic = "/camera/aligned_depth_to_color/image_raw"
        camera_info_topic = "/camera/color/camera_info"
        tag_detection_topic = "/detections"
        image_listener = ImageListener(image_topic, self.camera)
        depth_listener = DepthListener(depth_topic, self.camera)
        camera_info_listener = CameraInfoListener(camera_info_topic, self.camera)
        tag_detection_listener = TagDetectionListener(tag_detection_topic, self.camera)

        self.executor = SingleThreadedExecutor()
        self.executor.add_node(image_listener)
        self.executor.add_node(depth_listener)
        self.executor.add_node(camera_info_listener)
        self.executor.add_node(tag_detection_listener)

    def run(self):
        if __name__ == "__main__":
            cv2.namedWindow("Image window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Depth window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Tag window", cv2.WINDOW_NORMAL)
            cv2.namedWindow("Grid window", cv2.WINDOW_NORMAL)
            time.sleep(0.5)
        try:
            while rclpy.ok():
                start_time = time.time()
                rgb_frame = self.camera.convertQtVideoFrame()
                depth_frame = self.camera.convertQtDepthFrame()
                tag_frame = self.camera.convertQtTagImageFrame()
                self.camera.projectGridInRGBImage()
                # Detection annotates GridFrame in place before Qt receives the frame.
                self.camera.blockDetector()
                grid_frame = self.camera.convertQtGridFrame()
                if (rgb_frame != None) & (depth_frame != None):
                    self.updateFrame.emit(rgb_frame, depth_frame, tag_frame, grid_frame)
                self.executor.spin_once()
                elapsed_time = time.time() - start_time
                sleep_time = max(0.03 - elapsed_time, 0)
                time.sleep(sleep_time)

                if __name__ == "__main__":
                    cv2.imshow(
                        "Image window", cv2.cvtColor(self.camera.VideoFrame, cv2.COLOR_RGB2BGR)
                    )
                    cv2.imshow("Depth window", self.camera.DepthFrameRGB)
                    cv2.imshow(
                        "Tag window", cv2.cvtColor(self.camera.TagImageFrame, cv2.COLOR_RGB2BGR)
                    )
                    cv2.imshow(
                        "Grid window", cv2.cvtColor(self.camera.GridFrame, cv2.COLOR_RGB2BGR)
                    )
                    cv2.waitKey(3)
                    time.sleep(0.03)
        except KeyboardInterrupt:
            pass

        self.executor.shutdown()


def main(args=None):
    rclpy.init(args=args)
    try:
        camera = Camera()
        videoThread = VideoThread(camera)
        videoThread.start()
        try:
            videoThread.executor.spin()
        finally:
            videoThread.executor.shutdown()
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
