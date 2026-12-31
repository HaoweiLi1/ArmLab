#!/usr/bin/env python3
"""RealSense image streams, AprilTag calibration and depth-based block detection."""

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor, MultiThreadedExecutor

import cv2
import sys
import time
import numpy as np
from PyQt5.QtGui import QImage
from PyQt5.QtCore import QThread, pyqtSignal, QTimer
from std_msgs.msg import String
from sensor_msgs.msg import Image, CameraInfo
from apriltag_msgs.msg import *
from cv_bridge import CvBridge, CvBridgeError


class Camera:
    """Store the latest frames and the transforms between the display, camera and board."""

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
        self.homography_matrix = np.eye(3)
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
        self.block_detections = []
        self.min_area = 250
        self.max_area = 1750

        self.color_ranges = {
            "red": ((0, 128, 30), (10, 255, 255)),
            "red_alt": ((170, 128, 30), (180, 255, 255)),
            "orange": ((5, 50, 30), (15, 255, 255)),
            "yellow": ((20, 50, 30), (30, 255, 255)),
            "green": ((35, 50, 30), (85, 255, 255)),
            "blue": ((100, 50, 30), (130, 255, 255)),
            "purple": ((140, 50, 30), (160, 255, 255)),
        }

        self.mask_positions = {
            "workspace": ((150, 60), (1130, 681)),
            "robot_arm": ((540, 385), (741, 681)),
        }

    def processVideoFrame(self):
        cv2.drawContours(
            self.VideoFrame, [d["contour"] for d in self.block_detections], -1, (255, 0, 255), 3
        )

    def ColorizeDepthFrame(self):
        """Map depth to display colors while preserving the raw samples for measurement."""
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
            frame = cv2.warpPerspective(
                frame, self.homography_matrix, (frame.shape[1], frame.shape[0])
            )
            img = QImage(frame, frame.shape[1], frame.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def convertQtGridFrame(self):

        try:
            frame = cv2.resize(self.GridFrame, (1280, 720))
            frame = cv2.warpPerspective(
                frame, self.homography_matrix, (frame.shape[1], frame.shape[0])
            )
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
            frame = cv2.warpPerspective(
                frame, self.homography_matrix, (frame.shape[1], frame.shape[0])
            )
            img = QImage(frame, frame.shape[1], frame.shape[0], QImage.Format_RGB888)
            return img
        except:
            return None

    def getAffineTransform(self, coord1, coord2):
        """Fit a planar transform from the first three pairs of points."""
        pts1 = coord1[0:3].astype(np.float32)
        pts2 = coord2[0:3].astype(np.float32)
        print(cv2.getAffineTransform(pts1, pts2))
        return cv2.getAffineTransform(pts1, pts2)

    def loadCameraCalibration(self):
        pass

    def blockDetector(self):
        """Store labeled contours in camera pixels and draw them on the color frame."""
        if self.VideoFrame is None or self.DepthFrameRaw is None:
            return

        img_depth = self.DepthFrameRaw.copy()
        img_rgb = self.VideoFrame.copy()
        # The live detector thresholds raw depth in millimetres before color classification.
        self.lower_depth = 947
        self.upper_depth = 974

        mask_depth = cv2.inRange(img_depth, self.lower_depth, self.upper_depth)

        mask = np.zeros_like(mask_depth, dtype=np.uint8)

        workspace_top_left, workspace_bottom_right = self.mask_positions["workspace"]
        cv2.rectangle(mask, workspace_top_left, workspace_bottom_right, 255, cv2.FILLED)

        robot_arm_top_left, robot_arm_bottom_right = self.mask_positions["robot_arm"]
        cv2.rectangle(mask, robot_arm_top_left, robot_arm_bottom_right, 0, cv2.FILLED)

        cv2.rectangle(self.VideoFrame, workspace_top_left, workspace_bottom_right, (255, 0, 0), 2)
        cv2.rectangle(self.VideoFrame, robot_arm_top_left, robot_arm_bottom_right, (255, 0, 0), 2)

        mask_depth = cv2.bitwise_and(mask_depth, mask)

        masked_rgb = cv2.bitwise_and(img_rgb, img_rgb, mask=mask_depth)
        hsv_img = cv2.cvtColor(masked_rgb, cv2.COLOR_BGR2HSV)

        contours, _ = cv2.findContours(mask_depth, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours = [
            cnt
            for cnt in contours
            if ((cv2.contourArea(cnt) >= self.min_area) and cv2.contourArea(cnt) < self.max_area)
        ]

        self.block_detections.clear()

        for cnt in contours:
            color = self.retrieve_area_color(hsv_img, cnt)
            if color == "unknown":
                continue

            M = cv2.moments(cnt)
            if M["m00"] == 0:
                continue
            center_x = int(M["m10"] / M["m00"])
            center_y = int(M["m01"] / M["m00"])

            area = cv2.contourArea(cnt)
            size = self.get_size_category(area)

            self.block_detections.append(
                {"color": color, "size": size, "position": (center_x, center_y), "contour": cnt}
            )

            label = f"{size} {color}"
            cv2.drawContours(self.VideoFrame, [cnt], -1, (0, 255, 0), 2)
            cv2.circle(self.VideoFrame, (center_x, center_y), 5, (0, 0, 255), -1)
            cv2.putText(
                self.VideoFrame,
                label,
                (center_x - 30, center_y + 40),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 255, 255),
                1,
            )

    def retrieve_area_color(self, hsv_image, contour):
        """Compare the mean HSV value inside the contour with the configured ranges."""
        mask = np.zeros(hsv_image.shape[:2], dtype="uint8")
        cv2.drawContours(mask, [contour], -1, 255, -1)
        mean_hsv = cv2.mean(hsv_image, mask=mask)[:3]
        for color_name, (lower, upper) in self.color_ranges.items():
            lower = np.array(lower, dtype=np.uint8)
            upper = np.array(upper, dtype=np.uint8)
            # Red spans both ends of the OpenCV hue scale.
            if color_name == "red":
                lower_red1 = np.array(self.color_ranges["red"][0], dtype=np.uint8)
                upper_red1 = np.array(self.color_ranges["red"][1], dtype=np.uint8)
                lower_red2 = np.array(self.color_ranges["red_alt"][0], dtype=np.uint8)
                upper_red2 = np.array(self.color_ranges["red_alt"][1], dtype=np.uint8)

                if (all(lower_red1 <= mean_hsv) and all(mean_hsv <= upper_red1)) or (
                    all(lower_red2 <= mean_hsv) and all(mean_hsv <= upper_red2)
                ):
                    print("red")
                    return "red"

            else:
                if all(lower <= mean_hsv) and all(mean_hsv <= upper):
                    print(color_name)
                    return color_name
            return "unknown"

    def get_size_category(self, area):
        if area >= 700:
            return "Large"
        else:
            return "Small"

    def detectBlocksInDepthImage(self):
        pass

    def projectGridInRGBImage(self):
        """Project the board grid using a common camera depth of 1045 mm."""
        modified_image = self.VideoFrame.copy()
        z_c = 1045
        x_points = self.grid_points[0].flatten()
        y_points = self.grid_points[1].flatten()

        for x, y in zip(x_points, y_points):
            world_points = [[x], [y], [0], [1]]
            camera_points = np.matmul(self.extrinsic_matrix, world_points)
            camera_points = camera_points[0:3]
            mouse_points = np.matmul(self.intrinsic_matrix, camera_points) / z_c
            mouse_points = np.matmul(self.homography_matrix, mouse_points)
            x_c, y_c = mouse_points[0], mouse_points[1]
            cv2.circle(modified_image, (int(x_c), int(y_c)), 2, (0, 255, 0), -1)
        self.GridFrame = modified_image

    def drawTagsInRGBImage(self, msg):
        modified_image = self.VideoFrame.copy()
        for detection in msg.detections:
            tag_id = detection.id

            center_x = int(detection.centre.x)
            center_y = int(detection.centre.y)

            cv2.circle(modified_image, (center_x, center_y), 5, (0, 255, 0), -1)

            cv2.putText(
                modified_image,
                f"ID:{tag_id}",
                (center_x + 10, center_y - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.8,
                (0, 0, 255),
                2,
            )

            corners = detection.corners
            corner_points = [(int(corner.x), int(corner.y)) for corner in corners]

            for i in range(len(corner_points)):
                pt1 = corner_points[i]
                pt2 = corner_points[(i + 1) % 4]
                cv2.line(modified_image, pt1, pt2, (255, 0, 0), 2)

        self.TagImageFrame = modified_image

    def recover_homogenous_affine_transformation(self, p, p_prime):
        """Build a 3D transform from two triangles and their normals."""
        Q = p[1:] - p[0]
        Q_prime = p_prime[1:] - p_prime[0]

        R = np.dot(
            np.linalg.inv(np.row_stack((Q, np.cross(*Q)))),
            np.row_stack((Q_prime, np.cross(*Q_prime))),
        )

        t = p_prime[0] - np.dot(p[0], R)

        return np.transpose(np.column_stack((np.row_stack((R, t)), (0, 0, 0, 1))))

    def find_homography_matrix(self):
        """Map four tag centers in detection order to fixed display pixels."""
        corner_points = []
        dest_pts = []
        for i, cur_tag in enumerate(self.tag_detections.detections):
            corner_points.append((int(cur_tag.centre.x), int(cur_tag.centre.y)))

        # The display warp pairs detections by order. The 3D fit below uses tag IDs.
        corner_points = np.array(corner_points).reshape((4, 2))

        dest_pts = np.array([[430, 560], [880, 560], [880, 290], [430, 290]])

        H = cv2.findHomography(corner_points, dest_pts)[0]
        self.homography_matrix = H

    def find_calibration_matrix(self):
        """Estimate the board-to-camera transform from the first three detections."""
        cam_pt = np.zeros((3, 3))
        w_pt = np.zeros((3, 3))
        K = self.intrinsic_matrix
        for i, cur_tag in enumerate(self.tag_detections.detections):
            if i < 3:
                cur_id = cur_tag.id
                cur_camX = int(cur_tag.centre.x)
                cur_camY = int(cur_tag.centre.y)

                uv1 = np.array([[cur_camX], [cur_camY], [1]])
                z = self.DepthFrameRaw[cur_camY][cur_camX]
                # Back-project the tag center with its measured depth in the aligned image.
                normalized_camera_coords = np.linalg.inv(K) @ (uv1 * z)

                w_pt[i, :] = self.give_world_coords(cur_id)
                cam_pt[i, :] = np.transpose(normalized_camera_coords)

        w_pt = np.asarray(w_pt, dtype=np.float32)
        cam_pt = np.asarray(cam_pt, dtype=np.float32)

        T = self.recover_homogenous_affine_transformation(w_pt, cam_pt)
        self.extrinsic_matrix = T
        return T

    def give_world_coords(self, id):
        coords = np.array([[-250, -25, 0], [250, -25, 0], [250, 275, 0], [-250, 275, 0]])
        return coords[id - 1]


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
        self.camera.intrinsic_matrix = np.reshape(data.k, (3, 3))
        pass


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
    """Process RGB-D frames and send the four display views to Qt."""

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
                # Annotate camera pixels before applying the display warp.
                self.camera.blockDetector()
                rgb_frame = self.camera.convertQtVideoFrame()
                depth_frame = self.camera.convertQtDepthFrame()
                tag_frame = self.camera.convertQtTagImageFrame()
                self.camera.projectGridInRGBImage()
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
