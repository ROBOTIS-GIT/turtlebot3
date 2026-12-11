#!/usr/bin/env python3

import threading

import cv2
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


def load_camera_info(path, width, height, frame_id):
    """Load a camera_calibration / camera_info_manager YAML. Blank info if no file."""
    info = CameraInfo()
    info.width = width
    info.height = height
    info.header.frame_id = frame_id
    if not path:
        return info
    with open(path, "r") as f:
        calib = yaml.safe_load(f)
    info.width = calib["image_width"]
    info.height = calib["image_height"]
    info.distortion_model = calib.get("distortion_model", "plumb_bob")
    info.d = [float(x) for x in calib["distortion_coefficients"]["data"]]
    info.k = [float(x) for x in calib["camera_matrix"]["data"]]
    info.r = [float(x) for x in calib["rectification_matrix"]["data"]]
    info.p = [float(x) for x in calib["projection_matrix"]["data"]]
    return info


class StereoCameraNode(Node):
    def __init__(self):
        super().__init__("stereo_camera_node")

        self.declare_parameter("video_device", "/dev/video0")
        self.declare_parameter("width", 1280)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 30)
        self.declare_parameter("use_mjpg", True)
        self.declare_parameter("left_frame_id", "stereo_left_optical")
        self.declare_parameter("right_frame_id", "stereo_right_optical")
        self.declare_parameter("left_info_file", "")
        self.declare_parameter("right_info_file", "")
        self.declare_parameter("swap_lr", False)

        device = self.get_parameter("video_device").value
        width = self.get_parameter("width").value
        height = self.get_parameter("height").value
        fps = self.get_parameter("fps").value
        use_mjpg = self.get_parameter("use_mjpg").value
        self.left_frame = self.get_parameter("left_frame_id").value
        self.right_frame = self.get_parameter("right_frame_id").value
        self.swap_lr = self.get_parameter("swap_lr").value

        # --- open the camera ---
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open {device}")
        if use_mjpg:
            self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # keep latency low

        actual_w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = self.cap.get(cv2.CAP_PROP_FPS)
        self.get_logger().info(
            f"Opened {device}: {actual_w}x{actual_h} @ {actual_fps:.0f} fps "
            f"({'MJPG' if use_mjpg else 'YUYV'}) -> two {actual_w // 2}x{actual_h} images"
        )
        self.half_w = actual_w // 2

        # --- camera info ---
        self.left_info = load_camera_info(
            self.get_parameter("left_info_file").value, self.half_w, actual_h, self.left_frame)
        self.right_info = load_camera_info(
            self.get_parameter("right_info_file").value, self.half_w, actual_h, self.right_frame)

        # --- publishers ---
        qos = QoSProfile(depth=5,
                         reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.left_img_pub = self.create_publisher(Image, "stereo/left/image_raw", qos)
        self.right_img_pub = self.create_publisher(Image, "stereo/right/image_raw", qos)
        self.left_info_pub = self.create_publisher(CameraInfo, "stereo/left/camera_info", qos)
        self.right_info_pub = self.create_publisher(CameraInfo, "stereo/right/camera_info", qos)

        self.bridge = CvBridge()

        # --- capture thread (replaces the 1/fps timer) ---
        self.running = True
        self.capture_thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.capture_thread.start()

    def capture_loop(self):
        """Block on the camera and publish every frame as soon as it arrives."""
        while self.running and rclpy.ok():
            ok, frame = self.cap.read()
            if not ok:
                self.get_logger().warn("Frame grab failed", throttle_duration_sec=2.0)
                continue
            try:
                self.publish_frame(frame)
            except Exception:
                if not rclpy.ok():
                    break      # ROS is shutting down - exit quietly
                raise

    def publish_frame(self, frame):
        stamp = self.get_clock().now().to_msg()
        left = frame[:, : self.half_w]
        right = frame[:, self.half_w :]
        if self.swap_lr:
            left, right = right, left

        left_msg = self.bridge.cv2_to_imgmsg(left, encoding="bgr8")
        right_msg = self.bridge.cv2_to_imgmsg(right, encoding="bgr8")
        left_msg.header.stamp = right_msg.header.stamp = stamp
        left_msg.header.frame_id = self.left_frame
        right_msg.header.frame_id = self.right_frame

        self.left_info.header.stamp = stamp
        self.right_info.header.stamp = stamp

        self.left_img_pub.publish(left_msg)
        self.right_img_pub.publish(right_msg)
        self.left_info_pub.publish(self.left_info)
        self.right_info_pub.publish(self.right_info)

    def destroy_node(self):
        self.running = False
        if self.capture_thread.is_alive():
            self.capture_thread.join(timeout=1.0)
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = StereoCameraNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()