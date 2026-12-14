#!/usr/bin/env python3
"""Lightweight camera preview for viewing only.

Opens the ELP stereo camera in its smallest MJPG mode (640x240, side by side),
keeps the left lens (320x240), and publishes it as a compressed JPEG at a low
rate on /camera/preview/compressed. Nothing on the robot uses this image; it is
just so you can see where the robot is from the desktop.

Only one program can open the camera at a time, so stop this node (bringup
with use_camera:=false) before running stereo_camera_node.
"""

import threading
import time

import cv2
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage


class CameraPreviewNode(Node):
    def __init__(self):
        super().__init__('camera_preview')

        self.declare_parameter('video_device', '/dev/video0')
        self.declare_parameter('width', 640)          # full side-by-side width
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 10.0)           # publish rate
        self.declare_parameter('jpeg_quality', 70)
        self.declare_parameter('frame_id', 'camera_link')

        self.device = self.get_parameter('video_device').value
        self.width = self.get_parameter('width').value
        self.height = self.get_parameter('height').value
        self.period = 1.0 / float(self.get_parameter('fps').value)
        self.quality = int(self.get_parameter('jpeg_quality').value)
        self.frame_id = self.get_parameter('frame_id').value

        self.pub = self.create_publisher(
            CompressedImage, 'camera/preview/compressed', 1)

        self.cap = cv2.VideoCapture(self.device, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise RuntimeError(f'Could not open camera {self.device}')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.get_logger().info(
            f'Camera preview on {self.device}: {w}x{h} side by side, '
            f'publishing left lens at {1.0 / self.period:.0f} Hz')

        self.running = True
        self.thread = threading.Thread(target=self.capture_loop, daemon=True)
        self.thread.start()

    def capture_loop(self):
        last_pub = 0.0
        while self.running and rclpy.ok():
            # grab() pulls every frame off the camera so the image never goes
            # stale, but only frames we publish get decoded by retrieve().
            if not self.cap.grab():
                self.get_logger().warn('Camera frame grab failed', throttle_duration_sec=5.0)
                time.sleep(0.1)
                continue

            now = time.monotonic()
            if now - last_pub < self.period:
                continue
            last_pub = now

            ok, frame = self.cap.retrieve()
            if not ok:
                continue

            left = frame[:, : frame.shape[1] // 2]
            ok, jpeg = cv2.imencode('.jpg', left, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
            if not ok:
                continue

            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.format = 'jpeg'
            msg.data = jpeg.tobytes()
            self.pub.publish(msg)

    def stop(self):
        self.running = False
        self.thread.join(timeout=1.0)
        self.cap.release()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraPreviewNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        if node is None:
            rclpy.logging.get_logger('camera_preview').error(str(e))
    finally:
        if node is not None:
            node.stop()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()