#!/usr/bin/env python3
"""Explicit legacy image capture, disabled until requested by the operator."""
import time

import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from qbo_vision_py.private_storage import capture_directory, write_exclusive


class FaceCaptureNode(Node):
    def __init__(self):
        super().__init__('qbo_face_capture')
        self.declare_parameter('name', 'unknown')
        self.declare_parameter('path_faces_learn', '')
        self.declare_parameter('capture_interval', 2.0)
        self.declare_parameter('capture_enabled', False)
        self.name = self.get_parameter('name').value
        self.path_faces_learn = self.get_parameter('path_faces_learn').value
        self.capture_interval = self.get_parameter('capture_interval').value
        self.last_capture_time = 0.0
        self.subscription = None
        if not self.get_parameter('capture_enabled').value:
            self.get_logger().info("Private capture disabled; explicit startup activation required")
            return
        try:
            self.save_dir = capture_directory(self.path_faces_learn, self.name)
        except (ValueError, OSError):
            self.get_logger().error("Private capture storage or identity invalid")
            return
        self.bridge = CvBridge()
        self.subscription = self.create_subscription(
            Image, '/camera_left/image_raw', self.image_callback, 10)
        self.get_logger().info("Explicit private capture enabled")

    def image_callback(self, msg):
        current_time = time.monotonic()
        if current_time - self.last_capture_time < self.capture_interval:
            return
        self.last_capture_time = current_time
        written = []
        try:
            self.save_dir = capture_directory(self.path_faces_learn, self.name)
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='mono8')
            face_resized = cv2.resize(cv_image, (140, 140))
            face_equalized = cv2.equalizeHist(face_resized)
            face_blurred = cv2.GaussianBlur(face_equalized, (3, 3), 0)
            images = (face_blurred, cv2.flip(face_blurred, 1),
                      cv2.convertScaleAbs(face_blurred, alpha=1.1, beta=15))
            stamp = time.time_ns()
            for suffix, image in zip(('', '_flip', '_bright'), images):
                ok, encoded = cv2.imencode('.jpg', image)
                if not ok:
                    raise ValueError("Image encoding failed")
                target = self.save_dir / f"face_{stamp}{suffix}.jpg"
                write_exclusive(target, encoded.tobytes())
                written.append(target)
            self.get_logger().info("Private image capture completed")
        except Exception:
            # Never log a private path or identity.
            self.get_logger().error("Private capture failed; capture stopped")
            for target in written:
                try:
                    target.unlink()
                except OSError:
                    pass
            if self.subscription is not None:
                self.destroy_subscription(self.subscription)
                self.subscription = None


def main(args=None):
    rclpy.init(args=args)
    node = FaceCaptureNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
