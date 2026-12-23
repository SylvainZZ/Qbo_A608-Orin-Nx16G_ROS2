#!/usr/bin/env python3
"""Exercise only the exact recognition input contract with synthetic messages."""
import copy
import os
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from qbo_msgs.msg import FaceObservation, FaceRecognitionResult
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


def main():
    if os.environ.get("ROS_DOMAIN_ID") != "79" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Use isolated domain 79 and ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    node = rclpy.create_node("recognition_input_probe")
    root = "/recognition_audit/"
    images = node.create_publisher(
        Image, root + "image_raw", QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT))
    faces = node.create_publisher(FaceObservation, root + "face_observation", 10)
    latest = {}
    results = []

    def diagnostic(msg):
        for status in msg.status:
            if status.name == "qbo_face_recognition: Face Recognition Status":
                latest.update({item.key: item.value for item in status.values})

    diag = node.create_subscription(DiagnosticArray, root + "diagnostics", diagnostic, 10)
    result = node.create_subscription(FaceRecognitionResult, root + "result",
                                      lambda _: results.append(True), 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def wait(predicate, label, timeout=8):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError(label)
            spin(0.05)

    def sample(track=1):
        image = Image()
        image.header.stamp = node.get_clock().now().to_msg()
        image.header.frame_id = "synthetic_camera"
        image.width, image.height, image.step = 320, 240, 960
        image.encoding = "rgb8"
        image.data = bytes(image.step * image.height)
        face = FaceObservation()
        face.header = copy.deepcopy(image.header)
        face.face_id, face.track_id, face.tracking_state = 1, track, 3
        face.x, face.y, face.width, face.height = 100.0, 50.0, 100.0, 120.0
        face.center_x, face.center_y = 150.0, 110.0
        face.face_size, face.distance = 120.0, 1.0
        face.image_width, face.image_height, face.faces_detected = 320, 240, 1
        face.detector_score = face.quality = 0.9
        face.landmarks = [125.0, 85.0, 175.0, 85.0, 150.0, 110.0,
                          130.0, 140.0, 170.0, 140.0]
        return image, face

    def send_pair(image, face, face_first=False):
        first, second = ((faces, face), (images, image)) if face_first else (
            (images, image), (faces, face))
        first[0].publish(first[1])
        spin(0.06)
        second[0].publish(second[1])
        spin(0.06)

    try:
        wait(lambda: images.get_subscription_count() == 1 and
             faces.get_subscription_count() == 1 and
             node.count_publishers(root + "result") == 1 and bool(latest),
             "Isolated recognition graph not ready")
        if latest.get("Input audit only") != "Yes" or latest.get("Inference attempts") != "0":
            raise RuntimeError("Recognition must be in input audit mode")
        for topic in ("image_raw", "face_observation"):
            if node.count_publishers(root + topic) != 1:
                raise RuntimeError("Unexpected external publisher")
        before = dict(latest)
        send_pair(*sample())
        send_pair(*sample(), face_first=True)
        image, _ = sample()
        images.publish(image)
        spin(0.06)
        _, face = sample()
        faces.publish(face)  # intentionally different stamp, never pair
        spin(0.06)
        image, face = sample()
        face.detector_score = face.quality = 0.0
        face.landmarks = [0.0] * 10
        send_pair(image, face)
        image, face = sample()
        face.header.frame_id = "wrong_camera"
        image.header.frame_id = "synthetic_camera"
        send_pair(image, face)
        image, face = sample()
        face.landmarks = [0.0] * 10
        send_pair(image, face)
        image, face = sample(2)
        send_pair(image, face)
        send_pair(image, face)  # duplicate
        stop = FaceObservation()
        stop.tracking_state = 0
        faces.publish(stop)
        spin(0.08)
        send_pair(*sample(3))
        spin(0.8)
        delta = lambda key: int(latest[key]) - int(before[key])
        wait(lambda: delta("Input timeouts") >= 1, "Timeout diagnostic not received")
        checks = {
            "Exact pairs, both arrival orders": delta("Pairs accepted") == 4,
            "KCF skipped": delta("KCF only") == 1,
            "Mismatched frame pair rejected": delta("Pairs rejected") >= 1,
            "Invalid and duplicate observations rejected": delta("Observations rejected") >= 2,
            "Duplicate image rejected": delta("Images rejected") >= 1,
            "Unmatched pending observation replaced": delta("Pending replaced") >= 1,
            "Explicit invalidation": delta("Idle observations") >= 1,
            "Track resets": delta("Input resets") >= 2,
            "Silence clears buffer": latest["Pending observation"] == "No" and
            int(latest["Buffered images"]) == 0,
            "No inference or identity result": latest["Inference attempts"] == "0" and not results,
        }
        for label, passed in checks.items():
            print(("PASS " if passed else "FAIL ") + label)
        for key in ("Pairs accepted", "Pairs rejected", "Observations rejected", "Images rejected",
                    "KCF only", "Input resets", "Input timeouts", "Inference attempts"):
            print(f"{key}: {delta(key)}")
        print(f"Phase 3B.1: {sum(checks.values())}/{len(checks)} ROS checks")
        return 0 if all(checks.values()) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
