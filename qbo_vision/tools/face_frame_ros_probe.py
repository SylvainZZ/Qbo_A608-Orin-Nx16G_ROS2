#!/usr/bin/env python3
"""Phase 2A.1: isolated synthetic ROS probe; no real images or actuation."""
import time

import rclpy
from builtin_interfaces.msg import Time
from qbo_msgs.msg import FaceObservation
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import SetBool

PREFIX = "/vision_audit"


def main():
    rclpy.init()
    node = rclpy.create_node("face_frame_ros_probe")
    observations = []
    sub = node.create_subscription(
        FaceObservation, PREFIX + "/face_observation", observations.append, 10
    )
    images = node.create_publisher(Image, PREFIX + "/image_raw", 1)
    infos = node.create_publisher(CameraInfo, PREFIX + "/camera_info", 1)
    enable = node.create_client(SetBool, "/qbo_face_tracker/enable")
    frame = "vision_audit_camera"
    count = 0

    def wait(predicate, label, timeout=5.0, tick=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if tick:
                tick()
            rclpy.spin_once(node, timeout_sec=0.02)
            if predicate():
                return
        raise RuntimeError(label)

    def set_enabled(value):
        future = enable.call_async(SetBool.Request(data=value))
        wait(future.done, "enable service timeout")
        if not future.result().success:
            raise RuntimeError(future.result().message)

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def stamp_at(offset=0):
        value = node.get_clock().now().nanoseconds + offset
        return Time(sec=value // 1_000_000_000, nanosec=value % 1_000_000_000)

    def info():
        msg = CameraInfo()
        msg.header.stamp = stamp_at()
        msg.header.frame_id = frame
        msg.width, msg.height = 640, 480
        msg.k = [462.0, 0.0, 320.0, 0.0, 462.0, 240.0, 0.0, 0.0, 1.0]
        infos.publish(msg)

    def image(stamp, malformed=False):
        msg = Image()
        msg.header.stamp = stamp
        msg.header.frame_id = frame
        msg.height, msg.width = 480, 640
        msg.encoding = "bgr8"
        msg.step = 640 * 3
        msg.data = bytes(1 if malformed else msg.height * msg.step)
        images.publish(msg)

    def empty(obs):
        return (
            obs.tracking_state == 0 and ns(obs.header.stamp) == 0
            and not obs.header.frame_id and obs.face_id == 0 and obs.track_id == 0
            and obs.center_x == 0 and obs.center_y == 0 and obs.distance == 0
            and obs.width == 0 and obs.height == 0 and obs.quality == 0
            and obs.faces_detected == 0 and not any(obs.landmarks)
        )

    def passed(label):
        nonlocal count
        count += 1
        print("PASS", label, flush=True)

    def fresh_frame():
        # Retry while discovery/warmup settles. Match the actual sent stamp.
        sent = set()
        next_send = 0.0

        def send():
            nonlocal next_send
            if time.monotonic() >= next_send:
                info()
                stamp = stamp_at()
                sent.add(ns(stamp))
                image(stamp)
                next_send = time.monotonic() + 0.12

        start = len(observations)
        wait(lambda: any(
            ns(o.header.stamp) in sent and o.header.frame_id == frame
            and o.tracking_state == 1 and o.face_id == 0 and o.track_id == 0
            and o.center_x == 0 and o.distance == 0 and o.quality == 0
            and not any(o.landmarks)
            for o in observations[start:]
        ), "fresh blank image must yield a stamped SEARCH observation", timeout=10, tick=send)
        return next(o.header.stamp for o in reversed(observations[start:])
                    if ns(o.header.stamp) in sent and o.tracking_state == 1)

    def reject_frame(stamp, label, malformed=False):
        start = len(observations)
        image(stamp, malformed)
        wait(lambda: any(empty(o) for o in observations[start:]), label, timeout=0.45)
        passed(label)
        fresh_frame()

    try:
        if not enable.wait_for_service(timeout_sec=5):
            raise RuntimeError("tracker enable service unavailable")
        set_enabled(False)
        set_enabled(True)
        # Humble exposes publisher discovery on Node, not Subscription.
        wait(lambda: node.count_subscribers(PREFIX + "/image_raw") > 0
             and node.count_subscribers(PREFIX + "/camera_info") > 0
             and node.count_publishers(PREFIX + "/face_observation") > 0,
             "isolated ROS graph not ready")
        previous_stamp = fresh_frame()
        passed("source stamp, frame_id and empty SEARCH geometry")
        reject_frame(previous_stamp, "duplicate frame rejected")
        reject_frame(stamp_at(-2_000_000_000), "old frame rejected")
        reject_frame(stamp_at(2_000_000_000), "future frame rejected")
        reject_frame(Time(), "zero stamp rejected")
        reject_frame(stamp_at(), "malformed image rejected", malformed=True)
        start = len(observations)
        wait(lambda: any(empty(o) for o in observations[start:]), "stream timeout", timeout=2)
        passed("stream timeout invalidation")
        fresh_frame()
        passed("fresh stream recovers")
        start = len(observations)
        set_enabled(False)
        wait(lambda: any(empty(o) for o in observations[start:]), "explicit disable not published")
        passed("explicit DISABLED observation")
        wait(lambda: node.count_subscribers(PREFIX + "/image_raw") == 0,
             "subscription retained while disabled")
        passed("camera subscription released")
        set_enabled(True)
        fresh_frame()
        passed("explicit re-enable resumes SEARCH")
        print(f"PASS phase 2A.1: {count} ROS checks")
    finally:
        try:
            if enable.service_is_ready():
                set_enabled(False)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
