#!/usr/bin/env python3
"""Measure camera freshness locally (no image content read, saved or published)."""

import argparse
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Image


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topic", default="/camera_left/image_raw")
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()
    if not 0 < args.seconds <= 120:
        parser.error("--seconds must be in (0, 120]")
    rclpy.init()
    node = Node("qbo_camera_stamp_probe")
    ages, stamps, arrivals = [], [], []
    invalid = 0

    def on_image(msg):
        nonlocal invalid
        now = node.get_clock().now().nanoseconds
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        arrivals.append(time.monotonic())
        stamps.append(stamp)
        ages.append((now - stamp) / 1e6)
        invalid += int(stamp <= 0 or not msg.header.frame_id
                       or not 0 <= msg.header.stamp.nanosec < 10**9)

    try:
        # Keep only latest data, compatible with reliable and sensor publishers.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        sub = node.create_subscription(Image, args.topic, on_image, qos)
        deadline = time.monotonic() + 10
        while not arrivals and time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if not arrivals:
            print("FAIL: no images received")
            return 1
        deadline = arrivals[0] + args.seconds
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        old = sum(a > 350 for a in ages)
        future = sum(a < -50 for a in ages)
        duplicates = sum(a == b for a, b in zip(stamps, stamps[1:]))
        backwards = sum(b < a for a, b in zip(stamps, stamps[1:]))
        gaps = [(b - a) * 1000 for a, b in zip(arrivals, arrivals[1:])]
        tail_gap = max(0.0, deadline - arrivals[-1]) * 1000
        print(f"Images: {len(ages)}")
        print(f"Age ms min/median/max: {min(ages):.3f} / "
              f"{statistics.median(ages):.3f} / {max(ages):.3f}")
        print(f"Old (>350 ms): {old}; future (<-50 ms): {future}; "
              f"duplicate: {duplicates}; backwards: {backwards}; invalid: {invalid}")
        if gaps:
            print(f"Observed FPS: {(len(arrivals)-1)/(arrivals[-1]-arrivals[0]):.2f}")
            print(f"Arrival gap ms median/max: {statistics.median(gaps):.3f} / {max(gaps):.3f}")
        max_gap = max([tail_gap] + gaps)
        print(f"Maximum gap including final silence ms: {max_gap:.3f}")
        passed = (rclpy.ok() and len(ages) >= 2 and max_gap < 500
                  and not any((old, future, duplicates, backwards, invalid)))
        print("PASS camera freshness" if passed else "FAIL camera freshness")
        node.destroy_subscription(sub)
        return 0 if passed else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
