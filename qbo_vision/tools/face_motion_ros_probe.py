#!/usr/bin/env python3
"""Read only live observations; print aggregate statistics, not facial data."""
import argparse
import collections
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from qbo_msgs.msg import FaceObservation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=15)
    expectations = parser.add_mutually_exclusive_group()
    expectations.add_argument("--expect-stable", action="store_true",
                        help="Start upon TRACKING and require one uninterrupted track")
    expectations.add_argument("--expect-empty", action="store_true",
                              help="Require SEARCH only, with live source images")
    expectations.add_argument("--expect-tracks", type=int,
                              help="Require exact number of observed sessions and SEARCH between them")
    parser.add_argument("--require-multiple", action="store_true",
                        help="Require at least one observation with multiple face detections")
    args = parser.parse_args()
    if args.expect_tracks is not None and args.expect_tracks < 2:
        parser.error("--expect-tracks must be >= 2")
    if not 0 < args.seconds <= 120:
        parser.error("--seconds must be between 0 and 120")
    rclpy.init()
    node = Node("qbo_face_motion_probe")
    states = collections.Counter()
    ids = set()
    errors = collections.Counter()
    steps, dts, ages = [], [], []
    previous = None
    last_stamp = 0
    start = None
    last_active_id = 0
    retired = set()
    detector_frames = 0
    multi_frames = 0
    direct_switches = 0
    search_between = False
    sessions_without_search = 0

    def callback(msg):
        nonlocal start, previous, last_stamp, last_active_id, detector_frames, multi_frames, direct_switches
        nonlocal search_between, sessions_without_search
        tracked = msg.tracking_state == 3
        if start is None:
            if args.expect_stable and not tracked:
                return
            start = time.monotonic()
        states[msg.tracking_state] += 1
        if msg.faces_detected > 1:
            multi_frames += 1
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if stamp:
            if stamp <= last_stamp:
                errors["non_monotonic"] += 1
            if previous is not None and tracked and previous[0] == msg.track_id:
                dts.append((stamp-last_stamp)/1e9)
            last_stamp = stamp
            ages.append((node.get_clock().now().nanoseconds-stamp)/1e6)
        elif msg.tracking_state != 0:
            errors["missing_stamp"] += 1
        else:
            last_stamp = 0
        if not tracked:
            if msg.tracking_state == 1 and ids:
                search_between = True
            if msg.track_id or msg.face_id or any((msg.x, msg.y, msg.width,
                    msg.height, msg.center_x, msg.center_y, msg.distance)):
                errors["geometry_without_track"] += 1
            if last_active_id:
                retired.add(last_active_id)
            last_active_id = 0
            previous = None
            return
        if not stamp or not msg.header.frame_id or not msg.face_id or not msg.track_id:
            errors["invalid_tracking_header_or_id"] += 1
        if msg.track_id in retired:
            errors["retired_track_reused"] += 1
        if last_active_id and last_active_id != msg.track_id:
            retired.add(last_active_id)
            direct_switches += 1
        if msg.track_id not in ids:
            if ids and not search_between:
                sessions_without_search += 1
            search_between = False
        last_active_id = msg.track_id
        ids.add(msg.track_id)
        if not (all(math.isfinite(v) for v in (msg.x, msg.y, msg.width, msg.height,
                msg.center_x, msg.center_y, msg.distance)) and msg.width > 0
                and msg.height > 0 and msg.distance > 0 and msg.x >= 0 and msg.y >= 0
                and msg.x + msg.width <= msg.image_width + 0.001
                and msg.y + msg.height <= msg.image_height + 0.001
                and abs(msg.center_x - msg.x - msg.width/2) < 0.001
                and abs(msg.center_y - msg.y - msg.height/2) < 0.001):
            errors["invalid_geometry"] += 1
        if msg.detector_score > 0:
            detector_frames += 1
        elif any(msg.landmarks):
            errors["landmarks_without_detector"] += 1
        if previous is not None and previous[0] == msg.track_id:
            steps.append(math.hypot(msg.center_x-previous[1], msg.center_y-previous[2]))
        previous = (msg.track_id, msg.center_x, msg.center_y)

    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        sub = node.create_subscription(
            FaceObservation, "/qbo_face_tracking/face_observation", callback, qos)
        deadline = time.monotonic()+15
        while start is None and time.monotonic()<deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
        if start is None:
            print("FAIL: no tracking observations in start window")
            return 1
        while time.monotonic()<start+args.seconds and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
        print("States:", dict(sorted(states.items())))
        print("Distinct track IDs:", len(ids))
        print("Frames with detector metadata:", detector_frames)
        print("Frames with multiple detections:", multi_frames)
        print("Direct track switches observed:", direct_switches)
        print("Sessions without observed SEARCH:", sessions_without_search)
        if ages:
            print(f"Observation age ms median/max: {statistics.median(ages):.3f} / {max(ages):.3f}")
        if dts:
            print(f"Track source interval ms median/max: {1000*statistics.median(dts):.3f} / {1000*max(dts):.3f}")
        if steps:
            print(f"Center step px median/max: {statistics.median(steps):.3f} / {max(steps):.3f}")
        print("Contract errors:", dict(errors))
        passed = rclpy.ok() and not errors and sum(states.values()) >= 2
        if args.expect_stable:
            passed = passed and len(ids) == 1 and states[3] == sum(states.values()) and states[3] >= 2
        if args.expect_empty:
            passed = (passed and states[1] == sum(states.values()) and len(ages) >= 2
                      and min(ages) >= -50 and max(ages) <= 350)
        if args.expect_tracks is not None:
            passed = (passed and len(ids) == args.expect_tracks and states[1] > 0
                      and direct_switches == 0 and sessions_without_search == 0)
        if args.require_multiple:
            passed = passed and multi_frames > 0
        print("PASS face motion observations" if passed else "FAIL face motion observations")
        node.destroy_subscription(sub)
        return 0 if passed else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
