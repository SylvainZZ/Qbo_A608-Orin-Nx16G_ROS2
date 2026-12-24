#!/usr/bin/env python3
"""Measure only aggregate SFace extraction diagnostics; never subscribe to live images."""
import argparse
import copy
import math
import os
import time



ROOT = "/recognition_audit/"
COUNTERS = (
    "Pairs accepted", "Extraction eligible", "Audit rate skips", "Inference attempts",
    "Inference errors", "Invalid crops", "Invalid embeddings", "Stale extractions",
    "Usable embeddings", "Timing valid extractions", "KCF only",
)
STAGES = ("Convert", "Align", "Feature", "Total", "Source age")
SYNTHETIC_PAIRS = 30
SYNTHETIC_PERIOD_S = 0.300
SYNTHETIC_COUNTERS = (
    "Images received", "Images rejected", "Observations received", "Observations rejected",
    "Pairs rejected", "Input resets", "Input timeouts",
)


def run_synthetic(send_pair, spin, clock=time.monotonic):
    """Pace relative to the actual start, never catch up by emitting a burst."""
    starts = []
    for index in range(SYNTHETIC_PAIRS):
        if index:
            remaining = starts[-1] + SYNTHETIC_PERIOD_S - clock()
            if remaining > 0:
                spin(remaining)
        starts.append(clock())
        send_pair()
    return [b-a for a, b in zip(starts, starts[1:])]


def synthetic_checks(delta, latest, gaps):
    """Distinguish a broken input stream from a valid extraction measurement."""
    return {
        "Synthetic cadence within input and rate limits": len(gaps) == SYNTHETIC_PAIRS-1
            and all(math.isfinite(g) and .200 <= g < .500 for g in gaps),
        "All synthetic pairs delivered and processed": delta["Images received"] ==
            delta["Observations received"] == delta["Pairs accepted"] ==
            delta["Extraction eligible"] == delta["Inference attempts"] == SYNTHETIC_PAIRS
            and delta["Images rejected"] == delta["Observations rejected"] ==
            delta["Audit rate skips"] == 0
            and delta["Pairs rejected"] == delta["Stale extractions"]
            and int(latest["Timing window samples"]) == SYNTHETIC_PAIRS-3,
        "Only final silence invalidates and clears buffers": delta["Input timeouts"] ==
            delta["Input resets"] == 1
            and latest["Buffered images"] == "0" and latest["Pending observation"] == "No",
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live", action="store_true", help="Passive diagnostics only")
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 15 <= args.seconds <= 120:
        parser.error("--seconds must be between 15 and 120")
    if os.environ.get("ROS_DOMAIN_ID") != "79" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        raise RuntimeError("Use isolated domain 79 and ROS_LOCALHOST_ONLY=1")
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from qbo_msgs.msg import EnrollmentProgress, FaceObservation, FaceRecognitionResult
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node("sface_extraction_probe")
    latest = {}
    forbidden = [0]

    def diagnostic(msg):
        for status in msg.status:
            if status.name == "qbo_face_recognition: Face Recognition Status":
                latest.clear()
                latest.update({item.key: item.value for item in status.values})

    def output(_):
        forbidden[0] += 1  # Never read, print, or retain an identity or enrollment message.

    diag = node.create_subscription(DiagnosticArray, ROOT+"diagnostics", diagnostic, 10)
    result = node.create_subscription(FaceRecognitionResult, ROOT+"result", output, 10)
    progress = node.create_subscription(EnrollmentProgress, ROOT+"enrollment_progress", output, 10)
    images = faces = None
    if not args.live:
        images = node.create_publisher(
            Image, ROOT+"image_raw", QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT))
        faces = node.create_publisher(FaceObservation, ROOT+"face_observation", 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)

    def wait(predicate, label, timeout=10):
        end = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= end:
                raise RuntimeError(label)
            spin(0.05)

    # Artificial RGB gradient, not a photograph or a synthetic identity.
    pattern = bytes(range(256)) * 900
    def prepare_pair():
        image = Image()
        image.header.frame_id = "synthetic_camera"
        image.width, image.height, image.step = 320, 240, 960
        image.encoding = "rgb8"
        image.data = pattern
        face = FaceObservation()
        face.header = copy.deepcopy(image.header)
        face.face_id, face.track_id, face.tracking_state = 1, 1, 3
        face.x, face.y, face.width, face.height = 100.0, 50.0, 100.0, 120.0
        face.center_x, face.center_y = 150.0, 110.0
        face.face_size, face.distance = 120.0, 1.0
        face.image_width, face.image_height, face.faces_detected = 320, 240, 1
        face.detector_score = face.quality = .9
        face.landmarks = [125.0, 85.0, 175.0, 85.0, 150.0, 110.0,
                          130.0, 140.0, 170.0, 140.0]
        return image, face

    try:
        wait(lambda: bool(latest) and node.count_publishers(ROOT+"result") == 1
             and node.count_publishers(ROOT+"enrollment_progress") == 1,
             "Recognition diagnostic/output endpoints unavailable")
        if latest.get("Input audit only") != "No" or latest.get("Embedding audit only") != "Yes":
            raise RuntimeError("Start recognition in embedding audit mode")
        if latest.get("SFace model loaded") != "Yes":
            raise RuntimeError("SFace model failed to load")
        if not args.live:
            wait(lambda: images.get_subscription_count() == 1 and
                 faces.get_subscription_count() == 1, "Synthetic inputs not connected")
            if any(node.count_publishers(ROOT+t) != 1 for t in ("image_raw","face_observation")):
                raise RuntimeError("Unexpected synthetic topic publisher")
        else:
            wait(lambda: node.count_publishers("/camera_left/image_raw") == 1 and
                 node.count_publishers("/qbo_face_tracking/face_observation") == 1,
                 "Live camera/tracker inputs unavailable")
        keys = COUNTERS if args.live else COUNTERS + SYNTHETIC_COUNTERS
        before = {key: int(latest[key]) for key in keys}
        if not args.live and any(before.values()):
            raise RuntimeError("Restart recognition for a fresh synthetic report")
        if args.live:
            print(f"Live passive measurement for {args.seconds:g} s; no image subscription", flush=True)
            spin(args.seconds)
        else:
            # Construct the expensive Python image payload once; stamp immediately
            # before publish so construction overhead does not age the input.
            image, face = prepare_pair()

            def send_pair():
                stamp = node.get_clock().now().to_msg()
                image.header.stamp = stamp
                face.header.stamp = copy.deepcopy(stamp)
                images.publish(image)
                faces.publish(face)

            print("Synthetic extraction: 30 pairs at 300 ms, approximately 9 seconds", flush=True)
            gaps = run_synthetic(send_pair, spin)
            print(f"Publisher gap min/max ms: {1000*min(gaps):.3f} / {1000*max(gaps):.3f}")
        spin(2.0)  # receive final diagnostics; live measurements include this tail
        delta = {key: int(latest[key])-before[key] for key in keys}
        for key, value in delta.items():
            print(f"{key}: {value}")
        for key in ("Model load ms", "First valid extraction ms", "Timing warmup", "Timing window samples"):
            print(f"{key}: {latest[key]}")
        print("Timing stage | mean | median | p95 | max (ms; rolling node window)")
        valid_stats = True
        for stage in STAGES:
            vals = [float(latest[f"{stage} {kind} ms"]) for kind in ("mean","median","p95","max")]
            valid_stats &= all(math.isfinite(v) for v in vals)
            valid_stats &= vals[1] <= vals[2]+.001 <= vals[3]+.002
            if stage != "Source age":
                valid_stats &= all(v >= 0 for v in vals)
            print(f"{stage:11} | " + " | ".join(f"{v:.3f}" for v in vals))
        checks = {
            "SFace loaded in embedding-only mode": latest["SFace model loaded"] == "Yes"
                and latest["Embedding audit only"] == "Yes",
            "At least 20 usable extractions": delta["Usable embeddings"] >= 20,
            "No conversion, crop or feature error": delta["Inference errors"] == 0
                and delta["Invalid crops"] == 0 and delta["Invalid embeddings"] == 0,
            "All audit eligible inputs accounted for": delta["Extraction eligible"] ==
                delta["Inference attempts"] + delta["Audit rate skips"],
            "All attempts accounted for": delta["Inference attempts"] ==
                delta["Inference errors"] + delta["Timing valid extractions"],
            "Freshness respected": delta["Timing valid extractions"] ==
                delta["Stale extractions"] + delta["Usable embeddings"],
            "Bounded warm timing window": 17 <= int(latest["Timing window samples"]) <= 512,
            "Finite ordered statistics": valid_stats,
            "No identity or enrollment messages": forbidden[0] == 0,
        }
        if not args.live:
            checks.update(synthetic_checks(delta, latest, gaps))
        for label, passed in checks.items():
            print(("PASS " if passed else "FAIL ") + label)
        print(f"Phase 3B.2: {sum(checks.values())}/{len(checks)} checks")
        return 0 if all(checks.values()) else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
