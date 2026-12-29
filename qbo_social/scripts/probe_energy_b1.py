#!/usr/bin/env python3
"""B1 passive robot probe using the same pure observation model as the future SBE."""
import argparse
from datetime import datetime, timezone
import json
from math import isfinite
from pathlib import Path
import sys
import time

# Read the exact checked-out implementation without rebuilding ROS packages.
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_social.energy_observations import EnergyObservations

TOPICS = ("/qbo_social/intent_raw", "/qbo_social/intent")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--json", action="store_true", help="Print complete normalized snapshot")
    args = parser.parse_args()
    if not isfinite(args.seconds) or not 10 <= args.seconds <= 600:
        parser.error("--seconds must be between 10 and 600")

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray

    rclpy.init()
    node = rclpy.create_node("qbo_energy_b1_probe")
    observations = EnergyObservations()
    failures = []

    def callback(msg):
        observations.ingest(msg, time.monotonic(), node.get_clock().now().nanoseconds)

    subscription = node.create_subscription(DiagnosticArray, "/diagnostics", callback, 50)
    try:
        print("===== QBO SBE - PROBE B1 (REAL/PASSIVE) =====")
        print("UTC:", datetime.now(timezone.utc).isoformat())
        initial = observations.snapshot(time.monotonic())
        if not all(g["quality"] == "MISSING" for g in initial["groups"].values()):
            failures.append("STARTUP_NOT_UNKNOWN")
        print("Startup without data:", "FAIL" if failures else "PASS")
        print(f"Acquisition: {args.seconds:g} s", flush=True)

        started = time.monotonic()
        while time.monotonic() - started < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.25)

        snapshot = observations.snapshot(time.monotonic())
        print("\n===== NORMALIZED OBSERVATIONS =====")
        for key, group in snapshot["groups"].items():
            print(f"\n{key}: {group['quality']}")
            age = group["age_s"]
            source_age = group["source_age_s"]
            print("  Source:", group["source_name"], "Level:", group["diagnostic_level"])
            print("  Reception/source age (s):",
                  None if age is None else round(age, 3),
                  None if source_age is None else round(source_age, 3))
            if group["quality"] != "VALID":
                failures.append(f"{key}:{group['quality']}")
            for name, field in group["fields"].items():
                if field["quality"] == "VALID":
                    unit = field["unit"] or ""
                    print(f"  {name}: {field['value']} {unit}".rstrip())
                else:
                    print(f"  {name}: {field['quality']} (raw={field['raw']!r})")

        print("\n===== NOT MEASURED =====")
        for name, value in snapshot["unmeasured"].items():
            print(f"{name}: {value}")
            if value is not None:
                failures.append(f"INVENTED_MEASUREMENT:{name}")

        print("\n===== GRAPH =====")
        for topic in TOPICS:
            pubs = node.get_publishers_info_by_topic(topic)
            print(topic, "publishers:", len(pubs))
            if pubs:
                failures.append(f"INTENT_PUBLISHER_PRESENT:{topic}")
        if "qbo_social_action_executor" in node.get_node_names():
            failures.append("ACTION_EXECUTOR_PRESENT")

        if args.json:
            print("\n===== JSON =====")
            print(json.dumps(snapshot, ensure_ascii=False, indent=2, allow_nan=False))

        print("\n===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
            for failure in failures[1:]:
                print("Additional cause:", failure)
        print("Normalization only; no energy decision or physical-inhibition verdict.")
        return 1 if failures else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
