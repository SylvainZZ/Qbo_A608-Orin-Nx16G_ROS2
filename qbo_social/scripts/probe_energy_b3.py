#!/usr/bin/env python3
"""B3 passive history probe; persists two real qualification sessions."""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

AUDIT_DB = "~/.local/share/qbo/energy/audit_b3.sqlite3"
TOPICS = ("/qbo_social/intent_raw", "/qbo_social/intent")
SBE_NODES = {
    "qbo_social_event_adapter", "qbo_social_world_model", "qbo_social_behavior_engine",
    "qbo_social_action_executor", "qbo_system_mode_manager",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--db", default=AUDIT_DB)
    args = parser.parse_args()
    from qbo_social.energy_history import session_summary
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from qbo_msgs.msg import SocialEvent
    from qbo_social.event_adapter import SocialEventAdapter
    from qbo_social.world_model import SocialWorldModel

    rclpy.init()
    executor = SingleThreadedExecutor()
    observer = rclpy.create_node("qbo_energy_b3_probe")
    executor.add_node(observer)
    world = adapter = None
    failures = []
    states = []

    def on_state(msg):
        if msg.source == "world_model" and msg.event_type == "ENERGY_STATE_UPDATED":
            states.append(json.loads(msg.payload_json))

    sub = observer.create_subscription(SocialEvent, "/qbo_social/energy_state", on_state, 10)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)

    def check(label, condition):
        print(f"{label}: {'PASS' if condition else 'FAIL'}", flush=True)
        if not condition:
            failures.append(label)
        return bool(condition)

    def no_intent():
        return not any(observer.count_publishers(topic) for topic in TOPICS)

    def add_world():
        node = SocialWorldModel(parameter_overrides=[
            Parameter("energy_observation_only", value=True),
            Parameter("energy_history_enabled", value=True),
            Parameter("energy_history_db", value=args.db),
            Parameter("energy_history_interval_s", value=10.0),
            Parameter("energy_history_retention_days", value=90),
            Parameter("energy_history_session_kind", value="qualification"),
        ])
        executor.add_node(node)
        return node

    def add_adapter():
        node = SocialEventAdapter(parameter_overrides=[
            Parameter("energy_observation_only", value=True)])
        executor.add_node(node)
        return node

    def remove(node):
        executor.remove_node(node)
        node.destroy_node()

    def close_session(node):
        writer = node.energy_history
        remove(node)
        if writer is None:
            check("History writer created", False)
            return None
        state = writer.status()
        check("Session closed and queue drained", state["state"] == "CLOSED"
              and state["accepted"] == state["written"] and state["dropped"] == 0)
        if state["state"] != "CLOSED":
            print("Writer state:", state)
            return None
        result = session_summary(args.db, writer.session_id)
        print("Disk summary:", json.dumps(result, ensure_ascii=False))
        return result

    def valid_session(summary):
        return bool(summary and summary["samples"] >= 2
                    and summary["valid_jetson_samples"] >= 2
                    and summary["observed_profile_sets"] == [["MINIMAL"]]
                    and summary["invented_samples"] == 0
                    and summary["ended_utc_ns"] is not None)

    print("===== QBO SBE - PROBE B3 (REAL/PASSIVE/SQLITE) =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    print("Database:", Path(args.db).expanduser())
    try:
        spin(2.0)
        if not check("Preflight: no existing SBE nodes",
                     not SBE_NODES.intersection(observer.get_node_names())):
            return 1
        if not check("Preflight: no intent publishers", no_intent()):
            return 1

        # Session 1: initial unknown, real acquisition, then loss of our own adapter.
        world = add_world()
        spin(2.0)
        adapter = add_adapter()
        print("Session 1: acquiring real diagnostics for 22 s...", flush=True)
        spin(22.0)
        check("History active during live observation", any(
            s.get("history", {}).get("state") == "RUNNING"
            and s["observation_stream"]["quality"] == "VALID" for s in states))
        check("No executable intents", no_intent())
        remove(adapter)
        adapter = None
        print("Own passive adapter stopped; record loss of observations...", flush=True)
        spin(5.5)
        first = close_session(world)
        world = None
        if not check("Session 1: real durable measurements", valid_session(first)):
            return 1
        check("Session 1: stale interval persisted with null values", first["stale_null_samples"] >= 1)
        check("Session 1: transitions persisted", first["reasons"].get("transition", 0) >= 1)
        check("Session 1: nominal cadence persisted", first["reasons"].get("interval", 0) >= 1)

        # Session 2: new World Model instance and fresh SQLite connection.
        states.clear()
        world = add_world()
        adapter = add_adapter()
        print("Session 2: reopening persistent history and acquiring for 15 s...", flush=True)
        spin(15.0)
        second = close_session(world)
        world = None
        remove(adapter)
        adapter = None
        check("Session 2: real durable measurements", valid_session(second))
        check("Distinct sessions", bool(second and first["session_id"] != second["session_id"]))
        after = session_summary(args.db, first["session_id"])
        check("Session 1 preserved after reopening", after == first)
        check("No executable intents", no_intent())
        print("===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
        print("Qualification history retained; no electrical/profile command, no SOC/total power estimate.")
        return 1 if failures else 0
    finally:
        for node in (adapter, world, observer):
            if node is not None:
                remove(node)
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
