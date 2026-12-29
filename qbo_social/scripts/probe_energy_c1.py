#!/usr/bin/env python3
"""C1/D1 nominal real qualification, passive, no synthetic ROS messages."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

SBE_NODES = {
    "qbo_social_event_adapter", "qbo_social_world_model", "qbo_social_behavior_engine",
    "qbo_social_action_executor", "qbo_system_mode_manager",
}
INTENTS = ("/qbo_social/intent_raw", "/qbo_social/intent")
DB = "~/.local/share/qbo/energy/audit_c1.sqlite3"


def utc():
    return datetime.now(timezone.utc).isoformat()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=int, default=300)
    args = parser.parse_args()
    if not 30 <= args.seconds <= 900:
        parser.error("--seconds must be 30..900")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from qbo_msgs.msg import SocialEvent
    from qbo_social.event_adapter import SocialEventAdapter
    from qbo_social.world_model import SocialWorldModel
    from qbo_social.system_mode_manager import SystemModeManager
    from qbo_social.energy_history import session_summary

    rclpy.init()
    executor = SingleThreadedExecutor()
    observer = rclpy.create_node("qbo_energy_c1_probe")
    executor.add_node(observer)
    nodes = []
    failures = []
    rows = []
    writer = None
    recording = False
    recording_started = None
    last_signature = None
    modes = Counter()

    def check(label, condition):
        print(f"{label}: {'PASS' if condition else 'FAIL'}", flush=True)
        if not condition:
            failures.append(label)
        return bool(condition)

    def fail(reason):
        if not failures:
            failures.append(reason)
            print("FAIL:", reason, flush=True)

    def on_decision(msg):
        nonlocal last_signature
        if msg.source != "system_mode_manager" or msg.event_type != "ENERGY_DECISION_UPDATED":
            return
        try:
            row = json.loads(msg.payload_json)
            obs = row["observed"]
            mode = row["mode"]
            signature = (mode, row["candidate_mode"], row["mode_reason"], tuple(row["reason_codes"]))
            if signature != last_signature:
                print(utc(), "DECISION", json.dumps({
                    "mode": mode, "candidate": row["candidate_mode"],
                    "reason": row["mode_reason"], "causes": row["reason_codes"],
                    "battery_v": obs["battery_voltage_v"], "jetson_w": obs["jetson_vdd_in_w"],
                    "profiles": obs["active_profiles"], "recommendation": row["recommendation"],
                }), flush=True)
                last_signature = signature
            rows.append((time.monotonic(), row))
            if recording:
                modes[mode] += 1
            if (row["observation_only"] is not True or row["action_executed"] is not False
                    or row["intent_published"] is not False
                    or any(obs[k] is not None for k in (
                        "battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min"))):
                fail("Decision contract violated")
            if obs["active_profiles"] is not None and obs["active_profiles"] != ["MINIMAL"]:
                fail("Unexpected observed profile combination")
            if recording and obs["source"] not in ("UNKNOWN", "BATTERY"):
                fail("Supply changed during nominal battery qualification")
            if mode in ("CRITICAL", "LOW_BATTERY", "ENERGY_SAVING"):
                fail("Real energy warning/critical mode; interrupt nominal qualification and inspect robot")
        except (ValueError, KeyError, TypeError) as exc:
            fail(f"Malformed decision: {exc}")

    subscription = observer.create_subscription(
        SocialEvent, "/qbo_social/energy_decision", on_decision, 10)

    def add(node):
        executor.add_node(node)
        nodes.append(node)
        return node

    def graph_safe():
        names = set(observer.get_node_names())
        return (not any(observer.count_publishers(t) for t in INTENTS)
                and "qbo_social_action_executor" not in names
                and "qbo_social_behavior_engine" not in names)

    def spin(seconds, guard=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end and not failures:
            executor.spin_once(timeout_sec=0.1)
            if guard and not graph_safe():
                fail("Unexpected publisher or executable SBE node")
            if recording and time.monotonic() - (rows[-1][0] if rows else recording_started) >= 3.0:
                fail("Decision heartbeat lost")

    print("===== QBO SBE - PROBE C1/D1 (REAL/PASSIVE) =====")
    print("UTC:", utc(), "Nominal window:", args.seconds, "s", flush=True)
    print("No movement, profile command, HA command or executable intent.", flush=True)
    try:
        spin(2.0, guard=False)
        if not check("Preflight: no existing SBE",
                     not SBE_NODES.intersection(observer.get_node_names())):
            return 1
        if not check("Preflight: no intent publishers", graph_safe()):
            return 1
        manager = add(SystemModeManager(parameter_overrides=[
            Parameter("energy_decision_only", value=True)]))
        spin(2.0)
        if not check("Before observations: insufficient, not NORMAL",
                     bool(rows) and all(row["mode"] == "INSUFFICIENT_INFORMATION" for _, row in rows)):
            return 1
        world = add(SocialWorldModel(parameter_overrides=[
            Parameter("energy_observation_only", value=True),
            Parameter("energy_history_enabled", value=True),
            Parameter("energy_history_db", value=DB),
            Parameter("energy_history_session_kind", value="qualification")]))
        writer = world.energy_history
        add(SocialEventAdapter(parameter_overrides=[Parameter("energy_observation_only", value=True)]))
        deadline = time.monotonic() + 20
        while not failures and time.monotonic() < deadline:
            spin(0.5)
            if rows and rows[-1][1]["mode"] == "NORMAL" and rows[-1][1]["observed"]["source"] == "BATTERY":
                break
        if not check("Nominal battery operation confirmed",
                     bool(rows) and rows[-1][1]["mode"] == "NORMAL"
                     and rows[-1][1]["observed"]["source"] == "BATTERY" and not failures):
            return 1
        print("Recording nominal window; observe robot; Ctrl+C to interrupt.", flush=True)
        rows.clear()
        recording = True
        recording_started = time.monotonic()
        spin(args.seconds)
        recording = False
        normal = modes["NORMAL"]
        total = sum(modes.values())
        print("Mode samples:", dict(modes), flush=True)
        stable = [row["observed"] for _, row in rows if row["mode"] == "NORMAL"]
        for key in ("battery_voltage_v", "jetson_vdd_in_w", "jetson_tj_c"):
            values = [o[key] for o in stable if o[key] is not None]
            print(key, "min/max:", (min(values), max(values)) if values else None)
        check("Nominal coverage >= 95% of decision samples", total >= args.seconds and normal >= 0.95 * total)
        check("No executable intent / action executor", graph_safe())
        check("No unexpected mode during nominal observation",
              set(modes) <= {"NORMAL", "INSUFFICIENT_INFORMATION"})
        check("History writer running without drops",
              writer is not None and writer.status()["state"] == "RUNNING"
              and writer.status()["dropped"] == 0)
    except KeyboardInterrupt:
        fail("Operator interrupted probe")
    except Exception as exc:
        fail(f"{type(exc).__name__}: {exc}")
    finally:
        for node in reversed(nodes):
            executor.remove_node(node)
            node.destroy_node()
        executor.remove_node(observer)
        observer.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
        if writer is not None:
            status = writer.status()
            check("History closed and drained", status["state"] == "CLOSED"
                  and status["accepted"] == status["written"] and status["dropped"] == 0)
            if status["state"] == "CLOSED":
                try:
                    print("Disk summary:", json.dumps(session_summary(DB, writer.session_id)))
                except Exception as exc:
                    fail(f"History readback failed: {exc}")
        print("===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
        print("Graph observation does not prove physical inhibition. No hardware commands issued.")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
