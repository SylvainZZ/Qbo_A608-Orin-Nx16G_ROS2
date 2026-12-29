#!/usr/bin/env python3
"""B2 real passive pipeline probe; starts/stops only its own observer nodes."""
import argparse
from datetime import datetime, timezone
import json
from math import isfinite
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

TOPICS = ("/qbo_social/intent_raw", "/qbo_social/intent")
SBE_NODES = {
    "qbo_social_event_adapter", "qbo_social_world_model", "qbo_social_behavior_engine",
    "qbo_social_action_executor", "qbo_system_mode_manager",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()
    if not isfinite(args.seconds) or not 10 <= args.seconds <= 120:
        parser.error("--seconds must be between 10 and 120")

    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.parameter import Parameter
    from qbo_msgs.msg import SocialEvent
    from qbo_social.event_adapter import SocialEventAdapter
    from qbo_social.world_model import SocialWorldModel

    rclpy.init()
    executor = SingleThreadedExecutor()
    observer = rclpy.create_node("qbo_energy_b2_probe")
    executor.add_node(observer)
    world = adapter = None
    states = []
    event_count = 0
    failures = []

    def on_state(msg):
        if msg.source == "world_model" and msg.event_type == "ENERGY_STATE_UPDATED":
            states.append(json.loads(msg.payload_json))

    def on_event(msg):
        nonlocal event_count
        if msg.source == "diagnostics_adapter" and msg.event_type == "ENERGY_OBSERVATIONS":
            event_count += 1

    state_sub = observer.create_subscription(SocialEvent, "/qbo_social/energy_state", on_state, 10)
    event_sub = observer.create_subscription(SocialEvent, "/qbo_social/events", on_event, 20)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.1)

    def check(label, condition):
        print(f"{label}: {'PASS' if condition else 'FAIL'}", flush=True)
        if not condition:
            failures.append(label)
        return bool(condition)

    def intent_publishers():
        return {topic: observer.count_publishers(topic) for topic in TOPICS}

    def fresh_valid(state):
        return (
            state.get("observation_only") is True
            and state["observation_stream"]["quality"] == "VALID"
            and all(group["quality"] == "VALID" for group in state["groups"].values())
            and all(value is None for value in state["unmeasured"].values())
        )

    def profiles(state):
        return state["groups"]["profiles"]["fields"]["active_profiles"]["value"]

    def add_adapter():
        node = SocialEventAdapter(parameter_overrides=[
            Parameter("energy_observation_only", value=True)])
        executor.add_node(node)
        return node

    print("===== QBO SBE - PROBE B2 (REAL/PASSIVE) =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    try:
        # Discovery before starting the probe's own nodes.
        spin(2.0)
        existing = SBE_NODES.intersection(observer.get_node_names())
        if not check("Preflight: no existing SBE nodes", not existing):
            print("Existing:", sorted(existing))
            return 1
        if not check("Preflight: no intent publishers", not any(intent_publishers().values())):
            return 1

        world = SocialWorldModel(parameter_overrides=[
            Parameter("energy_observation_only", value=True)])
        executor.add_node(world)
        spin(2.0)
        check("World Model before adapter", any(
            s["observation_stream"]["quality"] == "MISSING" for s in states))

        states.clear()
        adapter = add_adapter()
        print(f"Acquiring real observations for {args.seconds:g} s...", flush=True)
        spin(args.seconds)
        valid = [s for s in states if fresh_valid(s)]
        check("Adapter heartbeat received", event_count >= 3)
        check("World Model has at least 3 fully valid snapshots", len(valid) >= 3)
        check("MINIMAL unchanged in valid snapshots",
              bool(valid) and all(profiles(s) == ["MINIMAL"] for s in valid))
        if valid:
            last = valid[-1]
            print("Valid snapshots:", len(valid), "/", len(states))
            print("Battery V:", last["groups"]["battery"]["fields"]["voltage_v"]["value"])
            print("Jetson VDD_IN W:", last["groups"]["jetson_power"]["fields"]["vdd_in_power_w"]["value"])
            print("Profiles:", profiles(last))
        subs = observer.get_subscriptions_info_by_topic("/diagnostics")
        check("Exactly one diagnostics subscription by SBE adapter",
              sum(item.node_name == "qbo_social_event_adapter" for item in subs) == 1)
        check("No intent publishers during observation", not any(intent_publishers().values()))

        # Stop ONLY the adapter created by this probe; hardware/Bringup untouched.
        executor.remove_node(adapter)
        adapter.destroy_node()
        adapter = None
        states.clear()
        print("Own passive adapter stopped; waiting for World Model expiry...", flush=True)
        spin(4.5)
        check("Transport loss invalidates all values", bool(states) and
              states[-1]["observation_stream"]["quality"] == "STALE" and all(
                  field["value"] is None
                  for group in states[-1]["groups"].values() for field in group["fields"].values()))

        states.clear()
        adapter = add_adapter()
        print("Own passive adapter restarted; observing recovery...", flush=True)
        spin(7.0)
        recovered = [s for s in states if fresh_valid(s)]
        check("World Model recovers from real diagnostics",
              bool(recovered) and profiles(recovered[-1]) == ["MINIMAL"])
        check("No executable intents", not any(intent_publishers().values()))
        print("===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
        print("Physical inhibition not inferred from graph. No controller/profile was changed.")
        return 1 if failures else 0
    finally:
        for node in (adapter, world, observer):
            if node is not None:
                executor.remove_node(node)
                node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
