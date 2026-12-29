"""Read-only qualification of the installed daily SBE, not a second SBE."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import time

from qbo_social.energy_history import DEFAULT_DB, session_summary

NODES = {"qbo_social_event_adapter", "qbo_social_world_model",
         "qbo_system_mode_manager", "qbo_social_behavior_engine"}
EXECUTOR = "qbo_social_action_executor"
INTENTS = ("/qbo_social/intent_raw", "/qbo_social/intent")
PUBLISHERS = {
    "/qbo_social/energy_state": "qbo_social_world_model",
    "/qbo_social/energy_decision": "qbo_system_mode_manager",
    "/qbo_social/energy_behavior": "qbo_social_behavior_engine",
    "/qbo_social/energy_proposal": "qbo_social_behavior_engine",
    "/qbo_social/decision_trace": "qbo_social_behavior_engine",
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", action="store_true", help="Refuse an already running SBE")
    parser.add_argument("--seconds", type=int, default=60)
    parser.add_argument("--expect-minimal", action="store_true", help="Qualify nominal battery/MINIMAL")
    parser.add_argument("--db", default=DEFAULT_DB)
    args = parser.parse_args()
    if not 30 <= args.seconds <= 900:
        parser.error("--seconds must be 30..900")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from qbo_msgs.msg import SocialEvent, BehaviorIntent, DecisionTrace
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_energy_runtime_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    failures = []
    data = {"state": [], "decision": [], "behavior": []}
    proposals = []
    trace_count = 0

    def check(label, condition):
        print(f"{label}: {'PASS' if condition else 'FAIL'}", flush=True)
        if not condition:
            failures.append(label)
        return bool(condition)

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)

    def publishers(topic):
        return [p.node_name for p in node.get_publishers_info_by_topic(topic)]

    def no_executable():
        return EXECUTOR not in node.get_node_names() and all(node.count_publishers(t) == 0 for t in INTENTS)

    def expected_graph():
        counts = Counter(node.get_node_names())
        return (all(counts[name] == 1 for name in NODES) and no_executable()
                and all(publishers(topic) == [name] for topic, name in PUBLISHERS.items())
                and sum(info.node_name == "qbo_social_event_adapter"
                        for info in node.get_subscriptions_info_by_topic("/diagnostics")) == 1)

    def callback(kind, source, event_type):
        def receive(msg):
            if msg.source != source or msg.event_type != event_type:
                return
            try:
                payload = json.loads(msg.payload_json)
                if not isinstance(payload, dict):
                    raise ValueError("not a JSON object")
                data[kind].append((time.monotonic(), payload))
            except (TypeError, ValueError):
                failures.append("Malformed " + kind)
        return receive

    def on_proposal(msg):
        try:
            row = json.loads(msg.payload_json)
            proposals.append((msg.intent_type, row))
            if (not msg.intent_type.startswith("ENERGY_") or row.get("executable") is not False
                    or row.get("observation_only") is not True or row.get("action_executed") is not False
                    or row.get("speech_allowed") is not False):
                failures.append("Unsafe proposal contract")
        except (ValueError, TypeError, AttributeError):
            failures.append("Malformed proposal")

    def on_trace(msg):
        nonlocal trace_count
        trace_count += 1
        if msg.speech_allowed or not msg.reason.startswith("OBSERVATION_ONLY:"):
            failures.append("Unexpected executable or legacy trace")

    print("===== QBO SBE - INSTALLED RUNTIME CHECK (PASSIVE) =====")
    print("UTC:", datetime.now(timezone.utc).isoformat(), flush=True)
    try:
        if args.preflight:
            spin(3.0)
            check("No existing SBE nodes", not (NODES | {EXECUTOR}).intersection(node.get_node_names()))
            check("No executable intent publishers", no_executable())
            check("No existing energy publishers", all(node.count_publishers(t) == 0 for t in PUBLISHERS))
        else:
            subscriptions = [
                node.create_subscription(SocialEvent, "/qbo_social/energy_state",
                                         callback("state", "world_model", "ENERGY_STATE_UPDATED"), 10),
                node.create_subscription(SocialEvent, "/qbo_social/energy_decision",
                                         callback("decision", "system_mode_manager", "ENERGY_DECISION_UPDATED"), 10),
                node.create_subscription(SocialEvent, "/qbo_social/energy_behavior",
                                         callback("behavior", "behavior_engine", "ENERGY_BEHAVIOR_UPDATED"), 10),
                node.create_subscription(BehaviorIntent, "/qbo_social/energy_proposal", on_proposal, 10),
                node.create_subscription(DecisionTrace, "/qbo_social/decision_trace", on_trace, 10),
            ]
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and not failures:
                spin(0.5)
                ready = expected_graph() and all(data[k] for k in data)
                if ready and (not args.expect_minimal or
                              (data["decision"][-1][1].get("mode") == "NORMAL"
                               and data["behavior"][-1][1].get("mode") == "NORMAL")):
                    break
            if not check("Four installed SBE nodes / expected topic endpoints", expected_graph()):
                return 1
            if not check("Live World Model, manager and behavior", all(data[k] for k in data)):
                return 1
            if args.expect_minimal and not check("Nominal decision and behavior before window",
                                                all(data[k][-1][1].get("mode") == "NORMAL"
                                                    for k in ("decision", "behavior"))):
                return 1
            for rows in data.values():
                rows.clear()
            proposals.clear()
            trace_count = 0
            started = time.monotonic()
            print("Observation window:", args.seconds, "s; no SBE nodes created by this check.", flush=True)
            while time.monotonic() - started < args.seconds and not failures:
                spin(1.0)
                if not expected_graph():
                    failures.append("Runtime graph changed")
                for kind, rows in data.items():
                    if time.monotonic() - (rows[-1][0] if rows else started) >= 3.0:
                        failures.append(kind + " heartbeat lost")
                if args.expect_minimal and any(
                        row.get("mode") in ("CRITICAL", "LOW_BATTERY", "ENERGY_SAVING")
                        for _, row in data["decision"][-4:]):
                    failures.append("Real energy warning: stop nominal qualification and inspect robot")
            decisions = [row for _, row in data["decision"]]
            behaviors = [row for _, row in data["behavior"]]
            histories = [row.get("history", {}) for _, row in data["state"]]
            print("Decision modes:", dict(Counter(r.get("mode") for r in decisions)))
            print("Behavior modes:", dict(Counter(r.get("mode") for r in behaviors)))
            print("Proposals:", [kind for kind, _ in proposals], "traces observed:", trace_count)
            check("Live heartbeats across window", all(len(rows) >= args.seconds for rows in data.values()))
            check("No executable intents / action executor", no_executable())
            check("Decision contract remains passive", bool(decisions) and all(
                r.get("observation_only") is True and r.get("intent_published") is False
                and r.get("action_executed") is False for r in decisions))
            check("Behavior contract remains passive", bool(behaviors) and all(
                r.get("observation_only") is True and r.get("executable") is False
                and r.get("action_executed") is False and r.get("speech_allowed") is False
                and r.get("decision_fresh") is True for r in behaviors))
            if args.expect_minimal:
                check("NORMAL >= 95% of decisions and behaviors", all(
                    bool(rows) and sum(r.get("mode") == "NORMAL" for r in rows) >= 0.95 * len(rows)
                    for rows in (decisions, behaviors)))
                check("No warning proposal during nominal window", not proposals)
                check("Battery operation and MINIMAL in NORMAL", bool(decisions) and all(
                    r.get("observed", {}).get("source") == "BATTERY"
                    and r.get("observed", {}).get("active_profiles") == ["MINIMAL"]
                    for r in decisions if r.get("mode") == "NORMAL"))
            check("Daily history running, no drops, same session", bool(histories) and
                  all(r.get("state") == "RUNNING" and r.get("dropped") == 0
                      and r.get("error") is None for r in histories)
                  and len({r.get("session_id") for r in histories}) == 1)
            if histories:
                first, last = histories[0], histories[-1]
                check("History writes advanced", last.get("written", 0) > first.get("written", 0))
                session_id = last.get("session_id")
                if session_id:
                    summary = session_summary(args.db, session_id)
                    print("Daily disk summary:", json.dumps(summary, ensure_ascii=False))
                    check("Daily session readable from storage", bool(summary)
                          and summary.get("kind") == "daily" and summary.get("invented_samples") == 0
                          and summary.get("ended_utc_ns") is None and summary.get("samples", 0) > 0)
    except KeyboardInterrupt:
        failures.append("Operator stopped check")
    except Exception as exc:
        failures.append(f"{type(exc).__name__}: {exc}")
    finally:
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
        print("===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
        print("Check finished; it never stops the installed service or commands a profile.")
    return 1 if failures else 0
