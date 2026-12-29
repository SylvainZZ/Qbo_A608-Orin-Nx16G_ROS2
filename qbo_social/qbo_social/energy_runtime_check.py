"""Qualification of the installed daily SBE; read-only unless --arm-minimal is explicitly used."""
import argparse
from collections import Counter
from datetime import datetime, timezone
import json
import time

from qbo_social.energy_history import DEFAULT_DB, session_summary

NODES = {"qbo_social_event_adapter", "qbo_social_world_model",
         "qbo_system_mode_manager", "qbo_social_behavior_engine", "qbo_social_action_executor"}
EXECUTOR = "qbo_social_action_executor"
INTENTS = ("/qbo_social/intent_raw", "/qbo_social/intent")
PUBLISHERS = {
    "/qbo_social/energy_state": "qbo_social_world_model",
    "/qbo_social/energy_decision": "qbo_system_mode_manager",
    "/qbo_social/energy_behavior": "qbo_social_behavior_engine",
    "/qbo_social/energy_proposal": "qbo_social_behavior_engine",
    "/qbo_social/decision_trace": "qbo_social_behavior_engine",
    "/qbo_social/bootstrap_intent": "qbo_social_behavior_engine",
    "/qbo_social/bootstrap_result": "qbo_social_action_executor",
}


SPEECH_PUBLISHERS = {"/qbo_social/energy_announcement_intent": "qbo_social_behavior_engine",
                     "/qbo_social/energy_announcement_result": "qbo_social_action_executor"}

DIALOGUE_PUBLISHERS = {
    "/qbo_social/dialogue_state": "qbo_social_behavior_engine",
    "/qbo_social/dialogue_input": "qbo_social_event_adapter",
    "/qbo_social/dialogue_intent": "qbo_social_behavior_engine",
    "/qbo_social/dialogue_result": "qbo_social_action_executor",
}

NOMINAL_SOURCES = {
    "NORMAL": "BATTERY",
    "CHARGING": "EXTERNAL_CHARGE_DECLARED",
    "EXTERNAL_POWER": "EXTERNAL_FULL_DECLARED",
}


def nominal_decision(row, modes, profiles=("MINIMAL",)):
    observed = row.get("observed", {})
    mode = row.get("mode")
    return (mode in modes and row.get("candidate_mode") == mode
            and row.get("confirmation_pending") is False
            and observed.get("source") == NOMINAL_SOURCES.get(mode)
            and set(observed.get("active_profiles") or []) == set(profiles)
            and not any(row.get(key) for key in ("missing", "contradictions", "critical", "warnings")))


def dialogue_ready(row):
    functional = row.get("observed", {}).get("functional_readiness", {})
    return isinstance(functional, dict) and all(functional.get(name) is True
                    for name in ("VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE"))


def nominal_behavior(row, modes):
    return (row.get("mode") in modes and row.get("candidate_mode") == row.get("mode")
            and row.get("decision_fresh") is True)


def readiness_counts(decisions):
    flags = [row.get("observed", {}).get("functional_readiness") for row in decisions]
    return {name: dict(Counter("READY" if isinstance(f, dict) and f.get(name) is True else
                               "NOT_READY" if isinstance(f, dict) and f.get(name) is False else "UNKNOWN"
                               for f in flags))
            for name in ("VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE")}


def followup_idle(row):
    return (isinstance(row, dict) and row.get("state") == "IDLE"
            and row.get("episode_id") is None and row.get("qualified_low") is False
            and row.get("action_executed") is False and row.get("charge_current_measured") is False
            and row.get("pending_announcement_id") is None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--preflight", action="store_true", help="Refuse an already running SBE")
    parser.add_argument("--seconds", type=int, default=60)
    expectation = parser.add_mutually_exclusive_group()
    expectation.add_argument("--expect-minimal", action="store_true", help="Qualify NORMAL battery/MINIMAL")
    expectation.add_argument("--expect-charging", action="store_true", help="Qualify CHARGING declared/MINIMAL")
    expectation.add_argument("--expect-operating", action="store_true",
                             help="Qualify NORMAL, CHARGING or EXTERNAL_POWER with MINIMAL only")
    parser.add_argument("--expect-voice", action="store_true", help="Qualify exactly MINIMAL and VOICE_OUTPUT plus restricted speech graph")
    parser.add_argument("--expect-dialogue", action="store_true",
                        help="Qualify MINIMAL, VOICE_OUTPUT, VOICE_INPUT and CONVERSATION_ENGINE")
    parser.add_argument("--expect-dialogue-session", action="store_true",
                        help="Require the D6.3 restricted exchange endpoints")
    parser.add_argument("--expect-dialogue-memory", action="store_true",
                        help="Require a healthy private dialogue writer and no writes during quiet observation")
    parser.add_argument("--expect-recharge-followup", action="store_true",
                        help="Require idle recharge follow-up during a quiet nominal window")
    parser.add_argument("--wait-ready", type=int, default=60, help="Startup/nominal wait in seconds (10..300)")
    parser.add_argument("--db", default=DEFAULT_DB)
    parser.add_argument("--arm-minimal", action="store_true",
                        help="Explicit operator authorization of one MINIMAL bootstrap (not a passive check)")
    args = parser.parse_args()
    if not 30 <= args.seconds <= 900:
        parser.error("--seconds must be 30..900")
    if not 10 <= args.wait_ready <= 300:
        parser.error("--wait-ready must be 10..300")
    modes = ({"NORMAL"} if args.expect_minimal else {"CHARGING"} if args.expect_charging
             else set(NOMINAL_SOURCES) if args.expect_operating else set())
    if args.arm_minimal and args.expect_voice:
        parser.error("Operator MINIMAL arm is D3 only; D5 voice is boot-authorized separately")
    if args.arm_minimal and (args.preflight or not modes):
        parser.error("--arm-minimal requires a nominal expectation and cannot be used with --preflight")
    if args.expect_voice and not modes:
        parser.error("--expect-voice requires a nominal expectation")
    if args.expect_recharge_followup and (not args.expect_dialogue_session or not args.expect_dialogue or args.preflight):
        parser.error("--expect-recharge-followup requires --expect-dialogue-session and --expect-dialogue")
    if args.expect_dialogue_memory and (not args.expect_dialogue_session or not args.expect_dialogue or args.preflight):
        parser.error("--expect-dialogue-memory requires --expect-dialogue-session and --expect-dialogue")
    if args.expect_dialogue and not args.expect_voice:
        parser.error('--expect-dialogue requires --expect-voice and a nominal expectation')
    expected_profiles = ("MINIMAL", "VOICE_OUTPUT") if args.expect_voice else ("MINIMAL",)
    if args.expect_dialogue:
        expected_profiles += ("VOICE_INPUT", "CONVERSATION_ENGINE")
    if args.preflight and modes:
        parser.error("--preflight cannot be used with a nominal expectation")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from qbo_msgs.msg import SocialEvent, BehaviorIntent, DecisionTrace
    from qbo_msgs.srv import ManageProfile
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_energy_runtime_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    failures = []
    data = {"state": [], "decision": [], "behavior": []}
    dialogue_states = []
    dialogue_memories = []
    recharge_states = []
    from qbo_social.dialogue_session_check import memory_ready
    proposals = []
    trace_count = 0
    boot_intents, boot_results = [], []
    utterances, speech_results = [], []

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
        return all(node.count_publishers(t) == 0 for t in INTENTS)

    def expected_graph():
        try:
            counts = Counter(node.get_node_names())
            speech = any(publishers(topic) for topic in SPEECH_PUBLISHERS)
            if args.expect_voice and not speech:
                return False
            dialogue = any(publishers(topic) for topic in DIALOGUE_PUBLISHERS)
            if args.expect_dialogue_session and not dialogue:
                return False
            if dialogue and not speech:
                return False
            expected = {**PUBLISHERS, **(SPEECH_PUBLISHERS if speech else {}),
                        **(DIALOGUE_PUBLISHERS if dialogue else {})}
            subs = {"/qbo_social/bootstrap_intent"}
            clients = {"/qbo_bringup/manage_profile"}
            if speech:
                subs |= {"/qbo_social/energy_decision", "/qbo_social/energy_announcement_intent"}
                clients.add("/qbo_driver/say_to_TTS")
            if dialogue:
                adapter = {topic for topic, _ in node.get_subscriber_names_and_types_by_node(
                    "qbo_social_event_adapter", "/")}
                behavior = {topic for topic, _ in node.get_subscriber_names_and_types_by_node(
                    "qbo_social_behavior_engine", "/")}
                if not {"/listen", "/tts_active", "/qbo_social/dialogue_state"}.issubset(adapter):
                    return False
                if not {"/qbo_social/dialogue_input", "/qbo_social/dialogue_result",
                        "/qbo_social/energy_announcement_result"}.issubset(behavior):
                    return False
                if "/listen" in behavior or "/listen" in subs:
                    return False
                subs.add("/qbo_social/dialogue_intent")
                clients.add("/aiml/dialogue_turn")
            return (all(counts[name] == 1 for name in NODES) and no_executable()
                    and all(publishers(topic) == [name] for topic, name in expected.items())
                    and {topic for topic, _ in node.get_subscriber_names_and_types_by_node(EXECUTOR, "/")}
                        - {"/parameter_events", "/rosout"} == subs
                    and {topic for topic, _ in node.get_client_names_and_types_by_node(EXECUTOR, "/")} == clients
                    and sum(info.node_name == "qbo_social_event_adapter"
                            for info in node.get_subscriptions_info_by_topic("/diagnostics")) == 1)
        except Exception:
            return False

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

    def nominal_ready():
        return (bool(data["decision"] and data["behavior"])
                and nominal_decision(data["decision"][-1][1], modes, expected_profiles)
                and (not args.expect_dialogue or dialogue_ready(data["decision"][-1][1]))
                and nominal_behavior(data["behavior"][-1][1], modes)
                and data["decision"][-1][1].get("mode") == data["behavior"][-1][1].get("mode"))

    def on_dialogue_state(msg):
        if msg.source != "behavior_engine" or msg.event_type != "DIALOGUE_STATE":
            return
        try:
            row = json.loads(msg.payload_json)
            if row.get("action_executed") is not False or row.get("audible_confirmed") is not None:
                failures.append("Unsafe dialogue state")
            dialogue_states.append((time.monotonic(), row.get("phase")))
            if args.expect_recharge_followup:
                recharge_states.append(row.get("recharge_followup"))
            if args.expect_dialogue_memory:
                dialogue_memories.append(row.get("memory", {}))
        except (ValueError, TypeError, AttributeError):
            failures.append("Malformed dialogue state")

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

    def on_bootstrap_intent(msg):
        try:
            row = json.loads(msg.payload_json)
            if (msg.intent_type, row.get("profile")) not in (("BOOTSTRAP_MINIMAL", "MINIMAL"), ("BOOTSTRAP_PROFILE", "VOICE_OUTPUT"),
                                                              ("BOOTSTRAP_PROFILE", "VOICE_INPUT"), ("BOOTSTRAP_PROFILE", "CONVERSATION_ENGINE")):
                failures.append("Unexpected bootstrap intent")
            boot_intents.append(row)
        except (ValueError, TypeError, AttributeError):
            failures.append("Malformed bootstrap intent")

    def on_bootstrap_result(msg):
        if msg.source != "action_executor" or msg.event_type not in ("MINIMAL_BOOTSTRAP_RESULT", "PROFILE_BOOTSTRAP_RESULT"):
            return
        try:
            row = json.loads(msg.payload_json)
            if row.get("profile") not in ("MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE"):
                failures.append("Unexpected bootstrap result")
            boot_results.append(row)
            print("Bootstrap result:", row.get("profile"), row.get("result"), row.get("message"), flush=True)
        except (ValueError, TypeError, AttributeError):
            failures.append("Malformed bootstrap result")

    def on_utterance(msg):
        utterances.append(msg.intent_type)

    def on_speech_result(msg):
        if msg.source == "action_executor" and msg.event_type == "ENERGY_ANNOUNCEMENT_RESULT":
            try:
                speech_results.append(json.loads(msg.payload_json))
            except (TypeError, ValueError):
                failures.append("Malformed announcement result")

    def on_trace(msg):
        nonlocal trace_count
        trace_count += 1
        if msg.speech_allowed or not msg.reason.startswith("OBSERVATION_ONLY:"):
            failures.append("Unexpected executable or legacy trace")

    print("===== QBO SBE - INSTALLED RUNTIME CHECK (" + ("AUTHORIZED BOOTSTRAP" if args.arm_minimal else "PASSIVE") + ") =====")
    print("UTC:", datetime.now(timezone.utc).isoformat(), flush=True)
    try:
        if args.preflight:
            spin(3.0)
            check("No existing SBE nodes", not (NODES | {EXECUTOR}).intersection(node.get_node_names()))
            check("No executable intent publishers", no_executable())
            check("No existing energy publishers", all(node.count_publishers(t) == 0 for t in set(PUBLISHERS) | set(SPEECH_PUBLISHERS) | set(DIALOGUE_PUBLISHERS)))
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
                node.create_subscription(BehaviorIntent, "/qbo_social/bootstrap_intent", on_bootstrap_intent, 10),
                node.create_subscription(SocialEvent, "/qbo_social/bootstrap_result", on_bootstrap_result, 10),
                node.create_subscription(BehaviorIntent, "/qbo_social/energy_announcement_intent", on_utterance, 10),
                node.create_subscription(SocialEvent, "/qbo_social/energy_announcement_result", on_speech_result, 10),
            ]
            if args.expect_dialogue_session:
                subscriptions.append(node.create_subscription(SocialEvent, "/qbo_social/dialogue_state",
                                                               on_dialogue_state, 10))
            deadline = time.monotonic() + args.wait_ready
            while time.monotonic() < deadline and not failures:
                spin(0.5)
                ready = (expected_graph() and all(data[k] for k in data)
                         and (not args.expect_dialogue_session or
                              bool(dialogue_states and dialogue_states[-1][1] == "IDLE"))
                         and (not args.expect_dialogue_memory or bool(dialogue_memories
                              and memory_ready({"memory": dialogue_memories[-1]}))))
                if ready and (args.arm_minimal or not modes or nominal_ready()):
                    break
            if not check("Five installed SBE nodes / restricted executor endpoints", expected_graph()):
                return 1
            if not check("Live World Model, manager and behavior", all(data[k] for k in data)):
                return 1
            if args.arm_minimal:
                # The operator explicitly arms, never calls START here. The
                # native Bringup gate independently verifies IDLE and expiry.
                client = node.create_client(ManageProfile, "/qbo_bringup/manage_profile")
                if not check("Unique Bringup Manager ready", client.wait_for_service(timeout_sec=5.0)
                             and node.get_node_names().count("qbo_bringup_manager") == 1):
                    return 1
                request = ManageProfile.Request()
                request.profile_name = "MINIMAL"
                request.action = "ARM_MINIMAL_BOOTSTRAP"
                request.target_nodes = []
                print("Explicit single-use authorization; no direct START issued by checker.", flush=True)
                future = client.call_async(request)
                deadline = time.monotonic() + 5.0
                while not future.done() and time.monotonic() < deadline:
                    spin(0.1)
                if not check("Authorization response received (never retry)", future.done()):
                    return 1
                response = future.result()
                print("Arm response:", response.message, flush=True)
                if not check("Bringup accepted the one-shot authorization", response.success):
                    return 1
                print("Waiting up to 145 s for one launch and nominal stabilization (authorization expires after 120 s).", flush=True)
                deadline = time.monotonic() + 145.0
                while time.monotonic() < deadline and not failures:
                    spin(0.5)
                    if boot_results and boot_results[-1].get("result") in ("REFUSED", "REFUSED_OR_FAILED", "INDETERMINATE"):
                        failures.append("Bootstrap refused/failed/indeterminate; no retry")
                        break
                    if (any(r.get("result") == "LAUNCH_CONFIRMED" for r in boot_results)
                            and nominal_ready()):
                        break
                if not check("Exactly one autonomous MINIMAL request", len(boot_intents) == 1):
                    return 1
                if not check("Bringup launch confirmation received", sum(
                        r.get("result") == "LAUNCH_CONFIRMED" for r in boot_results) == 1):
                    return 1
            if modes and not check("Nominal decision and behavior before window", nominal_ready()):
                for kind in ("decision", "behavior"):
                    if data[kind]:
                        print("Latest", kind + ":", json.dumps(data[kind][-1][1], ensure_ascii=False))
                return 1
            if not args.arm_minimal:
                # A passive observer can attach while the boot authorization is
                # being consumed; observations before the nominal window are
                # not actions issued by the checker. Never allow a second request.
                if not check("At most one bootstrap request per profile before nominal window",
                             all(n <= 1 for n in Counter(r.get("profile") for r in boot_intents).values())):
                    return 1
                if any(r.get("result") in ("REFUSED", "REFUSED_OR_FAILED", "INDETERMINATE")
                       for r in boot_results):
                    failures.append("Bootstrap failure observed before nominal window")
                    return 1
                boot_intents.clear()
                boot_results.clear()
            for rows in data.values():
                rows.clear()
            dialogue_baseline = dialogue_memories[-1] if dialogue_memories else {}
            if args.expect_dialogue_memory and not check("Dialogue memory ready, queue drained, retention 90 days",
                    memory_ready({"memory": dialogue_baseline})):
                return 1
            dialogue_states.clear()
            dialogue_memories.clear()
            recharge_states.clear()
            proposals.clear()
            utterances.clear()
            speech_results.clear()
            trace_count = 0
            started = time.monotonic()
            print("Observation window:", args.seconds, "s; no SBE nodes created by this check.", flush=True)
            if args.expect_dialogue_session:
                print("QUIET TEST: do not address Qbo or speak to it until RESULT.", flush=True)
            while time.monotonic() - started < args.seconds and not failures:
                spin(1.0)
                if not expected_graph():
                    failures.append("Runtime graph changed")
                for kind, rows in data.items():
                    if time.monotonic() - (rows[-1][0] if rows else started) >= 3.0:
                        failures.append(kind + " heartbeat lost")
                if args.expect_dialogue_session and time.monotonic() - (dialogue_states[-1][0] if dialogue_states else started) >= 3:
                    failures.append("Dialogue heartbeat lost")
                if modes and any(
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
            check("No generic executable intents", no_executable())
            if args.expect_dialogue_session:
                print("Dialogue phases:", dict(Counter(phase for _, phase in dialogue_states)))
                check("Dialogue heartbeat and no unsolicited exchange in quiet window",
                      len(dialogue_states) >= args.seconds and all(phase == "IDLE" for _, phase in dialogue_states))
            if args.expect_recharge_followup:
                check("Recharge follow-up idle; no request in nominal window",
                      len(recharge_states) >= args.seconds and all(followup_idle(r) for r in recharge_states))
            if args.expect_dialogue_memory:
                if dialogue_memories:
                    print("Dialogue memory counters: accepted", dialogue_baseline.get("accepted"),
                          "->", dialogue_memories[-1].get("accepted"),
                          "written", dialogue_baseline.get("written"), "->", dialogue_memories[-1].get("written"),
                          "drops:", dialogue_memories[-1].get("dropped"))
                check("Dialogue memory healthy and no new events in quiet window",
                      len(dialogue_memories) >= args.seconds and all(memory_ready({"memory": m})
                          and m["run_id"] == dialogue_baseline["run_id"]
                          and m["accepted"] == dialogue_baseline["accepted"] for m in dialogue_memories))
            check("Decision contract remains passive", bool(decisions) and all(
                r.get("observation_only") is True and r.get("intent_published") is False
                and r.get("action_executed") is False for r in decisions))
            check("Behavior contract remains passive", bool(behaviors) and all(
                r.get("observation_only") is True and r.get("executable") is False
                and r.get("action_executed") is False and r.get("speech_allowed") is False
                and r.get("decision_fresh") is True for r in behaviors))
            if modes:
                check("Qualified nominal >= 95% of decisions and behaviors", all(
                    bool(rows) and sum(predicate(r, modes) for r in rows) >= 0.95 * len(rows)
                    for rows, predicate in ((decisions, lambda r, m: nominal_decision(r, m, expected_profiles) and (not args.expect_dialogue or dialogue_ready(r))), (behaviors, nominal_behavior))))
                check("No warning proposal during nominal window", not proposals)
                check("No unexpected speech during nominal window", not utterances and not speech_results)
                if args.expect_voice:
                    check("Unique Pico TTS node and advertised service",
                          node.get_node_names().count("qbo_tts_pico") == 1
                          and any(name == "/qbo_driver/say_to_TTS" for name, _ in node.get_service_names_and_types()))
                if args.expect_dialogue:
                    print("Functional readiness samples:", json.dumps(readiness_counts(decisions)))
                    check("Four profiles functionally ready >=95% of decisions", bool(decisions) and
                          sum(dialogue_ready(row) for row in decisions) >= 0.95 * len(decisions))
                check("Expected profiles in nominal decisions", bool(decisions) and all(
                    set(r.get("observed", {}).get("active_profiles") or []) == set(expected_profiles)
                    for r in decisions if r.get("mode") in modes))
            if args.arm_minimal:
                check("No repeated autonomous request", len(boot_intents) == 1)
            else:
                check("No bootstrap request during nominal check", not boot_intents)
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
        print("Check finished; it never stops installed services or sends START/STOP/RESTART.")
        if args.arm_minimal and failures:
            last = data["decision"][-1][1] if data["decision"] else {}
            state = last.get("observed", {}).get("minimal_bootstrap", {}).get("state")
            if state == "CONSUMED":
                print("Last observed authorization: CONSUMED; check STATUS, do not retry automatically.")
            else:
                print("Authorization may remain until expiry; check STATUS and disarm if needed, do not retry automatically.")
    return 1 if failures else 0

