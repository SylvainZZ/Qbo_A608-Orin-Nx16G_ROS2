"""D6.3 real speech qualification: no synthetic /listen, no profile commands."""
import argparse
from datetime import datetime, timezone
import json
import re
import time


def memory_ready(row):
    from qbo_social.clients.dialogue_client import ID
    m = row.get("memory", {})
    return (isinstance(m, dict) and m.get("state") == "RUNNING" and m.get("error") is None
            and m.get("retention_days") == 90 and isinstance(m.get("run_id"), str)
            and bool(ID.fullmatch(m["run_id"])) and m.get("dropped") == 0
            and type(m.get("accepted")) is int and m["accepted"] == m.get("written"))


def qualified_exchange(rows, run_id, kind):
    """Check durable correlation without reading/displaying the words."""
    if not rows or not all(r["run_id"] == run_id and r["kind"] == kind
                           and r["audible_confirmed"] is None and r["action_executed"] == 0 for r in rows):
        return False
    def events(event):
        return [r for r in rows if r["event_type"] == event]
    opened, closed = events("OPEN"), events("CLOSE")
    humans, aiml, replies = events("HUMAN_RECOGNIZED"), events("AIML_INTENT"), events("AIML_RESULT")
    phrases, outcomes, windows = events("SPEECH_INTENT"), events("SPEECH_RESULT"), events("WINDOW_OPEN")
    is_test = kind == "HEARING_TEST"
    if (len(opened) != 1 or len(closed) != 1 or len(humans) != 1 or len(aiml) != 1 or len(replies) != 1
            or len(phrases) != (2 if is_test else 1) or len(outcomes) != len(phrases) or len(windows) != 1):
        return False
    h, a, r = humans[0], aiml[0], replies[0]
    if (not h["has_text"] or not a["has_text"] or not 0.65 <= h["confidence"] <= 1
            or h["turn_id"] != a["turn_id"] or a["turn_id"] != r["turn_id"]
            or not h["event_id"] < a["event_id"] < r["event_id"]
            or r["reply_class"] != ("ACCEPT" if is_test else "READ_REQUEST")
            or r["result"] != "CONFIRMED" or r["applied"] != 1
            or phrases[-1]["reply_to"] != h["turn_id"]
            or not all(p["has_text"] and p["turn_id"] == o["turn_id"] and p["event_id"] < o["event_id"]
                       and o["result"] == "CONFIRMED" and o["applied"] == 1 for p,o in zip(phrases,outcomes))):
        return False
    if is_test and (h["reply_to"] != phrases[0]["turn_id"] or outcomes[0]["event_id"] >= h["event_id"]):
        return False
    if closed[0]["result"] != ("COMPLETED" if is_test else "TIMEOUT_WAITING"):
        return False
    # Linked references, not a claim that every event has its own energy sample.
    for event in humans + phrases:
        c = event["context"]
        if (c.get("decision_fresh") is not True or not c.get("decision_stamp_ns")
                or not c.get("world_stamp_ns") or not c.get("observation_stamp_ns")
                or not c.get("energy_history_session_id")):
            return False
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait-ready", type=int, default=180)
    parser.add_argument("--answer-seconds", type=int, default=75)
    from qbo_social.dialogue_memory import DEFAULT_DB, exchange_events
    parser.add_argument("--expect-memory", action="store_true", help="Verify actual durable exchange records without reading text")
    parser.add_argument("--db", default=DEFAULT_DB)
    args = parser.parse_args()
    if not 10 <= args.wait_ready <= 300 or not 30 <= args.answer_seconds <= 180:
        parser.error("wait-ready 10..300; answer-seconds 30..180")
    import rclpy
    from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
    from qbo_msgs.msg import SocialEvent
    from std_srvs.srv import Trigger
    from qbo_social.dialogue_ros import STATE, BEHAVIOR, unique, read_event
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_dialogue_session_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    latest = None
    received = 0.0
    trace = None
    failure = None

    def callback(msg):
        nonlocal latest, received, trace
        row = read_event(node, msg, STATE, BEHAVIOR, "behavior_engine", "DIALOGUE_STATE")
        if row is None:
            return
        latest, received = row, time.monotonic()
        signature = tuple(row.get(k) for k in ("exchange_id", "question_kind", "phase", "last_class", "outcome"))
        if signature != trace:
            trace = signature
            print(datetime.now(timezone.utc).isoformat(), "DIALOGUE", *signature, flush=True)

    sub = node.create_subscription(SocialEvent, STATE, callback, 10)
    client = node.create_client(Trigger, "/qbo_social/test_dialogue")
    print("===== QBO D6.3 — REAL SPEECH / OPERATOR AUTHORIZED =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    print("No transcript subscription, synthetic audio, profile or electrical command.", flush=True)

    def safe():
        return all(node.count_publishers(t) == 0 for t in ("/qbo_social/intent_raw", "/qbo_social/intent"))

    def wait(predicate, duration, label, *, fail_exchange=None, previous_exchange=None):
        deadline = time.monotonic() + duration
        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.15)
            if not safe():
                raise RuntimeError("Generic executable intent publisher appeared")
            if latest is not None and time.monotonic() - received < 2:
                if predicate(latest):
                    print(label + ": PASS", flush=True)
                    return latest.copy()
                current_exchange = latest.get("exchange_id")
                relevant_failure = ((fail_exchange is not None and current_exchange == fail_exchange)
                                    or (previous_exchange is not None and current_exchange != previous_exchange))
                if relevant_failure and latest.get("phase") == "IDLE" and latest.get("outcome", "").startswith(
                        ("OPERATION_FAILED", "INVALID_", "ENERGY_", "TIMEOUT_")):
                    raise RuntimeError(label + ": " + str(latest["outcome"]))
        raise RuntimeError(label + ": timeout")

    try:
        initial = wait(lambda x: x.get("phase") == "IDLE" and x.get("accept_wake") is True
                       and x.get("action_executed") is False and unique(node, STATE, BEHAVIOR)
                       and (not args.expect_memory or memory_ready(x)),
                       args.wait_ready, "Dialogue ready and idle")
        if args.expect_memory:
            print("Dis une phrase neutre sans le nom du robot : « Aujourd'hui il fait beau. »",
                  flush=True)
            print("Attends ensuite le prochain message (12 s).", flush=True)
            quiet_until = time.monotonic() + 12
            while rclpy.ok() and time.monotonic() < quiet_until:
                executor.spin_once(timeout_sec=0.15)
                if (not safe() or latest is None or time.monotonic() - received >= 3
                        or latest.get("phase") != "IDLE" or not memory_ready(latest)
                        or latest["memory"]["run_id"] != initial["memory"]["run_id"]
                        or latest["memory"]["accepted"] != initial["memory"]["accepted"]):
                    raise RuntimeError("Unexpected dialogue or journal entry outside addressed exchange")
            print("No dialogue or journal entry during unaddressed speech window: PASS", flush=True)
            print("This check does not subscribe to raw ASR; recognition of that sentence is not inferred.")
        print("Dis exactement : « Qbo, quel est ton état énergétique ? »", flush=True)
        first = wait(lambda x: x.get("exchange_id") != initial.get("exchange_id")
                     and x.get("question_kind") == "USER_QUERY" and x.get("last_class") == "READ_REQUEST"
                     and x.get("speech_confirmed") is True and x.get("phase") == "WAITING",
                     args.answer_seconds, "Wake + qualified energy read + TTS service confirmation",
                     previous_exchange=initial.get("exchange_id"))
        print("Ne parle plus : vérification de l'expiration de la fenêtre.", flush=True)
        wait(lambda x: x.get("exchange_id") == first["exchange_id"] and x.get("phase") == "IDLE"
             and x.get("outcome") == "TIMEOUT_WAITING" and x.get("accept_wake") is True, 35,
             "Conversation expires without new speech")
        if not client.service_is_ready():
            raise RuntimeError("Hearing test service unavailable")
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 5
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.15)
        if not future.done():
            raise RuntimeError("Hearing test admission timeout; do not retry")
        response = future.result()
        if not response.success or not re.fullmatch(r"[a-f0-9]{32}", response.message):
            raise RuntimeError("Hearing test refused; check dialogue_test_enabled and readiness")
        ident = response.message
        print("Qbo va poser une question. Attends l'indication ci-dessous.", flush=True)
        wait(lambda x: x.get("exchange_id") == ident and x.get("question_kind") == "HEARING_TEST"
             and x.get("phase") == "WAITING" and x.get("speech_confirmed") is True,
             45, "Qbo question TTS confirmed; contextual window open", fail_exchange=ident)
        print("Réponds maintenant, sans dire Qbo : « Oui, je t'entends bien. »", flush=True)
        wait(lambda x: x.get("exchange_id") == ident and x.get("last_class") == "ACCEPT"
             and x.get("phase") == "IDLE" and x.get("outcome") == "COMPLETED"
             and x.get("speech_confirmed") is True and x.get("action_executed") is False,
             args.answer_seconds, "Contextual reply understood and spoken acknowledgement",
             fail_exchange=ident)
        if not safe():
            raise RuntimeError("Generic executable intent publisher appeared")
        print("No executable generic intent: PASS")
        if args.expect_memory:
            run_id = initial["memory"]["run_id"]
            final = wait(lambda x: memory_ready(x) and x["memory"]["run_id"] == run_id
                         and x["memory"]["written"] > initial["memory"]["written"],
                         10, "Memory queue drained, no drops, same run")
            for exchange, kind in ((first["exchange_id"], "USER_QUERY"), (ident, "HEARING_TEST")):
                rows = exchange_events(args.db, exchange)
                if not qualified_exchange(rows, run_id, kind):
                    raise RuntimeError("Durable correlation failed for " + kind + " id=" + exchange)
                print("Durable", kind, exchange, "events:", len(rows), ": PASS", flush=True)
            print("Energy decision/world/observation/session links: PASS")
            print("Private text stored only in admitted human/robot utterances and AIML input; not printed.")
            print("Memory run:", run_id, "written:", final["memory"]["written"])
    except (KeyboardInterrupt, ExternalShutdownException):
        failure = "Interrupted; qualification incomplete"
    except Exception as exc:
        failure = str(exc) if isinstance(exc, RuntimeError) else type(exc).__name__
    finally:
        print("===== RESULT =====")
        print("FAIL" if failure else "PASS")
        if failure:
            print("First cause:", failure)
        print("Physical audibility remains operator-confirmed; no charge or motion qualification."
              if args.expect_memory else
              "Physical audibility remains operator-confirmed; no charge, motion or memory qualification.")
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if failure else 0
