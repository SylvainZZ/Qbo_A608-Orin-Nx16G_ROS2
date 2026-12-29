"""D6.3 real speech qualification: no synthetic /listen, no profile commands."""
import argparse
from datetime import datetime, timezone
import json
import re
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait-ready", type=int, default=180)
    parser.add_argument("--answer-seconds", type=int, default=75)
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
                       and x.get("action_executed") is False and unique(node, STATE, BEHAVIOR),
                       args.wait_ready, "Dialogue ready and idle")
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
    except (KeyboardInterrupt, ExternalShutdownException):
        failure = "Interrupted; qualification incomplete"
    except Exception as exc:
        failure = str(exc) if isinstance(exc, RuntimeError) else type(exc).__name__
    finally:
        print("===== RESULT =====")
        print("FAIL" if failure else "PASS")
        if failure:
            print("First cause:", failure)
        print("Physical audibility remains operator-confirmed; no charge, motion or memory qualification.")
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
    return 1 if failure else 0
