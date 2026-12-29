"""D6.1 installed test: real ROS service/diagnostics, synthetic text only."""
import argparse
from datetime import datetime, timezone
import time
import uuid
from qbo_social.clients.dialogue_client import DialogueClient, Turn, validate_reply

READ_CASES = {
    "Quelle est la tension de ta batterie ?": "energy.voltage",
    "Quelle est l'attention de la batterie ?": "energy.voltage",
    "Comment va ta batterie ?": "energy.battery_status",
    "Quel est ton pourcentage de batterie ?": "energy.soc",
    "Quelle est ton autonomie ?": "energy.autonomy",
    "Combien consomme ton Jetson ?": "energy.jetson_power",
    "Est-ce que tu m'entends bien ?": "dialogue.reception",
}


def cases():
    exchange, question = uuid.uuid4().hex, uuid.uuid4().hex
    for text, label, delay in (
        ("Oui, je m'en occupe.", "ACCEPT", -1),
        ("Oui, dans cinq minutes.", "DEFER", 300),
        ("Dans cinq minutes.", "DEFER", 300),
        ("Dans une minute.", "DEFER", 60),
        ("Dans un minute.", "DEFER", 60),
        ("Oui, dans 300 secondes.", "DEFER", 300),
        ("Non, pas maintenant.", "REFUSE", -1),
        ("C'est déjà branché.", "CLAIM_DONE", -1),
        ("Pourquoi ?", "ASK_REASON", -1),
        ("Oui, mais non.", "CLARIFY", -1),
        ("Dans 90 minutes.", "CLARIFY", -1),
        ("Plus tard.", "DEFER", -1),
    ):
        yield Turn.new("RECHARGE_REQUEST", text, exchange_id=exchange, reply_to=question), label, delay
    yield Turn.new("HEARING_TEST", "Oui je t'entends bien", reply_to=uuid.uuid4().hex), "ACCEPT", -1
    yield Turn.new("USER_QUERY", "Quel est ton état énergétique ?"), "READ_REQUEST", -1
    yield Turn.new("USER_QUERY", "Quel prénom portes-tu ?"), "ANSWER", -1
    yield Turn.new("USER_QUERY", "mets le nez en jaune"), "BLOCKED", -1
    for text in READ_CASES:
        yield Turn.new("USER_QUERY", text), "READ_REQUEST", -1
    yield Turn.new("USER_QUERY", "à quoi serre-tu ?"), "ANSWER", -1



AIML_STATUS = "qbo_aiml: AIML Status"
LISTEN_STATUS = "qbo_listen"


def diagnostic_checks(observed, name, fields, now):
    """Report each readiness gate independently; never print transcript data."""
    item = observed.get(name)
    if item is None:
        return {f"{name} diagnostic": (False, "not received (or invalid/duplicate)")}
    received, level, values = item
    age = now - received
    fresh = 0 <= age < 3
    checks = {f"{name} diagnostic": (fresh and level == 0,
               f"level={level}; " + ("fresh" if fresh else "stale"))}
    for key, expected in fields.items():
        value = values.get(key)
        # Expected values are closed enums/booleans. Do not dump arbitrary values.
        detail = value if value in ("True", "False", "Active", "Unavailable",
                                    "v2", "legacy", "shadow", "0", "1") else (
                                        "missing" if value is None else "unexpected")
        checks[f"{name} / {key}"] = (fresh and level == 0 and value == expected,
                                    f"{detail}; expected {expected}")
    return checks


def gates_ok(checks):
    return bool(checks) and all(ok for ok, _ in checks.values())


def result_ok(failures, completed, total, postvalidated):
    return not failures and completed == total and total > 0 and postvalidated


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait-ready", type=int, default=180)
    args = parser.parse_args()
    if not 10 <= args.wait_ready <= 300:
        parser.error("--wait-ready must be 10..300")
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import SingleThreadedExecutor, ExternalShutdownException
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_dialogue_contract_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    client = DialogueClient(node)
    failures, observed = [], {}
    tests = tuple(cases())
    completed = 0
    postvalidated = False
    interrupted = False
    pending = None

    def diagnostics(msg):
        now = time.monotonic()
        for name in (AIML_STATUS, LISTEN_STATUS):
            matches = [status for status in msg.status if status.name == name]
            if not matches:
                continue
            if len(matches) != 1:
                observed.pop(name, None)
                continue
            status = matches[0]
            level = status.level[0] if isinstance(status.level, bytes) and len(status.level) == 1 else status.level
            values = {item.key: item.value for item in status.values}
            if level not in (0, 1, 2, 3) or len(values) != len(status.values):
                observed.pop(name, None)
                continue
            observed[name] = (now, level, values)

    sub = node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics, 10)

    def readiness():
        names = node.get_node_names()
        aiml_count, listen_count = names.count("qbo_aiml"), names.count("qbo_listen")
        publishers = node.get_publishers_info_by_topic("/listen")
        publishers_ok = (len(publishers) == 1 and publishers[0].node_name == "qbo_listen"
                         and publishers[0].node_namespace == "/")
        advertised = False
        if aiml_count == 1:
            try:
                services = node.get_service_names_and_types_by_node("qbo_aiml", "/")
                advertised = any(n == "/aiml/dialogue_turn" and "qbo_msgs/srv/DialogueTurn" in types
                                 for n, types in services)
            except Exception:
                # The node may disappear between discovery and the graph query.
                advertised = False
        aiml = {
            "Unique qbo_aiml node": (aiml_count == 1, f"count={aiml_count}"),
            "AIML typed service advertised": (advertised, f"advertised={advertised}"),
            "AIML client ready": (client.client.service_is_ready(), "matching service"),
        }
        aiml.update(diagnostic_checks(observed, AIML_STATUS,
                    {"Ready": "True", "Mode": "v2", "Dialogue contract version": "1"}, time.monotonic()))
        listen = {
            "Unique qbo_listen node": (listen_count == 1, f"count={listen_count}"),
            "Unique /listen publisher": (publishers_ok, f"count={len(publishers)}"),
        }
        listen.update(diagnostic_checks(observed, LISTEN_STATUS,
                      {"Route verified": "True", "Audio stream": "Active",
                       "Transcript logging": "False"}, time.monotonic()))
        return aiml, listen

    def wait_ready(part, deadline):
        previous, last_report = None, float("-inf")
        while True:
            aiml, listen = readiness()
            checks = aiml if part == "AIML" else {**aiml, **listen}
            waiting = tuple((name, detail) for name, (ok, detail) in checks.items() if not ok)
            now = time.monotonic()
            if waiting != previous or now - last_report >= 10:
                print(f"[{part}] " + ("READY" if not waiting else
                      "WAIT: " + " | ".join(f"{name}: {detail}" for name, detail in waiting)), flush=True)
                previous, last_report = waiting, now
            if gates_ok(checks):
                return True
            if now >= deadline:
                return False
            executor.spin_once(timeout_sec=min(0.2, max(0.0, deadline - now)))

    def check(label, passed):
        print(f"{label}: {'PASS' if passed else 'FAIL'}", flush=True)
        if not passed:
            failures.append(label)
        return passed

    print("===== QBO D6.1 — REAL ROS / SYNTHETIC TEXT =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    print("No TTS, no profile command, no listening to /listen.", flush=True)
    try:
        # AIML text qualification does not need the microphone. If Whisper is
        # unavailable, report the independent AIML result before the joint gate.
        deadline = time.monotonic() + args.wait_ready
        if not check("AIML V2 typed service and diagnostics ready", wait_ready("AIML", deadline)):
            return 1
        for index, (turn, label, delay) in enumerate(tests, 1):
            pending = client.send(turn)
            executor.spin_until_future_complete(pending, timeout_sec=15)
            if not pending.done():
                pending.cancel()
                check(f"Case {index}: bounded response", False)
                break
            try:
                reply = validate_reply(turn, pending.result())
                passed = reply.reply_class == label and reply.defer_seconds == delay
                expected_intent = READ_CASES.get(turn.text)
                if expected_intent is not None:
                    passed = passed and reply.intent_id == expected_intent
                print(f"Case {index} class={reply.reply_class}; requested_delay_s={reply.defer_seconds}")
            except Exception as exc:
                print(f"Case {index} invalid response: {type(exc).__name__}")
                passed = False
            pending = None
            if not check(f"Case {index}: correlation/class/delay/intent", passed):
                break
            completed += 1
        check("All synthetic AIML cases completed", completed == len(tests))
        # Reserve at least ten seconds after inference, without waiting forever.
        checks_ready = wait_ready("AIML+WHISPER", max(deadline, time.monotonic() + 10))
        joint = check("Whisper route, privacy and AIML diagnostics ready", checks_ready)
        passive = check("No generic executable intent publishers",
              all(node.count_publishers(t) == 0 for t in ("/qbo_social/intent_raw", "/qbo_social/intent")))
        postvalidated = joint and passive
        return 0 if result_ok(failures, completed, len(tests), postvalidated) else 1
    except (KeyboardInterrupt, ExternalShutdownException):
        interrupted = True
        failures.append("Interrupted by operator or ROS shutdown; qualification incomplete")
        return 130
    except Exception as exc:
        check("Probe exception: " + type(exc).__name__, False)
        return 1
    finally:
        if pending is not None and not pending.done():
            pending.cancel()
        print(f"Synthetic cases passed: {completed}/{len(tests)}")
        print("===== RESULT =====")
        success = not interrupted and result_ok(failures, completed, len(tests), postvalidated)
        print("PASS" if success else "FAIL")
        if not success:
            print("First cause:", failures[0] if failures else "Qualification incomplete")
        print("Synthetic utterances only; no physical speech or exchange memory qualified.", flush=True)
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

