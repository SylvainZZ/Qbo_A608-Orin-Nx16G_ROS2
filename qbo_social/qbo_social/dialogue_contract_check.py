"""D6.1 installed test: real ROS service/diagnostics, synthetic text only."""
import argparse
from datetime import datetime, timezone
import time
import uuid
from qbo_social.clients.dialogue_client import DialogueClient, Turn, validate_reply


def cases():
    exchange, question = uuid.uuid4().hex, uuid.uuid4().hex
    for text, label, delay in (
        ("Oui, je m'en occupe.", "ACCEPT", -1),
        ("Oui, dans cinq minutes.", "DEFER", 300),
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--wait-ready", type=int, default=180)
    args = parser.parse_args()
    if not 10 <= args.wait_ready <= 300:
        parser.error("--wait-ready must be 10..300")
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.executors import SingleThreadedExecutor
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_dialogue_contract_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    client = DialogueClient(node)
    failures, observed = [], {}

    def diagnostics(msg):
        for status in msg.status:
            if status.name not in ("qbo_listen", "qbo_aiml: AIML Status"):
                continue
            level = status.level[0] if isinstance(status.level, bytes) else status.level
            values = {item.key: item.value for item in status.values}
            if len(values) != len(status.values):
                observed.pop(status.name, None)
                continue
            observed[status.name] = (time.monotonic(), level, values)

    sub = node.create_subscription(DiagnosticArray, "/diagnostics", diagnostics, 10)

    def ready(name):
        item = observed.get(name)
        return item[2] if item and item[1] == 0 and time.monotonic() - item[0] < 3 else {}

    def profiles_ready():
        names = node.get_node_names()
        if names.count("qbo_aiml") != 1 or names.count("qbo_listen") != 1:
            return False
        if [p.node_name for p in node.get_publishers_info_by_topic("/listen")] != ["qbo_listen"]:
            return False
        services = node.get_service_names_and_types_by_node("qbo_aiml", "/")
        if not any(n == "/aiml/dialogue_turn" and "qbo_msgs/srv/DialogueTurn" in types
                   for n, types in services):
            return False
        aiml = ready("qbo_aiml: AIML Status")
        listen = ready("qbo_listen")
        return (client.client.service_is_ready() and aiml.get("Ready") == "True"
                and aiml.get("Mode") == "v2" and aiml.get("Dialogue contract version") == "1"
                and listen.get("Route verified") == "True" and listen.get("Audio stream") == "Active"
                and listen.get("Transcript logging") == "False")

    def check(label, passed):
        print(f"{label}: {'PASS' if passed else 'FAIL'}", flush=True)
        if not passed:
            failures.append(label)
        return passed

    print("===== QBO D6.1 — REAL ROS / SYNTHETIC TEXT =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    print("No TTS, no profile command, no listening to /listen.")
    try:
        until = time.monotonic() + args.wait_ready
        while time.monotonic() < until and not profiles_ready():
            executor.spin_once(timeout_sec=0.2)
        if not check("Unique running Whisper, AIML V2, diagnostics and typed service; transcript logs disabled",
                     profiles_ready()):
            return 1
        for index, (turn, label, delay) in enumerate(cases(), 1):
            future = client.send(turn)
            executor.spin_until_future_complete(future, timeout_sec=15)
            if not future.done():
                future.cancel()
                check(f"Case {index}: bounded response", False)
                break
            try:
                reply = validate_reply(turn, future.result())
                passed = reply.reply_class == label and reply.defer_seconds == delay
                print(f"Case {index} class={reply.reply_class}; requested_delay_s={reply.defer_seconds}")
            except Exception:
                passed = False
            if not check(f"Case {index}: correlation/class/delay", passed):
                break
        # Inference temporarily occupies the mutually-exclusive callback group.
        until = time.monotonic() + 10
        while time.monotonic() < until and not profiles_ready():
            executor.spin_once(timeout_sec=0.2)
        check("Profiles still ready after requests", profiles_ready())
        check("No generic executable intent publishers",
              all(node.count_publishers(t) == 0 for t in ("/qbo_social/intent_raw", "/qbo_social/intent")))
        return int(bool(failures))
    except Exception as exc:
        check("Probe exception: " + type(exc).__name__, False)
        return 1
    finally:
        print("===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
        print("Synthetic utterances only; no physical speech or exchange memory qualified.")
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()
