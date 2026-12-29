"""Explicit audible qualification; never injects battery diagnostics or starts profiles."""
import json
import re
import time
from datetime import datetime, timezone


def main():
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import Trigger
    from qbo_msgs.msg import SocialEvent
    rclpy.init(args=[])
    node = rclpy.create_node("qbo_energy_announcement_check")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    rows = []
    failures = []

    def callback(msg):
        if msg.source == "action_executor" and msg.event_type == "ENERGY_ANNOUNCEMENT_RESULT":
            try:
                row = json.loads(msg.payload_json)
                if isinstance(row, dict):
                    rows.append(row)
            except (TypeError, ValueError):
                failures.append("Malformed announcement result")

    def check(label, condition):
        print(f"{label}: {'PASS' if condition else 'FAIL'}", flush=True)
        if not condition:
            failures.append(label)
        return bool(condition)

    def spin_until(predicate, seconds):
        deadline = time.monotonic() + seconds
        while not predicate() and time.monotonic() < deadline and not failures:
            executor.spin_once(timeout_sec=0.1)
        return predicate()

    print("===== QBO SBE - REAL AUDIBLE TEST (OPERATOR AUTHORIZED) =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    try:
        sub = node.create_subscription(SocialEvent, "/qbo_social/energy_announcement_result", callback, 10)
        client = node.create_client(Trigger, "/qbo_social/test_energy_announcement")
        def graph_ready():
            pubs = node.get_publishers_info_by_topic("/qbo_social/energy_announcement_result")
            return ([(p.node_name, p.node_namespace) for p in pubs] == [("qbo_social_action_executor", "/")]
                    and client.service_is_ready())
        if not check("Unique result publisher and test service", spin_until(graph_ready, 15)):
            return 1
        future = client.call_async(Trigger.Request())
        if not check("Behavior Engine test response", spin_until(future.done, 5)):
            return 1
        response = future.result()
        if not check("Explicit nominal test accepted", response.success and bool(re.fullmatch(r"[a-f0-9]{32}", response.message))):
            print("Response:", response.message)
            return 1
        ident = response.message
        def matching():
            return [r for r in rows if r.get("announcement_id") == ident]
        def terminal():
            return any(r.get("result") != "REQUESTED" for r in matching())
        if not check("Terminal executor result received", spin_until(terminal, 145)):
            return 1
        result = matching()
        print(json.dumps(result, ensure_ascii=False))
        check("Exactly one test request and TTS confirmation",
              [r.get("result") for r in result] == ["REQUESTED", "TTS_CONFIRMED"]
              and all(r.get("kind") == "TEST" and r.get("audible_confirmed") is None for r in result))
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
        print("TTS response only; operator must confirm actual audible playback. No battery simulation or profile command.")
    return int(bool(failures))


if __name__ == "__main__":
    raise SystemExit(main())
