"""Phase 2B bench: run only with the isolated QBoard2 V3 manager."""
import time

PREFIX = "/qbo_arduqbo/"
NOSE = "Nose Status"
MOUTH = "Mouth Status"
TEST_TERMINAL = {"NONE", "COMPLETED", "UNCONFIRMED", "INTERRUPTED"}


# Pure predicates, testable without ROS. Sequence numbers are host-local and
# the bench requires exclusive command ownership and an unchanged manager.
def number(status, key):
    try:
        return int(status.get(key, ""))
    except (TypeError, ValueError):
        return -1


def quiet(status):
    return (status.get("Feedback") == "Firmware sample"
            and status.get("Test active") == "False"
            and status.get("Test state") in TEST_TERMINAL
            and number(status, "Test sequence") >= 0)


def test_completed(status, sequence):
    return (sequence > 0 and quiet(status)
            and number(status, "Test sequence") == sequence
            and status.get("Test state") == "COMPLETED")


def command_confirmed(status, sequence, command):
    return (sequence > 0 and quiet(status)
            and number(status, "Accepted command sequence") == sequence
            and status.get("Last command") == command
            and status.get("Last command result") == "1"
            and status.get("Command observed") == "True")


def color_confirmed(status, sequence, color):
    value = str(color)
    return (command_confirmed(status, sequence, "color")
            and status.get("Requested color confirmed") == "True"
            and all(status.get(key) == value for key in
                    ("requested_color_code", "acknowledged_color_code", "color_code")))


def mask_confirmed(status, sequence, mask):
    value = str(mask)
    return (command_confirmed(status, sequence, "mask")
            and status.get("Requested mask confirmed") == "True"
            and status.get("Mode") == ("EXPRESSION" if mask else "IDLE")
            and status.get("Animation armed") == "False"
            and all(status.get(key) == value for key in
                    ("Requested mask", "Acknowledged mask", "Manual mask", "Active mask")))


def disarm_confirmed(status, sequence):
    return (command_confirmed(status, sequence, "disarm")
            and status.get("Animation armed") == "False"
            and status.get("Animation lease") == "False"
            and status.get("Watchdog expired") == "False"
            and status.get("Mode") in {"IDLE", "EXPRESSION"})


def response_sequence(message):
    # The V3 test service returns the sequence allocated under the arbiter lock.
    _, separator, value = message.rpartition("; sequence=")
    if not separator or not value.isdecimal() or int(value) <= 0:
        raise RuntimeError("Missing or invalid accepted test sequence: " + message)
    return int(value)


def main():
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from qbo_msgs.msg import Mouth, Nose
    from qbo_msgs.srv import SetMouthAnimation, TestLeds
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import UInt8

    rclpy.init()
    node = rclpy.create_node("qboard2_ros_probe")
    statuses = {}
    stamps = {}

    def on_diag(msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        for status in msg.status:
            if status.hardware_id != "Qboard_5":
                continue
            for label in (NOSE, MOUTH):
                if status.name.endswith(label) and stamp > stamps.get(label, -1):
                    stamps[label] = stamp
                    statuses[label] = {kv.key: kv.value for kv in status.values}

    sub = node.create_subscription(DiagnosticArray, "/diagnostics", on_diag, 10)
    nose = node.create_publisher(Nose, PREFIX + "nose_ctrl/cmd_nose", 10)
    mouth = node.create_publisher(Mouth, PREFIX + "mouth_ctrl/cmd_mouth", 10)
    level = node.create_publisher(
        UInt8, PREFIX + "mouth_ctrl/animation_level",
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    arm = node.create_client(SetMouthAnimation, PREFIX + "mouth_ctrl/set_mouth_animation")
    alias = node.create_client(SetMouthAnimation, PREFIX + "audio_ctrl/set_mouth_animation")
    nose_test = node.create_client(TestLeds, PREFIX + "nose_ctrl/test_leds")
    mouth_test = node.create_client(TestLeds, PREFIX + "mouth_ctrl/test_leds")

    def state(label):
        return statuses.get(label, {})

    def wait(predicate, label, timeout=6.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.02)
        if not predicate():
            raise RuntimeError(label + ": " + str(statuses))
        print("PASS", label, flush=True)

    def call(client, request, expected=True):
        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("Service unavailable: " + client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
        if not future.done() or future.result() is None:
            raise RuntimeError("Service timeout")
        result = future.result()
        if result.success != expected:
            raise RuntimeError(str(result))
        print(client.srv_name, result.message, flush=True)
        return result

    def wait_quiet(label):
        # Both controller diagnostics and this process use the Jetson ROS clock.
        # Demand a publication generated after this wait started, not a queued
        # pre-command sample. Sequence checks below handle same-valued writes.
        after = node.get_clock().now().nanoseconds
        wait(lambda: stamps.get(label, -1) > after and quiet(state(label))
             and number(state(label), "Accepted command sequence") >= 0,
             label + " fresh and outside test")

    def next_command(label):
        sequence = number(state(label), "Accepted command sequence")
        if sequence < 0:
            raise RuntimeError("Missing command sequence: " + label)
        return sequence + 1

    def set_color(color, label):
        sequence = next_command(NOSE)
        msg = Nose()
        msg.color = color
        nose.publish(msg)
        wait(lambda: color_confirmed(state(NOSE), sequence, color), label)

    def set_mask(mask, label):
        sequence = next_command(MOUTH)
        msg = Mouth()
        msg.mouth_image = [bool(mask & (1 << (23-i))) for i in range(20)]
        mouth.publish(msg)
        wait(lambda: mask_confirmed(state(MOUTH), sequence, mask), label)

    def disarm(client, label):
        sequence = next_command(MOUTH)
        call(client, SetMouthAnimation.Request(enable=False))
        wait(lambda: disarm_confirmed(state(MOUTH), sequence), label)

    def test(client, label, conflict_client, conflict_request):
        previous = number(state(label), "Test sequence")
        result = call(client, TestLeds.Request())
        sequence = response_sequence(result.message)
        if sequence != previous + 1:
            raise RuntimeError("Unexpected test sequence (exclusive bench required)")
        conflict = call(conflict_client, conflict_request, expected=False)
        if not conflict.message.endswith(": -12"):
            raise RuntimeError("Expected arbitration conflict (-12): " + conflict.message)
        wait(lambda: test_completed(state(label), sequence),
             label + " test completed; sequence=" + str(sequence))

    def run_levels(seconds, pattern):
        end = time.monotonic() + seconds
        i = 0
        while time.monotonic() < end:
            start = time.monotonic()
            msg = UInt8()
            msg.data = pattern[(i // 5) % len(pattern)]
            level.publish(msg)
            i += 1
            while time.monotonic() - start < 0.04:
                rclpy.spin_once(node, timeout_sec=0.005)

    try:
        wait(lambda: nose.get_subscription_count() and
             mouth.get_subscription_count() and level.get_subscription_count(),
             "ROS endpoints")
        wait_quiet(NOSE)
        wait_quiet(MOUTH)
        disarm(alias, "disarmed")
        set_color(4, "nose green confirmed")
        set_mask(0xF80000, "top row confirmed")
        test(mouth_test, MOUTH, arm, SetMouthAnimation.Request(enable=True))
        test(nose_test, NOSE, nose_test, TestLeds.Request())
        set_mask(0, "mouth idle confirmed")

        before = number(state(MOUTH), "Accepted command sequence")
        call(arm, SetMouthAnimation.Request(enable=True))
        run_levels(2.0, [0, 1, 2, 3, 4, 3, 2, 1])
        speaking = state(MOUTH)
        if not (speaking.get("Feedback") == "Firmware sample"
                and speaking.get("Mode") == "SPEAKING"
                and speaking.get("Animation fresh") == "True"
                and number(speaking, "Accepted command sequence") > before + 1):
            raise RuntimeError("New speech levels not observed")
        print("PASS speaking mode; stopping level stream to exercise watchdog", flush=True)
        wait(lambda: quiet(state(MOUTH))
             and state(MOUTH).get("Watchdog expired") == "True"
             and state(MOUTH).get("Mode") == "IDLE"
             and state(MOUTH).get("Active mask") == "0"
             and state(MOUTH).get("Animation armed") == "False",
             "watchdog cleared mouth")
        expired_sequence = number(state(MOUTH), "Accepted command sequence")
        failures = number(state(MOUTH), "Host command failures")
        run_levels(1.2, [4])
        wait(lambda: quiet(state(MOUTH))
             and state(MOUTH).get("Animation armed") == "False"
             and state(MOUTH).get("Watchdog expired") == "True"
             and state(MOUTH).get("Last command") == "level"
             and state(MOUTH).get("Last command result") == "-14"
             and number(state(MOUTH), "Host command failures") > failures
             and number(state(MOUTH), "Accepted command sequence") == expired_sequence,
             "no automatic rearm")
        disarm(arm, "explicit stop clears expiry")
    finally:
        try:
            if not rclpy.ok():
                raise RuntimeError("ROS shut down before cleanup could be confirmed")
            # No level publisher timer remains active. Wait for any test to
            # finish before writing static outputs. If telemetry fails, still
            # try disarm once, but never claim that cleanup was confirmed.
            errors = []
            try:
                wait_quiet(MOUTH)
            except Exception as exc:
                errors.append(str(exc))
                try:
                    call(arm, SetMouthAnimation.Request(enable=False))
                except Exception as stop_exc:
                    errors.append(str(stop_exc))
            else:
                try:
                    disarm(arm, "cleanup disarm")
                    set_mask(0, "cleanup mouth off")
                except Exception as exc:
                    errors.append(str(exc))
            try:
                wait_quiet(NOSE)
                set_color(0, "cleanup nose off")
            except Exception as exc:
                errors.append(str(exc))
            if errors:
                raise RuntimeError("Cleanup not confirmed: " + "; ".join(errors))
            print("PASS cleanup outputs", flush=True)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
    # Do not advertise a successful bench when an exception or cleanup failed.
    print("PASS QBoard2 ROS phase 2B", flush=True)


if __name__ == "__main__":
    main()
