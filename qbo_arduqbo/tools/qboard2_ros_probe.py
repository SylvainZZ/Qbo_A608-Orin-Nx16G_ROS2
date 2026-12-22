"""Phase 2B bench: run only with the isolated QBoard2 V3 manager."""
import time

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from qbo_msgs.msg import Mouth, Nose
from qbo_msgs.srv import SetMouthAnimation, TestLeds
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt8

PREFIX = "/qbo_arduqbo/"


def main():
    rclpy.init()
    node = rclpy.create_node("qboard2_ros_probe")
    statuses = {}

    def on_diag(msg):
        for status in msg.status:
            for label in ("Nose Status", "Mouth Status"):
                if status.name.endswith(label):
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

    def field(label, key, value):
        return statuses.get(label, {}).get(key) == value

    def send_mask(mask):
        msg = Mouth()
        msg.mouth_image = [bool(mask & (1 << (23-i))) for i in range(20)]
        mouth.publish(msg)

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
        call(alias, SetMouthAnimation.Request(enable=False))
        wait(lambda: field("Mouth Status", "Animation armed", "False"), "disarmed")
        msg = Nose()
        msg.color = 4
        nose.publish(msg)
        wait(lambda: field("Nose Status", "Requested color confirmed", "True") and
             field("Nose Status", "color_code", "4"), "nose green confirmed")
        send_mask(0xF80000)
        wait(lambda: field("Mouth Status", "Requested mask confirmed", "True") and
             field("Mouth Status", "Active mask", str(0xF80000)), "top row confirmed")
        call(mouth_test, TestLeds.Request())
        call(arm, SetMouthAnimation.Request(enable=True), expected=False)
        wait(lambda: field("Mouth Status", "Test state", "COMPLETED"), "mouth test completed")
        call(nose_test, TestLeds.Request())
        call(nose_test, TestLeds.Request(), expected=False)
        wait(lambda: field("Nose Status", "Test state", "COMPLETED"), "nose test completed")
        # Clear mask before speech so explicit stop leaves the mouth dark.
        send_mask(0)
        wait(lambda: field("Mouth Status", "Active mask", "0"), "mouth idle")
        call(arm, SetMouthAnimation.Request(enable=True))
        run_levels(2.0, [0, 1, 2, 3, 4, 3, 2, 1])
        if not field("Mouth Status", "Mode", "SPEAKING"):
            raise RuntimeError("Speech mode not observed")
        print("PASS speaking mode; stopping level stream to exercise watchdog", flush=True)
        wait(lambda: field("Mouth Status", "Watchdog expired", "True") and
             field("Mouth Status", "Active mask", "0"), "watchdog cleared mouth")
        run_levels(1.2, [4])
        wait(lambda: field("Mouth Status", "Animation armed", "False") and
             field("Mouth Status", "Last command result", "-14"), "no automatic rearm")
        call(arm, SetMouthAnimation.Request(enable=False))
        wait(lambda: field("Mouth Status", "Watchdog expired", "False"), "explicit stop clears expiry")
        print("PASS QBoard2 ROS phase 2B", flush=True)
    finally:
        if rclpy.ok():
            try:
                call(arm, SetMouthAnimation.Request(enable=False))
                # After the disarm status is available, restore dark static outputs.
                wait(lambda: field("Mouth Status", "Animation armed", "False"), "cleanup disarm")
                send_mask(0)
                off = Nose()
                off.color = 0
                nose.publish(off)
                wait(lambda: field("Nose Status", "color_code", "0") and
                     field("Mouth Status", "Active mask", "0"), "cleanup outputs")
            except Exception as exc:
                print("Cleanup not confirmed:", exc, flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
