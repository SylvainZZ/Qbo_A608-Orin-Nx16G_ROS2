#!/usr/bin/env python3
"""2B.2 synthetic contract and angular motion probe; all I/O must be remapped to /follower_audit."""
import argparse
import math
import time

import rclpy
from builtin_interfaces.msg import Time
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from qbo_msgs.msg import FaceObservation, FollowerStatus
from qbo_msgs.srv import SetFollowerStatus
from sensor_msgs.msg import CameraInfo, JointState

PREFIX = "/follower_audit"
FOLLOWER = "qbo_face_following"
FRAME = "audit_camera"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fluidity", action="store_true", help="require 2B.4B candidate and exercise timing")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("face_follower_ros_probe")
    heads, bases, statuses, diagnostics = [], [], [], []
    head_sub = node.create_subscription(JointState, PREFIX + "/cmd_joints", heads.append, 10)
    base_sub = node.create_subscription(Twist, PREFIX + "/cmd_vel", bases.append, 10)
    status_sub = node.create_subscription(FollowerStatus, PREFIX + "/status", statuses.append, 10)
    diag_sub = node.create_subscription(DiagnosticArray, PREFIX + "/diagnostics", diagnostics.append, 10)
    obs_pub = node.create_publisher(FaceObservation, PREFIX + "/face_observation", 1)
    joint_pub = node.create_publisher(JointState, PREFIX + "/joint_states", 1)
    camera_pub = node.create_publisher(CameraInfo, PREFIX + "/camera_info", 1)
    cli = node.create_client(SetFollowerStatus, PREFIX + "/set_follower_status")
    count = 0

    def stamp(offset=0.0):
        ns = node.get_clock().now().nanoseconds + int(offset * 1e9)
        return Time(sec=ns // 10**9, nanosec=ns % 10**9)

    joint_positions = [-0.1, 0.2]

    def joints(kind="complete"):
        m = JointState()
        m.header.stamp = stamp()
        m.header.frame_id = "head"
        m.name = ["head_tilt_joint", "head_pan_joint"]
        m.position = list(joint_positions)
        if kind == "partial":
            m.name = ["head_pan_joint"]
            m.position = [0.2]
        elif kind == "nonfinite":
            m.position[0] = float("nan")
        elif kind == "old":
            m.header.stamp = stamp(-1)
        joint_pub.publish(m)

    def camera(valid=True):
        m = CameraInfo()
        m.header.stamp = stamp()
        m.header.frame_id = FRAME
        m.width, m.height = 640, 480
        m.p = [462.0 if valid else 0.0, 0.0, 290.0, 0.0,
               0.0, 463.0, 210.0, 0.0, 0.0, 0.0, 1.0, 0.0]
        camera_pub.publish(m)

    def obs(state=3, track=1, offset=0.0, bad=None, exact_stamp=None, center=(400., 300.)):
        m = FaceObservation()
        m.tracking_state = state
        if state != 0:
            m.header.stamp = exact_stamp if exact_stamp is not None else stamp(offset)
            m.header.frame_id = FRAME
            m.image_width, m.image_height = 640, 480
            if state == 3:
                m.face_id, m.track_id = track, track
                m.x, m.y, m.width, m.height = center[0]-40., center[1]-50., 80., 100.
                m.center_x, m.center_y, m.distance = center[0], center[1], 1.2
                m.faces_detected = 1
        if bad == "nan":
            m.distance = float("nan")
        elif bad == "frame":
            m.header.frame_id = "other"
        elif bad == "size":
            m.image_height = 720
        elif bad == "id":
            m.track_id = 0
        elif bad == "geometry":
            m.center_x = 410.
        obs_pub.publish(m)
        return m.header.stamp

    def pump(seconds=0.12, feedback=True, faces=False, track=1, center=(400., 300.)):
        end = time.monotonic() + seconds
        next_tick = 0.0
        while time.monotonic() < end and rclpy.ok():
            if time.monotonic() >= next_tick:
                if feedback:
                    joints()
                if faces:
                    obs(track=track, center=center)
                next_tick = time.monotonic() + 0.04
            rclpy.spin_once(node, timeout_sec=0.01)

    def check(value, label):
        nonlocal count
        if not value:
            raise RuntimeError(label)
        count += 1
        print("PASS", label)

    def idle():
        return bool(statuses and statuses[-1].tracking_state == 0
                    and statuses[-1].face_distance == 0.0
                    and statuses[-1].face_x == 0.0
                    and statuses[-1].face_y == 0.0
                    and statuses[-1].face_z == 0.0)

    def is_hold(m):
        expected = {"head_pan_joint": 0.2, "head_tilt_joint": -0.1}
        return bool(m.name and len(m.name) == len(m.position) == len(m.velocity)
                    and all(n in expected and abs(p - expected[n]) < 1e-5
                            and abs(v - 0.2) < 1e-5
                            for n, p, v in zip(m.name, m.position, m.velocity)))

    def zero(m):
        return all(getattr(v, axis) == 0.0 for v in (m.linear, m.angular)
                   for axis in ("x", "y", "z"))

    def establish(track=1):
        pump(0.28, feedback=True, faces=True, track=track)
        if not statuses or statuses[-1].tracking_state != 2 or not heads or is_hold(heads[-1]):
            raise RuntimeError("active tracking command not established")

    def capabilities(head, base):
        f = cli.call_async(SetFollowerStatus.Request(
            enable_head_movement=head, enable_base_rotation=base))
        deadline = time.monotonic() + 3
        while not f.done() and time.monotonic() < deadline:
            pump(0.04)
        if not f.done() or f.result() is None or not f.result().success:
            raise RuntimeError("capability service failed")
        pump(0.08)

    def invalidate_then_check(trigger, label, base=False):
        h, b = len(heads), len(bases)
        trigger()
        pump()
        check(idle() and len(heads) == h + 1 and is_hold(heads[-1])
              and (not base or (len(bases) == b + 1 and zero(bases[-1]))), label)
        h, b = len(heads), len(bases)
        pump(0.15)
        check((len(heads), len(bases)) == (h, b), label + " one-shot")

    try:
        # Never inject observations until the intended isolated graph is visible.
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (cli.service_is_ready() and obs_pub.get_subscription_count() > 0
                    and joint_pub.get_subscription_count() > 0
                    and camera_pub.get_subscription_count() > 0
                    and node.count_publishers(PREFIX + "/cmd_joints") == 1
                    and node.count_publishers(PREFIX + "/cmd_vel") == 1):
                break
        else:
            raise RuntimeError("isolated ROS graph unavailable")

        for topic in ("/cmd_joints", "/qbo_arduqbo/base_ctrl/cmd_vel"):
            if any(info.node_name == FOLLOWER for info in node.get_publishers_info_by_topic(topic)):
                raise RuntimeError("follower publishes on real actuator topic; abort")
        for topic in (PREFIX + "/cmd_joints", PREFIX + "/cmd_vel"):
            # Only the probe itself may subscribe to synthetic command outputs.
            if any(info.node_name != node.get_name() for info in node.get_subscriptions_info_by_topic(topic)):
                raise RuntimeError("unexpected consumer of isolated commands; abort")
        check(True, "isolated graph and actuator remaps")
        pump(0.12, feedback=False)
        obs()
        pump(0.1, feedback=False)
        check(not heads and not bases and idle(), "startup without calibration or feedback")
        camera()
        pump(0.12, feedback=False)
        obs()
        pump(0.1, feedback=False)
        check(not heads and not bases, "calibration alone does not move")
        joints("partial")
        obs()
        pump(0.1, feedback=False)
        check(not heads and not bases, "incomplete feedback does not move")

        establish()
        m = heads[-1]
        check(m.name == ["head_pan_joint", "head_tilt_joint"]
              and all(math.isfinite(v) and v > 0 for v in m.velocity)
              and all(abs(v - e) < 1e-5 for v, e in zip(m.velocity, (0.4*math.atan2(110., 462.), 0.5*math.atan2(90., 463.))))
              and not bases, "valid face uses configured gains, positive velocity, no base")
        invalidate_then_check(lambda: obs(state=0), "state 0 invalidates immediately")
        for state in (1, 2):
            h, b = len(heads), len(bases)
            obs(state=state)
            pump(0.12)
            check(statuses[-1].tracking_state == 1 and statuses[-1].face_distance == 0
                  and (len(heads), len(bases)) == (h, b), f"state {state} no scan by default")

        for label, kwargs in (
                ("old observation", {"offset": -1}),
                ("future observation", {"offset": 1}),
                ("invalid frame", {"bad": "frame"}),
                ("invalid dimensions", {"bad": "size"}),
                ("invalid track ID", {"bad": "id"}),
                ("nonfinite distance", {"bad": "nan"}),
                ("inconsistent geometry", {"bad": "geometry"}),
                ("unknown state", {"state": 9})):
            establish()
            invalidate_then_check(lambda kw=kwargs: obs(**kw), label)

        establish()
        s = obs()
        pump()
        invalidate_then_check(lambda: obs(exact_stamp=s), "duplicate observation")
        establish()
        invalidate_then_check(lambda: obs(offset=-0.08), "non-monotonic observation")
        establish()
        h, b = len(heads), len(bases)
        obs(track=2)
        pump()
        check(idle() and len(heads) == h + 1 and is_hold(heads[-1]) and len(bases) == b,
              "direct target change holds before new command")
        establish(track=2)
        check(statuses[-1].tracking_state == 2, "next fresh sample may start new target")

        h = len(heads)
        pump(0.65)
        check(idle() and len(heads) == h + 1 and is_hold(heads[-1]), "observation silence watchdog")
        h = len(heads)
        pump(0.20)
        check(len(heads) == h, "watchdog hold is one-shot")

        establish()
        h = len(heads)
        joints("nonfinite")
        pump(0.10, feedback=False)
        check(idle() and len(heads) == h, "invalid feedback inhibits without stale hold")
        establish()
        h = len(heads)
        pump(0.45, feedback=False)
        check(idle() and len(heads) == h, "feedback silence inhibits without stale hold")
        pump(0.15)
        check(len(heads) == h, "feedback recovery alone cannot move")

        establish()
        invalidate_then_check(lambda: camera(False), "invalid calibration invalidates")
        h = len(heads)
        obs()
        pump()
        check(len(heads) == h and idle(), "no movement without valid calibration")
        camera()
        pump()
        establish()
        capabilities(False, False)
        check(idle() and is_hold(heads[-1]), "disable service releases head command")
        h, b = len(heads), len(bases)
        pump(0.20, faces=True)
        check((len(heads), len(bases)) == (h, b), "disabled capabilities do not command")
        capabilities(True, True)
        h, b = len(heads), len(bases)
        pump(0.15)
        check((len(heads), len(bases)) == (h, b), "reenable requires fresh observation")
        establish()
        check(len(bases) > b and bases[-1].linear.x == 0.0 and bases[-1].angular.z > 0.0,
              "isolated base rotation only")
        invalidate_then_check(lambda: obs(state=0), "loss stops owned base", base=True)

        establish()
        h, b = len(heads), len(bases)
        pump(0.40, feedback=False, faces=True)
        check(idle() and len(bases) > b and zero(bases[-1])
              and len(heads) >= h and not is_hold(heads[-1]),
              "missing joint feedback stops base, no stale head hold")
        # No head/base commands after both capabilities are disabled.
        capabilities(False, False)
        h, b = len(heads), len(bases)
        pump(0.3, faces=True)
        check((len(heads), len(bases)) == (h, b), "final no motion")
        pump(1.05)
        check(any(s.name == "face_follower" for a in diagnostics for s in a.status),
              "follower diagnostics present")
        print(f"PASS phase 2B.1 regression: {count} ROS checks")
        before_motion = count

        # Head only from here. The principal point deliberately differs from
        # the image midpoint; head feedback remains exactly fixed.
        capabilities(True, False)
        h, b = len(heads), len(bases)
        pump(0.26, faces=True, center=(290., 210.))
        check((len(heads), len(bases)) == (h, b) and statuses[-1].tracking_state == 2,
              "calibrated optical center generates no command")

        def axis_commands(messages, name):
            return [(m.header.stamp.sec + m.header.stamp.nanosec/1e9, p, v)
                    for m in messages for n, p, v in zip(m.name, m.position, m.velocity)
                    if n == name]

        obs(state=0)
        pump()
        h = len(heads)
        pump(0.72, faces=True, center=(570., 300.))
        commands = heads[h:]
        pan = axis_commands(commands, "head_pan_joint")
        tilt = axis_commands(commands, "head_tilt_joint")
        check(len(pan) >= 4 and len(tilt) >= 4 and all(p < .2 for _, p, _ in pan)
              and all(p > -.1 for _, p, _ in tilt), "angular signs and independent axes")
        check(abs(pan[0][2]-.08) < .003 and pan[-1][2] > pan[0][2]+.06
              and all(0 < v <= .8 for _, _, v in pan), "initial ramp and speed bounds")
        gaps = [b[0]-a[0] for a, b in zip(pan, pan[1:])]
        check(all(dt >= .060 for dt in gaps) and all(
            -.02 <= q[2]-p[2] <= 1.2*(q[0]-p[0])+.02
            for p, q in zip(pan, pan[1:])), "command cadence and acceleration envelope")
        print(f"Motion profile: pan {len(pan)} commands, "
              f"first/max rad/s {pan[0][2]:.3f}/{max(v for _,_,v in pan):.3f}, "
              f"min interval ms {min(gaps)*1000:.2f}")

        h = len(heads)
        pump(0.30, faces=True, center=(290., 300.))
        pan = axis_commands(heads[h:], "head_pan_joint")
        tilt = axis_commands(heads[h:], "head_tilt_joint")
        check(len(pan) == 1 and abs(pan[0][1]-.2)<1e-5
              and abs(pan[0][2]-.2)<1e-5 and len(tilt)>=2,
              "centered pan holds once while tilt continues")
        h = len(heads)
        pump(0.26, faces=True, center=(302., 300.))
        check(not axis_commands(heads[h:], "head_pan_joint"),
              "pan hysteresis rejects small jitter")

        h = len(heads)
        pump(0.30, faces=True, center=(180., 300.))
        pan = axis_commands(heads[h:], "head_pan_joint")
        check(bool(pan) and all(p>.2 for _,p,_ in pan), "pan reenters out of deadband")
        h = len(heads)
        pump(0.36, faces=True, center=(500., 300.))
        pan = axis_commands(heads[h:], "head_pan_joint")
        check(len(pan)>=2 and abs(pan[0][1]-.2)<1e-5 and abs(pan[0][2]-.2)<1e-5
              and all(p<.2 for _,p,_ in pan[1:]), "direction reversal holds before moving")
        h = len(heads)
        pump(0.30, faces=True, center=(290., 210.))
        check(len(heads)==h+1 and is_hold(heads[-1]) and len(heads[-1].name)==2,
              "both centered axes release together in one message")
        h = len(heads)
        pump(0.25, faces=True, center=(290., 210.))
        check(len(heads)==h and len(bases)==b, "centered idle has no repeated head or base command")
        capabilities(False, False)
        pump(0.3)
        check(idle(), "motion test ends inhibited")
        print(f"PASS phase 2B.2: {count-before_motion} motion checks; {count} ROS checks total")
        before_limits=count
        # Both release paths use the configured command envelope, not the
        # raw feedback when just outside it. Synthetic only, normal YAML.
        capabilities(True, False)
        establish()
        joint_positions[:] = [-.505, 1.225]
        pump(.06)
        h=len(heads)
        pump(.26, faces=True, center=(290., 210.))
        def bounded_hold(m):
            expected={"head_pan_joint":1.22,"head_tilt_joint":-.5}
            return len(m.name)==2 and all(abs(p-expected[n])<1e-5 and abs(v-.2)<1e-5
                for n,p,v in zip(m.name,m.position,m.velocity))
        check(len(heads)==h+1 and bounded_hold(heads[-1]),
              "centered hold clamps both axes")
        joint_positions[:]=[-.1,.2]
        establish()
        joint_positions[:]=[-.505,1.225]
        pump(.06)
        h=len(heads)
        obs(state=0)
        pump(.12)
        check(len(heads)==h+1 and bounded_hold(heads[-1]),
              "invalidation hold clamps both axes")
        h=len(heads)
        pump(.15)
        check(len(heads)==h,"bounded invalidation hold one-shot")
        joint_positions[:]=[-.68,1.4]
        h=len(heads)
        pump(.30,faces=True,center=(400.,300.))
        check(len(heads)==h,"far outside feedback does not start tracking")
        joint_positions[:]=[-.1,.2]
        establish()
        check(bool(heads) and not is_hold(heads[-1]),"fresh in-window feedback permits tracking")
        capabilities(False,False)
        pump(.2)
        check(idle(),"limit test ends inhibited")
        print(f"PASS phase 2B.3: {count-before_limits} limit checks; {count} ROS checks total")
        if args.fluidity:
            before_fluidity = count
            def fluidity_diag():
                return next(({v.key: v.value for v in s.values}
                             for a in reversed(diagnostics) for s in a.status
                             if s.name == "face_follower"), {})
            pump(1.1)
            previous = fluidity_diag()
            check(previous.get("head_fluidity_enabled") == "true",
                  "candidate startup policy confirmed")
            capabilities(True, False)
            establish()
            # One fresh accepted observation after a short irregular gap.
            # No camera / servo is connected to this synthetic graph.
            obs()
            pump(.16)
            h = len(heads)
            obs()
            pump(.03)
            check(len(heads) == h+1 and not is_hold(heads[-1]) and
                  all(v > 0 for v in heads[-1].velocity),
                  "short irregular cadence preserves approach")
            # A real >200 ms gap still supersedes the moving positional
            # goal on the next fresh input, before the 500 ms lease timeout.
            pump(.24)
            h = len(heads)
            obs()
            pump(.03)
            check(len(heads) == h+1 and is_hold(heads[-1]),
                  "real observation gap holds both axes")
            pump(.08)
            h = len(heads)
            obs()
            pump(.04)
            check(len(heads) == h+1 and not is_hold(heads[-1]),
                  "fresh sample restarts after real gap")
            capabilities(False, False)
            pump(1.1)
            latest = fluidity_diag()
            check(int(latest.get("Head timing rebases", "-1")) >
                  int(previous.get("Head timing rebases", "-1")) and
                  int(latest.get("Head control gaps", "-1")) >
                  int(previous.get("Head control gaps", "-1")),
                  "candidate distinguishes timing rebase and hard gap")
            check(idle() and latest.get("Head enabled") == "false" and
                  latest.get("Head owned") == "false" and latest.get("Base owned") == "false",
                  "candidate test ends inhibited")
            print(f"PASS phase 2B.4B: {count-before_fluidity} checks; {count} ROS checks total")
    finally:
        # Isolated graph only; no physical cleanup command.
        for sub in (head_sub, base_sub, status_sub, diag_sub):
            node.destroy_subscription(sub)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
