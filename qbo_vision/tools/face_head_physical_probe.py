#!/usr/bin/env python3
"""Passive bench observer: no publishers, service calls, image or identity storage."""
import argparse
import collections
import json
import math
import statistics
import time

AXES = ("head_pan_joint", "head_tilt_joint")
BOUNDS = dict(zip(AXES, ((-0.70, 0.70), (-0.35, 0.25))))
MAX_SPEED = 0.30
TOL = 1e-6


def summary(values):
    return {"count": len(values), "min": min(values, default=None),
            "median": statistics.median(values) if values else None,
            "max": max(values, default=None)}


def diagnostic_level(value):
    """Humble represents diagnostic_msgs/DiagnosticStatus.level as one byte."""
    if isinstance(value, (bytes, bytearray)) and len(value) == 1:
        value = value[0]
    if type(value) is not int or not 0 <= value <= 3:
        raise ValueError("invalid diagnostic level")
    return value


def sample(name, position, velocity, complete):
    if (not name or len(set(name)) != len(name) or
            len(position) != len(name) or
            len(velocity) not in ((0, len(name)) if complete else (len(name),)) or
            not all(math.isfinite(x) for x in (*position, *velocity)) or
            not set(name).issubset(AXES) or (complete and set(name) != set(AXES))):
        raise ValueError("invalid joint vector")
    return {n: (position[i], velocity[i] if velocity else None)
            for i, n in enumerate(name)}


class Bench:
    def __init__(self):
        self.errors = collections.Counter()
        self.states = collections.Counter()
        self.feedback_age = []
        self.feedback_times = []
        self.command_times = []
        self.commands = {n: [] for n in AXES}
        self.positions = {n: [] for n in AXES}
        self.speeds = {n: [] for n in AXES}
        self.last_position = {}
        self.goal_delta = {n: [] for n in AXES}
        self.base_messages = 0
        self.outside_goals = []
        self.last_feedback_stamp = None
        self.last_command_stamp = None

    def feedback(self, name, position, velocity, stamp, now, arrival):
        try:
            values = sample(name, position, velocity, True)
            age = now-stamp
            if (stamp <= 0 or not -0.05 <= age <= 0.25 or
                    self.last_feedback_stamp is not None and stamp <= self.last_feedback_stamp):
                raise ValueError("feedback stamp")
        except ValueError as exc:
            self.errors[str(exc)] += 1
            return
        self.last_feedback_stamp = stamp
        self.feedback_times.append(arrival)
        self.feedback_age.append(age*1000)
        for n, (p, v) in values.items():
            self.positions[n].append(p)
            lo, hi = BOUNDS[n]
            if not lo-0.01 <= p <= hi+0.01:
                self.errors["feedback outside bench window"] += 1
            self.last_position[n] = (p, arrival)
            if v is not None:
                self.speeds[n].append(abs(v))

    def command(self, name, position, velocity, stamp, now, arrival):
        self.command_times.append(arrival)
        try:
            values = sample(name, position, velocity, False)
            if (stamp <= 0 or not -0.05 <= now-stamp <= 0.25 or
                    self.last_command_stamp is not None and stamp < self.last_command_stamp):
                raise ValueError("command stamp")
        except ValueError as exc:
            self.errors[str(exc)] += 1
            return
        self.last_command_stamp = stamp
        for n, (p, v) in values.items():
            self.commands[n].append(v)
            if not 0 < v <= MAX_SPEED+TOL:
                self.errors["command speed outside bench"] += 1
            # Command envelope is strict even though encoder samples have
            # a tolerance. Preserve evidence of every out-of-window goal.
            lo, hi = BOUNDS[n]
            if not lo-TOL <= p <= hi+TOL:
                self.errors["goal outside bench"] += 1
                self.outside_goals.append({"axis": n, "position_rad": p,
                    "speed_rad_s": v, "source_stamp_s": stamp,
                    "last_feedback_rad": self.last_position.get(n, (None, None))[0]})
            if n in self.last_position and arrival-self.last_position[n][1] <= 0.25:
                self.goal_delta[n].append(abs(p-self.last_position[n][0]))
            else:
                self.errors["no recent feedback observed for command"] += 1

    def report(self, start, end, mode):
        errors = self.errors.copy()
        gaps = [b-a for a,b in zip(self.feedback_times, self.feedback_times[1:])]
        if self.feedback_times:
            gaps += [self.feedback_times[0]-start, end-self.feedback_times[-1]]
            if max(gaps) > 0.25:
                errors["feedback arrival gap >250ms"] += 1
        else:
            errors["no feedback"] += 1
        if self.base_messages:
            errors["unexpected base message"] += self.base_messages
        if mode == "idle" and self.command_times:
            errors["unexpected head command"] += len(self.command_times)
        if mode == "tracking" and (not self.command_times or not self.states[3]):
            errors["no observed tracking motion"] += 1
        axes = {}
        for n in AXES:
            p = self.positions[n]
            axes[n] = {"position_rad": summary(p),
                       "span_rad": max(p)-min(p) if p else None,
                       "actual_abs_speed_rad_s": summary(self.speeds[n]),
                       "requested_speed_rad_s": summary(self.commands[n]),
                       "goal_delta_from_recent_feedback_rad": summary(self.goal_delta[n])}
        return {"mode": mode, "seconds": end-start, "feedback": len(self.feedback_times),
                "feedback_age_ms": summary(self.feedback_age),
                "feedback_gap_ms": summary([g*1000 for g in gaps]),
                "head_messages": len(self.command_times), "base_messages": self.base_messages,
                "command_interval_ms": summary([(b-a)*1000 for a,b in
                    zip(self.command_times, self.command_times[1:])]),
                "tracker_states": dict(self.states), "axes": axes,
                "outside_goals": self.outside_goals,
                "errors": dict(errors), "pass_observed_contract": not errors}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--mode", choices=("idle", "tracking", "observe"), default="observe")
    args = parser.parse_args()
    if not 1 <= args.seconds <= 120:
        parser.error("seconds must be 1..120")
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Twist
    from qbo_msgs.msg import FaceObservation
    from diagnostic_msgs.msg import DiagnosticArray

    rclpy.init()
    node = Node("qbo_head_physical_probe")
    bench = Bench()
    warmup = Bench()
    latest_diag = {}
    first_diag = {}
    active = False

    def joint(msg, command=False):
        if not active and command:
            return
        target = bench if active else warmup
        callback = target.command if command else target.feedback
        callback(msg.name, msg.position, msg.velocity,
                 msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                 node.get_clock().now().nanoseconds/1e9, time.monotonic())

    def base(_):
        if active:
            bench.base_messages += 1

    def face(msg):
        if active:
            bench.states[msg.tracking_state] += 1

    def diag(msg):
        for s in msg.status:
            if s.name in ("face_follower", "face_tracker") or "dynamixel" in s.name.lower():
                try:
                    level = diagnostic_level(s.level)
                except ValueError:
                    (bench if active else warmup).errors["invalid diagnostic level"] += 1
                    continue
                record = {"level": level, "message": s.message,
                          "values": {v.key: v.value for v in s.values}}
                latest_diag[s.name] = record
                if active:
                    first_diag.setdefault(s.name, record)

    qos = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT)
    reliable = QoSProfile(depth=30, reliability=ReliabilityPolicy.RELIABLE)
    feedback_topic = "/vision_bench/joint_states"
    command_topic = "/vision_bench/cmd_joints"
    base_topic = "/vision_bench/cmd_vel"
    node.create_subscription(JointState, feedback_topic, joint, qos)
    node.create_subscription(JointState, command_topic, lambda m: joint(m, True), reliable)
    node.create_subscription(Twist, base_topic, base, reliable)
    node.create_subscription(FaceObservation, "/qbo_face_tracking/face_observation", face, reliable)
    node.create_subscription(DiagnosticArray, "/diagnostics", diag, qos)

    def graph():
        return {topic: [e.node_name for e in node.get_publishers_info_by_topic(topic)]
                for topic in (feedback_topic, command_topic, base_topic)}

    def valid_graph(g):
        return (g[feedback_topic] == ["qbo_dynamixel"] and
                g[command_topic] == ["qbo_face_following"] and
                g[base_topic] == ["qbo_face_following"] and
                [e.node_name for e in node.get_subscriptions_info_by_topic(command_topic)
                 if e.node_name != node.get_name()] == ["qbo_dynamixel"] and
                all(e.node_name == node.get_name()
                    for e in node.get_subscriptions_info_by_topic(base_topic)))

    try:
        until = time.monotonic()+3
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        initial_graph = graph()
        if not valid_graph(initial_graph):
            print(json.dumps({"error": "unexpected bench graph", "publishers": initial_graph}, indent=2))
            return 1
        first_diag.update(latest_diag)
        bench.last_position = dict(warmup.last_position)
        if warmup.errors["invalid diagnostic level"]:
            bench.errors["invalid diagnostic level"] += warmup.errors["invalid diagnostic level"]
        start = time.monotonic()
        active = True
        while time.monotonic()-start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = time.monotonic()
        active = False
        final_graph = graph()
        if not valid_graph(final_graph):
            bench.errors["bench graph changed"] += 1
        for snapshot in (first_diag, latest_diag):
            follower = snapshot.get("face_follower", {}).get("values", {})
            if follower.get("Base enabled") != "false" or follower.get("Search enabled") != "false":
                bench.errors["missing follower diagnostic or base/search not disabled"] += 1
            if args.mode == "idle" and follower.get("Head enabled") != "false":
                bench.errors["idle mode head not disabled"] += 1
        result = bench.report(start, end, args.mode)
        result.update(graph_start=initial_graph, graph_end=final_graph,
                      diagnostics_start=first_diag, diagnostics_end=latest_diag)
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0 if result["pass_observed_contract"] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
