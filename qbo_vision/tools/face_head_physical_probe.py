#!/usr/bin/env python3
"""Passive bench observer: no publishers, service calls, image or identity storage."""
import argparse
import collections
import json
import math
import statistics
import sys
import time

from face_head_dynamic_analysis import calibration, optical_errors, dynamic_summary

AXES = ("head_pan_joint", "head_tilt_joint")
BOUNDS = dict(zip(AXES, ((-0.70, 0.70), (-0.35, 0.25))))
MAX_SPEED = 0.30
TOL = 1e-6
FEEDBACK_TOL = 0.01
# Hard ceiling for this supervised bench; do not infer hardware clearance.
BENCH_CEILING = dict(zip(AXES, ((-0.70, 0.70), (-0.48, 0.25))))
PROFILE_KEYS = ("head_pan_min_rad", "head_pan_max_rad",
                "head_tilt_min_rad", "head_tilt_max_rad", "head_max_speed")
TRACE_LIMIT = 20000


def profile_from_params(params):
    values = {}
    for key in PROFILE_KEYS:
        value = params.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError(f"invalid or missing {key}")
        values[key] = float(value)
    bounds = dict(zip(AXES, ((values[PROFILE_KEYS[0]], values[PROFILE_KEYS[1]]),
                            (values[PROFILE_KEYS[2]], values[PROFILE_KEYS[3]]))))
    for axis, (lo, hi) in bounds.items():
        low, high = BENCH_CEILING[axis]
        if not low <= lo < hi <= high:
            raise ValueError(f"{axis} outside supervised bench ceiling")
    if not 0 < values["head_max_speed"] <= MAX_SPEED:
        raise ValueError("speed outside supervised bench ceiling")
    policy = params.get("head_fluidity_enabled", False)
    if type(policy) is not bool:
        raise ValueError("invalid head_fluidity_enabled")
    # Require explicit runtime policy on a candidate profile. Legacy
    # profiles keep compatibility with previously captured diagnostics.
    if "head_fluidity_enabled" in params:
        values["head_fluidity_enabled"] = policy
    return values, bounds


def load_profile(path):
    # ROS Humble already provides PyYAML; no change to the robot environment.
    import yaml
    with open(path, encoding="utf-8") as handle:
        try:
            doc = yaml.safe_load(handle)
        except yaml.YAMLError as exc:
            raise ValueError("invalid profile YAML") from exc
    try:
        params = doc["qbo_face_following"]["ros__parameters"]
        if not isinstance(params, dict):
            raise ValueError("invalid ROS parameters")
    except (TypeError, KeyError) as exc:
        raise ValueError("missing qbo_face_following ROS parameters") from exc
    return profile_from_params(params)


def profile_matches(values, expected):
    try:
        return all((values[k] == str(v).lower()) if type(v) is bool else
                   (math.isfinite(float(values[k])) and abs(float(values[k])-v) <= TOL)
                   for k, v in expected.items())
    except (KeyError, TypeError, ValueError):
        return False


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
    def __init__(self, bounds=None, max_speed=MAX_SPEED, trace=False, dynamic=False):
        self.bounds = dict(BOUNDS if bounds is None else bounds)
        self.max_speed = max_speed
        self.trace_enabled = trace or dynamic
        self.dynamic_enabled = dynamic
        self.trace_start = None
        self.traces = {k: [] for k in ("feedback", "command", "observation")}
        if dynamic:
            self.traces.update(follower=[], diagnostic=[])
        self.trace_dropped = collections.Counter()
        self.command_stamps = []
        self.combined_messages = 0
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

    def record(self, stream, arrival, stamp, **data):
        if not self.trace_enabled:
            return
        if self.trace_start is None:
            self.trace_start = arrival
        rows = self.traces[stream]
        if len(rows) >= TRACE_LIMIT:
            self.trace_dropped[stream] += 1
            return
        rows.append({"t_s": arrival-self.trace_start, "stamp_s": stamp, **data})

    def observation(self, state, stamp, now, arrival, center=None, optical_error=None):
        self.states[state] += 1
        # Geometry only, no images, landmark arrays or identity/track IDs.
        extra = {"optical_error_rad": optical_error} if self.dynamic_enabled else {}
        self.record("observation", arrival, stamp, state=state,
                    age_ms=(now-stamp)*1000, center_normalized=center, **extra)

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
        self.record("feedback", arrival, stamp, age_ms=age*1000, axes=values)
        for n, (p, v) in values.items():
            self.positions[n].append(p)
            lo, hi = self.bounds[n]
            if not lo-FEEDBACK_TOL <= p <= hi+FEEDBACK_TOL:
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
        self.command_stamps.append(stamp)
        if len(values) == 2:
            self.combined_messages += 1
        self.record("command", arrival, stamp, age_ms=(now-stamp)*1000, axes=values,
                    recent_feedback={n: {"position_rad": self.last_position[n][0],
                                         "arrival_age_s": arrival-self.last_position[n][1]}
                                     for n in values if n in self.last_position})
        for n, (p, v) in values.items():
            self.commands[n].append(v)
            if not 0 < v <= self.max_speed+TOL:
                self.errors["command speed outside bench"] += 1
            # Command envelope is strict even though encoder samples have
            # a tolerance. Preserve evidence of every out-of-window goal.
            lo, hi = self.bounds[n]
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
        result = {"mode": mode, "seconds": end-start, "feedback": len(self.feedback_times),
                "feedback_age_ms": summary(self.feedback_age),
                "feedback_gap_ms": summary([g*1000 for g in gaps]),
                "head_messages": len(self.command_times), "base_messages": self.base_messages,
                "command_interval_ms": summary([(b-a)*1000 for a,b in
                    zip(self.command_times, self.command_times[1:])]),
                "command_stamp_interval_ms": summary([(b-a)*1000 for a,b in
                    zip(self.command_stamps, self.command_stamps[1:])]),
                "combined_messages": self.combined_messages,
                "envelope": {"bounds_rad": self.bounds, "max_speed_rad_s": self.max_speed,
                             "feedback_tolerance_rad": FEEDBACK_TOL},
                "tracker_states": dict(self.states), "axes": axes,
                "outside_goals": self.outside_goals,
                "errors": dict(errors), "pass_observed_contract": not errors}
        if self.trace_enabled:
            result["trace"] = {**self.traces, "dropped": dict(self.trace_dropped),
                               "complete": not self.trace_dropped}
        if self.dynamic_enabled:
            result["dynamic"] = dynamic_summary(result["trace"], self.max_speed,
                                                self.bounds, end-start)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20)
    parser.add_argument("--mode", choices=("idle", "tracking", "observe"), default="observe")
    parser.add_argument("--profile", help="explicit physical-bench ROS YAML; checked against running follower")
    parser.add_argument("--trace", action="store_true", help="bounded timestamped geometry and joint samples")
    parser.add_argument("--dynamic", action="store_true",
                        help="additional passive optical, follower and diagnostic timeline")
    args = parser.parse_args()
    if args.dynamic and (not args.profile or args.mode != "tracking"):
        parser.error("--dynamic requires --profile and --mode tracking")
    expected, bounds = {}, BOUNDS
    if args.profile:
        try:
            expected, bounds = load_profile(args.profile)
        except (OSError, ValueError, ImportError) as exc:
            parser.error(str(exc))
    if args.dynamic and expected.get("head_fluidity_enabled") is not True:
        parser.error("--dynamic requires the validated fluidity candidate profile")
    max_speed = expected.get("head_max_speed", MAX_SPEED)
    if not 1 <= args.seconds <= 120:
        parser.error("seconds must be 1..120")
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState, CameraInfo
    from geometry_msgs.msg import Twist
    from qbo_msgs.msg import FaceObservation, FollowerStatus
    from diagnostic_msgs.msg import DiagnosticArray

    rclpy.init()
    node = Node("qbo_head_physical_probe")
    bench = Bench(bounds, max_speed, args.trace, args.dynamic)
    warmup = Bench(bounds, max_speed)
    latest_diag = {}
    first_diag = {}
    active = False
    camera_calibration = None

    def camera(msg):
        nonlocal camera_calibration
        camera_calibration = calibration(msg.header.frame_id, msg.width, msg.height, msg.p)

    def follower(msg):
        if active and args.dynamic:
            bench.record("follower", time.monotonic(),
                         msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                         state=int(msg.tracking_state),
                         head_enabled=bool(msg.head_movement_enabled),
                         base_enabled=bool(msg.base_rotation_enabled))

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
            center = None
            if msg.tracking_state == 3 and msg.image_width > 0 and msg.image_height > 0:
                x, y = msg.center_x/msg.image_width, msg.center_y/msg.image_height
                if math.isfinite(x) and math.isfinite(y):
                    center = [x, y]
            bench.observation(msg.tracking_state,
                              msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                              node.get_clock().now().nanoseconds/1e9, time.monotonic(), center,
                              optical_errors(camera_calibration, msg.header.frame_id,
                                             msg.image_width, msg.image_height,
                                             msg.center_x, msg.center_y)
                              if args.dynamic and msg.tracking_state == 3 else None)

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
                    if args.dynamic:
                        # Keep only useful engineering evidence, no identity or images.
                        keys = ("Reason", "State", "Pan control", "Tilt control",
                                "Pan error rad", "Tilt error rad", "Pan requested speed",
                                "Tilt requested speed", "Head control gaps",
                                "tracking_state", "last_track_loss_reason", "tracking_losses",
                                "loss_kcf_update", "loss_recheck", "stream_timeouts",
                                "Position Error", "Moving", "Torque Enabled",
                                "Speed Feedback", "Register Read Errors", "Last Command Error",
                                "Command Fault Latched")
                        bench.record("diagnostic", time.monotonic(),
                                     msg.header.stamp.sec+msg.header.stamp.nanosec/1e9,
                                     name=s.name, level=level, message=s.message,
                                     values={k: record["values"][k] for k in keys
                                             if k in record["values"]})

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
    if args.dynamic:
        node.create_subscription(CameraInfo, "/camera_left/camera_info", camera, qos)
        node.create_subscription(FollowerStatus, "/qbo_face_following/status", follower, qos)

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
        if expected and not profile_matches(first_diag.get("face_follower", {}).get("values", {}), expected):
            print(json.dumps({"error": "bench profile does not match running follower",
                              "expected": expected,
                              "diagnostics": first_diag.get("face_follower")}, indent=2))
            return 1
        if args.dynamic:
            follower_values = first_diag.get("face_follower", {}).get("values", {})
            required_ready = {"Head enabled": "true", "Base enabled": "false",
                              "Search enabled": "false", "Calibration valid": "true",
                              "Joint feedback fresh": "true", "Observation fresh": "true"}
            motor_ok = all(first_diag.get("qbo_dynamixel: "+axis, {}).get("level") == 0
                           for axis in AXES)
            if (camera_calibration is None or not motor_ok or
                    first_diag.get("face_tracker", {}).get("level") != 0 or
                    first_diag.get("face_follower", {}).get("level") != 0 or
                    not all(follower_values.get(k) == v for k,v in required_ready.items())):
                print(json.dumps({"error": "dynamic bench not ready; disable movement and inspect",
                                  "diagnostics": first_diag}, indent=2))
                return 1
        bench.last_position = dict(warmup.last_position)
        if warmup.errors["invalid diagnostic level"]:
            bench.errors["invalid diagnostic level"] += warmup.errors["invalid diagnostic level"]
        print(f"START acquisition: {args.seconds:g} s", file=sys.stderr, flush=True)
        start = time.monotonic()
        bench.trace_start = start
        active = True
        while time.monotonic()-start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.05)
        end = time.monotonic()
        active = False
        print("END acquisition", file=sys.stderr, flush=True)
        final_graph = graph()
        if not valid_graph(final_graph):
            bench.errors["bench graph changed"] += 1
        for snapshot in (first_diag, latest_diag):
            follower = snapshot.get("face_follower", {}).get("values", {})
            if follower.get("Base enabled") != "false" or follower.get("Search enabled") != "false":
                bench.errors["missing follower diagnostic or base/search not disabled"] += 1
            if expected and not profile_matches(follower, expected):
                bench.errors["bench profile mismatch"] += 1
            if args.mode == "idle" and follower.get("Head enabled") != "false":
                bench.errors["idle mode head not disabled"] += 1
        result = bench.report(start, end, args.mode)
        if args.dynamic:
            # Distinguish incomplete diagnostic evidence from a movement
            # contract failure. Never treat missing data as zero faults.
            d = result["dynamic"]
            d["required_evidence_observed"] = bool(d["trace_complete"] and d["follower_samples"]
                                          and {"face_tracker", "face_follower",
                                               "qbo_dynamixel: head_pan_joint",
                                               "qbo_dynamixel: head_tilt_joint"}.issubset(d["diagnostic_sources"])
                                          and all(a["optical_error_abs_rad"]["count"] ==
                                                  d["tracking_observations"] > 0
                                                  for a in d["axes"].values()))
        result.update(graph_start=initial_graph, graph_end=final_graph,
                      diagnostics_start=first_diag, diagnostics_end=latest_diag)
        print(json.dumps(result, indent=2, allow_nan=False))
        return 0 if result["pass_observed_contract"] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
