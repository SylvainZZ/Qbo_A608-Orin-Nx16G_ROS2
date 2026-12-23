"""Pure analysis of a passive head trace; no ROS, no image or identity data.

Results describe observed evidence, not proof of cause or mechanical safety.
"""
import bisect
import math
import statistics

AXES = ("head_pan_joint", "head_tilt_joint")


def calibration(frame, width, height, p):
    """Match the follower's rectified projection convention (P, not K)."""
    if not frame or width <= 0 or height <= 0 or len(p) != 12:
        return None
    fx, fy, cx, cy = p[0], p[5], p[2], p[6]
    if (not all(math.isfinite(x) for x in (fx, fy, cx, cy)) or
            fx <= 0 or fy <= 0 or not 0 <= cx < width or not 0 <= cy < height):
        return None
    return (frame, width, height, fx, fy, cx, cy)


def optical_errors(c, frame, width, height, x, y):
    if (c is None or c[:3] != (frame, width, height) or
            not all(math.isfinite(v) for v in (x, y)) or
            not 0 <= x < width or not 0 <= y < height):
        return None
    _, _, _, fx, fy, cx, cy = c
    return [-math.atan2(x-cx, fx), math.atan2(y-cy, fy)]


def stats(values):
    return {"count": len(values), "median": statistics.median(values) if values else None,
            "max": max(values, default=None)}


def gaps(rows, field, limit=.2):
    # Source times for invalidation events may intentionally be zero.
    positive = [r for r in rows if r[field] > 0] if field == "stamp_s" else rows
    return [{"t_s": b["t_s"], "gap_s": b[field]-a[field]}
            for a, b in zip(positive, positive[1:]) if b[field]-a[field] > limit]


def episodes(rows, end_s):
    """Non-TRACKING episodes following observed TRACKING, not initial SEARCH."""
    result = []
    tracking = False
    start = None
    for r in rows:
        if r["state"] == 3:
            if start is not None:
                result.append({"start_s": start, "end_s": r["t_s"],
                               "duration_s": r["t_s"]-start, "reacquired": True})
                start = None
            tracking = True
        elif tracking and start is None:
            start = r["t_s"]
    if start is not None:
        result.append({"start_s": start, "end_s": end_s,
                       "duration_s": max(0., end_s-start), "reacquired": False})
    return result


def dynamic_summary(trace, max_speed, bounds, seconds):
    obs, feedback, cmds = (trace[k] for k in ("observation", "feedback", "command"))
    follower = trace.get("follower", [])
    diagnostics = trace.get("diagnostic", [])
    result = {
        "trace_complete": bool(trace.get("complete", False)),
        "tracking_observations": sum(r["state"] == 3 for r in obs),
        "observation_arrival_gaps_gt_200ms": gaps(obs, "t_s"),
        "observation_boundary_silence_s": {
            "initial": obs[0]["t_s"] if obs else seconds,
            "final": max(0., seconds-obs[-1]["t_s"]) if obs else seconds},
        "observation_samples": len(obs),
        "observation_source_gaps_gt_200ms": gaps(obs, "stamp_s"),
        "tracking_interruptions": episodes(obs, seconds),
        "follower_samples": len(follower),
        "follower_inhibited_with_recent_tracking": [],
        "axes": {},
        "diagnostic_samples": len(diagnostics),
        "diagnostic_sources": sorted({r["name"] for r in diagnostics}),
        "diagnostic_non_ok": {},
    }
    # Correlation by arrival at the observer, not synchronized execution.
    # Require a recent TRACKING message, preserve exact evidence times.
    times = [r["t_s"] for r in obs]
    for r in follower:
        i = bisect.bisect_right(times, r["t_s"])-1
        if (r["head_enabled"] and r["state"] != 2 and i >= 0 and
                0 <= r["t_s"]-times[i] <= .15 and obs[i]["state"] == 3):
            result["follower_inhibited_with_recent_tracking"].append(r["t_s"])
    for r in diagnostics:
        if r["level"] != 0:
            entry = result["diagnostic_non_ok"].setdefault(r["name"], {
                "count": 0, "max_level": 0, "last": None})
            entry["count"] += 1
            entry["max_level"] = max(entry["max_level"], r["level"])
            entry["last"] = r
    for index, name in enumerate(AXES):
        lo, hi = bounds[name]
        command = [(r["t_s"], r["axes"][name]) for r in cmds if name in r["axes"]]
        samples = [(r["t_s"], r["stamp_s"], *r["axes"][name]) for r in feedback
                   if name in r["axes"]]
        high = [{"t_s": t, "speed_rad_s": v} for t, _, _, v in samples
                if v is not None and abs(v) > max_speed+1e-6]
        # Average position displacement over nonoverlapping 200–350ms intervals.
        # Avoid short, quantized one-tick derivatives and discontinuous feedback.
        rates = []
        anchor = None
        previous = None
        for row in samples:
            if previous is not None and not 0 < row[1]-previous[1] <= .25:
                anchor = None
            previous = row
            if anchor is None:
                anchor = row
                continue
            dt = row[1]-anchor[1]
            if dt >= .2:
                if dt <= .35:
                    rates.append(abs(row[2]-anchor[2])/dt)
                anchor = row
        errors = [abs(r["optical_error_rad"][index]) for r in obs
                  if r["state"] == 3 and r.get("optical_error_rad") is not None]
        result["axes"][name] = {
            "optical_error_abs_rad": stats(errors),
            "large_optical_error_samples_gt_0_15rad": sum(e > .15 for e in errors),
            "commands": len(command),
            "commands_near_speed_ceiling": sum(v >= .95*max_speed for _, (_, v) in command),
            "feedback_near_position_limit": sum(min(p-lo, hi-p) <= .05 for _, _, p, _ in samples),
            "reported_speed_above_command_ceiling": high,
            "position_window_abs_speed_rad_s": stats(rates),
            "position_windows_above_command_ceiling": sum(v > max_speed for v in rates),
        }
    return result
