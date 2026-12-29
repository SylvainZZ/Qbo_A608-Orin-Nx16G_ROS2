#!/usr/bin/env python3
"""A3: passive acquisition of energy diagnostics, never a control client."""
import argparse
from datetime import datetime, timezone
from math import isfinite
import time

# Exact hardware identity + exact diagnostic suffix (updater adds node prefix).
# Keys also form an allowlist: do not dump network or private configuration.
GROUPS = {
    ("Qboard_3", "Battery Status"): (3.0, (
        "Voltage", "Type", "Nominal Voltage", "Capacity", "Status",
        "Charge Mode", "External Power", "Power PC", "Power Qboard",
        "Charge Mode Description")),
    ("orin-nx-16g", "A608 Power"): (3.0, (
        "CPU W", "SOC W", "VDD_IN W", "VDD_IN Voltage",
        "VDD_IN Current", "VDD_IN Average W")),
    ("orin-nx-16g", "A608 Temp"): (3.0, (
        "CPU °C", "GPU °C", "SOC0 °C", "SOC1 °C", "SOC2 °C", "TJ °C")),
    ("orin-nx-16g", "A608 Fan/RAM/CPU"): (3.0, (
        "FAN %", "FAN RPM", "FAN Profile", "FAN State", "RAM %", "CPU %", "GPU %")),
    ("orin-nx-16g", "A608 System"): (3.0, (
        "NVP Model", "Jetson Clocks", "Jtop State", "Jtop Age s")),
    ("qbo_bringup_manager", "qbo_bringup/manager"): (6.0, (
        "active_profiles_count", "active_profiles", "tracked_profiles",
        "error_profiles", "disabled_profiles")),
    ("System", "Arduqbo Status"): (3.0, (
        "_Controller Battery", "_Controller Base", "_Controller IMU",
        "_Controller LCD", "_Controller Nose", "_Controller Mouth",
        "_Controller Audio", "_Controller Sensors")),
}
NUMERIC = ("Voltage", "VDD_IN W", "CPU °C", "GPU °C", "Jtop Age s")
TOPICS = ("/qbo_social/intent_raw", "/qbo_social/intent")


def identify(hardware, name):
    """Match declared source, not a substring or a bare key."""
    category = name.rsplit(": ", 1)[-1]
    key = (hardware, category)
    return key if key in GROUPS else None


def numeric(raw):
    try:
        value = float(raw.split()[0])
        return value if isfinite(value) else None
    except (AttributeError, ValueError, IndexError, TypeError):
        return None


def level_number(raw):
    if isinstance(raw, (bytes, bytearray)):
        return raw[0] if len(raw) == 1 else None
    return raw if isinstance(raw, int) and not isinstance(raw, bool) else None


def ingest(records, msg, now):
    for status in msg.status:
        key = identify(status.hardware_id, status.name)
        if key is None:
            continue
        _, fields = GROUPS[key]
        values = {v.key: v.value for v in status.values if v.key in fields}
        record = records.setdefault(key, {
            "count": 0, "levels": set(), "names": set(), "ranges": {},
        })
        level = level_number(status.level)
        record["count"] += 1
        record["names"].add(status.name)
        record["levels"].add(str(level))
        record["last"] = now
        record["last_level"] = level
        stamp = msg.header.stamp
        record["stamp"] = f"{stamp.sec}.{stamp.nanosec:09d}"
        record["values"] = values
        # STALE or invalid status is not a valid numerical measurement.
        if level not in (0, 1, 2):
            continue
        for field in NUMERIC:
            value = numeric(values.get(field))
            if value is not None:
                low, high = record["ranges"].get(field, (value, value))
                record["ranges"][field] = min(low, value), max(high, value)


def acquisition_reason(key, record, now):
    """Acquisition readiness only; never infer energy health or SOC."""
    if record is None:
        return "NO_MESSAGES"
    if record["count"] < 3:
        return "TOO_FEW_MESSAGES"
    if len(record["names"]) != 1:
        return "AMBIGUOUS_SOURCE"
    freshness, fields = GROUPS[key]
    if now - record["last"] > freshness:
        return "RECEPTION_EXPIRED"
    if record["last_level"] not in (0, 1, 2):
        return "STALE_OR_INVALID_LEVEL"
    missing = [field for field in fields if not record["values"].get(field)]
    if missing:
        return "MISSING_FIELDS:" + ",".join(missing)
    return "PASS"


def endpoint_names(endpoints):
    return sorted(
        f"{item.node_namespace.rstrip('/')}/{item.node_name}"
        for item in endpoints
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0)
    args = parser.parse_args()
    if not isfinite(args.seconds) or not 10 <= args.seconds <= 600:
        parser.error("--seconds must be between 10 and 600")

    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray

    records = {}
    rclpy.init()
    node = rclpy.create_node("qbo_energy_a3_probe")
    sub = node.create_subscription(
        DiagnosticArray, "/diagnostics",
        lambda msg: ingest(records, msg, time.monotonic()), 50,
    )
    print("===== QBO SBE - PROBE A3 (REAL/PASSIVE) =====")
    print("UTC:", datetime.now(timezone.utc).isoformat())
    print(f"Acquisition: {args.seconds:g} s", flush=True)
    start = time.monotonic()
    failures = []
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=0.25)

        now = time.monotonic()
        print("\n===== ACQUISITION (not an energy-health verdict) =====")
        for key in GROUPS:
            record = records.get(key)
            reason = acquisition_reason(key, record, now)
            if reason != "PASS":
                failures.append(f"{key}: {reason}")
            print(f"\n{key}: {'PASS' if reason == 'PASS' else 'FAIL ' + reason}")
            if record is None:
                continue
            print("  Source:", ", ".join(sorted(record["names"])))
            print("  Messages:", record["count"], "Levels:", sorted(record["levels"]))
            print("  Header stamp:", record["stamp"])
            print("  Reception age:", round(now - record["last"], 2), "s")
            for field, value in record["values"].items():
                print(f"  {field}: {value}")
            for field, bounds in record["ranges"].items():
                print(f"  {field} min/max: {bounds[0]:.2f} / {bounds[1]:.2f}")

        print("\n===== GRAPH (passive observation only) =====")
        graph = sorted(node.get_node_names_and_namespaces())
        for name, namespace in graph:
            print(f"  {namespace.rstrip('/')}/{name}")
        if any(name == "qbo_social_action_executor" for name, _ in graph):
            failures.append("ACTION_EXECUTOR_PRESENT")

        for topic in TOPICS:
            publishers = endpoint_names(node.get_publishers_info_by_topic(topic))
            subscribers = endpoint_names(node.get_subscriptions_info_by_topic(topic))
            print(f"{topic}: publishers={publishers}; subscribers={subscribers}")
            if publishers:
                failures.append(f"INTENT_PUBLISHER_PRESENT:{topic}")

        print("\n===== RESULT =====")
        print("FAIL" if failures else "PASS")
        if failures:
            print("First cause:", failures[0])
            for failure in failures[1:]:
                print("Additional cause:", failure)
        print("Graph observation does not prove physical inhibition.")
        return 1 if failures else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
