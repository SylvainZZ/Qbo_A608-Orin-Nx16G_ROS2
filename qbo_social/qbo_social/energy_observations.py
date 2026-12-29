"""B1: normalized ROS diagnostic observations, with no ROS or control dependencies.

Only facts and quality. No health decision, firmware thresholds, or actions.
"""
from copy import deepcopy
from dataclasses import dataclass
import math
import re


VALID, MISSING, INVALID, STALE, UNAVAILABLE, AMBIGUOUS = (
    "VALID", "MISSING", "INVALID", "STALE", "UNAVAILABLE", "AMBIGUOUS"
)
NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?")
PROFILE = re.compile(r"[A-Z][A-Z0-9_]*")
ABSENT = {"", "n/a", "na", "unknown", "unavailable", "null"}


@dataclass(frozen=True)
class Field:
    name: str
    kind: str = "text"
    unit: str = ""
    wire_unit: str = ""
    minimum: float = None
    maximum: float = None


def number(name, unit, wire_unit="", minimum=0, maximum=None):
    return Field(name, "number", unit, wire_unit, minimum, maximum)


def integer(name, unit="", minimum=0, maximum=None):
    return Field(name, "integer", unit, "", minimum, maximum)


def boolean(name):
    return Field(name, "bool")


@dataclass(frozen=True)
class Group:
    hardware: str
    category: str
    timeout_s: float
    fields: dict


GROUPS = {
    "battery": Group("Qboard_3", "Battery Status", 3.0, {
        "Voltage": number("voltage_v", "V"),
        "Type": Field("chemistry"),
        "Nominal Voltage": number("nominal_voltage_v", "V"),
        "Capacity": number("nominal_capacity_ah", "Ah"),
        "Status": integer("status_word", maximum=255),
        "Charge Mode": integer("charge_mode", maximum=7),
        "External Power": boolean("external_power"),
        "Power PC": boolean("power_pc"),
        "Power Qboard": boolean("power_qboard"),
        "Charge Mode Description": Field("charge_mode_description"),
    }),
    "jetson_power": Group("orin-nx-16g", "A608 Power", 3.0, {
        "CPU W": number("cpu_power_w", "W", "W"),
        "SOC W": number("soc_power_w", "W", "W"),
        "VDD_IN W": number("vdd_in_power_w", "W", "W"),
        "VDD_IN Voltage": number("vdd_in_voltage_v", "V", "V"),
        "VDD_IN Current": number("vdd_in_current_a", "A", "A"),
        "VDD_IN Average W": number("vdd_in_average_power_w", "W", "W"),
    }),
    "jetson_temperature": Group("orin-nx-16g", "A608 Temp", 3.0, {
        name + " °C": number(name.lower() + "_temp_c", "°C", minimum=-40, maximum=200)
        for name in ("CPU", "GPU", "SOC0", "SOC1", "SOC2", "TJ")
    }),
    "jetson_load": Group("orin-nx-16g", "A608 Fan/RAM/CPU", 3.0, {
        "FAN %": number("fan_pwm_pct", "%", maximum=100),
        "FAN RPM": number("fan_rpm", "rpm"),
        "FAN Profile": Field("fan_profile"),
        "FAN Control": Field("fan_control"),
        "FAN State": Field("fan_state"),
        "RAM %": number("ram_pct", "%", "%", maximum=100),
        "RAM Average %": number("ram_average_pct", "%", "%", maximum=100),
        "CPU %": number("cpu_pct", "%", "%", maximum=100),
        "CPU Average %": number("cpu_average_pct", "%", "%", maximum=100),
        "GPU %": number("gpu_pct", "%", "%", maximum=100),
        "GPU Average %": number("gpu_average_pct", "%", "%", maximum=100),
    }),
    "jetson_system": Group("orin-nx-16g", "A608 System", 3.0, {
        "NVP Model": Field("power_model"),
        "Jetson Clocks": boolean("jetson_clocks"),
        "Jtop State": Field("jtop_state", "jtop_state"),
        "Jtop Age s": number("jtop_age_s", "s"),
    }),
    "profiles": Group("qbo_bringup_manager", "qbo_bringup/manager", 6.0, {
        "active_profiles_count": integer("active_profiles_count"),
        "active_profiles": Field("active_profiles", "profiles"),
        "tracked_profiles": Field("tracked_profiles", "profiles"),
        "error_profiles": Field("error_profiles", "profiles"),
        "available_profiles": Field("available_profiles", "profiles"),
        "disabled_profiles": Field("disabled_profiles", "profiles"),
        "minimal_bootstrap_state": Field("minimal_bootstrap_state"),
        "minimal_bootstrap_id": Field("minimal_bootstrap_id"),
        "voice_bootstrap_state": Field("voice_bootstrap_state"),
        "voice_bootstrap_id": Field("voice_bootstrap_id"),
        **{prefix + suffix: (boolean(prefix + suffix) if suffix.endswith("_ready")
                             else Field(prefix + suffix))
           for prefix in ("voice", "input", "conversation")
           for suffix in ("_bootstrap_ready", "_functional_ready", "_functional_reason")},
        **{prefix + suffix: Field(prefix + suffix)
           for prefix in ("input", "conversation")
           for suffix in ("_bootstrap_state", "_bootstrap_id")},
    }),
    "controllers": Group("System", "Arduqbo Status", 3.0, {
        "_Controller " + name: boolean(name.lower() + "_enabled")
        for name in ("Battery", "Base", "IMU", "LCD", "Nose", "Mouth", "Audio", "Sensors")
    }),
}
IDENTITIES = {(group.hardware, group.category): key for key, group in GROUPS.items()}
JTOP_DEPENDENT = {
    "jetson_power": None,
    "jetson_temperature": None,
    "jetson_load": {
        "fan_pwm_pct", "fan_rpm", "fan_profile", "fan_control", "fan_state",
        "gpu_pct", "gpu_average_pct",
    },
    "jetson_system": {"power_model", "jetson_clocks"},
}


def identify(hardware, name):
    """Match complete hardware identity and complete updater category."""
    if not isinstance(name, str):
        return None
    return IDENTITIES.get((hardware, name.rsplit(": ", 1)[-1]))


def diagnostic_level(raw):
    if isinstance(raw, (bytes, bytearray)):
        raw = raw[0] if len(raw) == 1 else None
    return raw if type(raw) is int and raw in (0, 1, 2, 3) else None


def _parse(field, raw):
    if raw is None:
        return None, MISSING
    if not isinstance(raw, str):
        return None, INVALID
    text = raw.strip()
    lower = text.lower()
    if field.kind == "jtop_state":
        if lower == "fresh":
            return "Fresh", VALID
        if lower == "unavailable":
            return "Unavailable", VALID
        return None, MISSING if lower in ABSENT else INVALID
    if lower in ABSENT:
        return None, MISSING

    if field.kind == "number" or field.kind == "integer":
        if field.wire_unit:
            # Standard diagnostic text has a space before its declared unit.
            suffix = " " + field.wire_unit
            if not text.endswith(suffix):
                return None, INVALID
            text = text[:-len(suffix)].strip()
        if not NUMBER.fullmatch(text):
            return None, INVALID
        try:
            if field.kind == "integer":
                if not re.fullmatch(r"[+-]?\d+", text):
                    return None, INVALID
                value = int(text)
            else:
                value = float(text)
            if not math.isfinite(value):
                return None, INVALID
        except (ValueError, OverflowError):
            return None, INVALID
        if field.minimum is not None and value < field.minimum:
            return None, INVALID
        if field.maximum is not None and value > field.maximum:
            return None, INVALID
        return value, VALID

    if field.kind == "bool":
        if lower in ("true", "enabled", "on"):
            return True, VALID
        if lower in ("false", "disabled", "off"):
            return False, VALID
        return None, INVALID

    if field.kind == "profiles":
        if lower == "none":
            return [], VALID
        values = [part.strip() for part in text.split(",")]
        if not all(PROFILE.fullmatch(part) for part in values) or len(set(values)) != len(values):
            return None, INVALID
        return values, VALID

    return text, VALID


def measurement(field, raw, override=None):
    if override is not None:
        value, quality = None, override
    else:
        value, quality = _parse(field, raw)
    return {"value": value, "unit": field.unit or None, "quality": quality, "raw": raw}


def stamp_ns(msg):
    stamp = msg.header.stamp
    if type(stamp.sec) is not int or type(stamp.nanosec) is not int:
        return None
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        return None
    return stamp.sec * 1_000_000_000 + stamp.nanosec or None


def _fields(group, status, override):
    allowed = group.fields
    raw = {}
    duplicates = set()
    for item in status.values:
        if item.key in allowed:
            if item.key in raw:
                duplicates.add(item.key)
            raw[item.key] = item.value
    return {
        field.name: measurement(field, raw.get(key), override or (INVALID if key in duplicates else None))
        for key, field in allowed.items()
    }


def _invalidate(fields, quality):
    return {name: {**reading, "value": None, "quality": quality} for name, reading in fields.items()}


def _quality(fields):
    qualities = {item["quality"] for item in fields.values()}
    if qualities == {VALID}:
        return VALID
    if len(qualities) == 1:
        return next(iter(qualities))
    return "PARTIAL"


def apply_jtop_quality(groups):
    """Apply the same Jtop dependency checks to any aged observation snapshot."""
    system = groups["jetson_system"]
    state = system["fields"]["jtop_state"]
    age = system["fields"]["jtop_age_s"]
    if state["quality"] == VALID and age["quality"] == VALID:
        if state["value"] != "Fresh":
            jtop_issue = UNAVAILABLE
        elif age["value"] + max(0.0, system["source_age_s"] or 0.0) >= 3.0:
            jtop_issue = STALE
        else:
            jtop_issue = None
    else:
        jtop_issue = STALE if STALE in (state["quality"], age["quality"]) else UNAVAILABLE

    for key, dependent in JTOP_DEPENDENT.items():
        group = groups[key]
        issue = jtop_issue
        if group["source_stamp_ns"] != system["source_stamp_ns"]:
            issue = UNAVAILABLE
        for name, reading in group["fields"].items():
            if issue and reading["quality"] == VALID and (dependent is None or name in dependent):
                group["fields"][name] = {**reading, "value": None, "quality": issue}
        group["quality"] = _quality(group["fields"])



class EnergyObservations:
    """Bounded cache by qualified diagnostic group and observed full name.

    Receipt age uses a monotonic clock. A comparable ROS clock is supplied by
    the caller to validate source stamps. Repeated/out-of-order stamps do not
    renew the observation. No validity inferred from an OK diagnostic alone.
    """

    def __init__(self):
        self._entries = {}

    def ingest(self, msg, received_s, ros_now_ns):
        if not math.isfinite(received_s):
            raise ValueError("Non-finite monotonic reception")
        source_stamp = stamp_ns(msg)
        batch = {}
        for status in msg.status:
            key = identify(status.hardware_id, status.name)
            if key is not None:
                batch.setdefault(key, {}).setdefault(status.name, []).append(status)

        for key, sources in batch.items():
            group = GROUPS[key]
            entries = self._entries.setdefault(key, {})
            # Retain only the most recent (max two) distinct names. Two fresh
            # competing identities suffice to fail closed, without unbounded growth.
            for name, statuses in sources.items():
                previous = entries.get(name)
                if (previous is not None and source_stamp is not None
                        and previous["source_stamp_ns"] is not None
                        and source_stamp <= previous["source_stamp_ns"]):
                    continue
                status = statuses[-1]
                level = diagnostic_level(status.level)
                source_age = None if source_stamp is None else (ros_now_ns - source_stamp) / 1e9
                issue = None
                if len(statuses) != 1:
                    issue = AMBIGUOUS
                elif level is None or source_stamp is None:
                    issue = INVALID
                elif level == 3 or source_age >= group.timeout_s:
                    issue = STALE
                elif source_age < -2.0:
                    issue = INVALID
                fields = _fields(group, status, issue)
                entries[name] = {
                    "source_name": name,
                    "hardware_id": group.hardware,
                    "source_stamp_ns": source_stamp,
                    "source_age_at_receipt_s": source_age,
                    "received_s": received_s,
                    "diagnostic_level": level,
                    "diagnostic_message": status.message,
                    "issue": issue,
                    "fields": fields,
                }
            if len(entries) > 2:
                latest = sorted(entries, key=lambda name: entries[name]["received_s"], reverse=True)[:2]
                self._entries[key] = {name: entries[name] for name in latest}

    def _group_snapshot(self, key, now_s):
        group = GROUPS[key]
        entries = self._entries.get(key, {})
        if not entries:
            return {
                "hardware_id": group.hardware, "category": group.category,
                "source_name": None, "source_stamp_ns": None,
                "age_s": None, "source_age_s": None,
                "diagnostic_level": None, "diagnostic_message": None,
                "quality": MISSING,
                "fields": {field.name: measurement(field, None) for field in group.fields.values()},
            }
        fresh = [
            entry for entry in entries.values()
            if now_s - entry["received_s"] < group.timeout_s
        ]
        entry = max(fresh or list(entries.values()), key=lambda e: e["received_s"])
        age = max(0.0, now_s - entry["received_s"])
        source_age = entry["source_age_at_receipt_s"]
        if source_age is not None:
            source_age += age
        issue = entry["issue"]
        if len(fresh) > 1:
            issue = AMBIGUOUS
        elif not fresh or (source_age is not None and source_age >= group.timeout_s):
            issue = STALE
        fields = {}
        if issue:
            fields = _invalidate(entry["fields"], issue)
        else:
            for name, reading in entry["fields"].items():
                value = reading["value"]
                fields[name] = {**reading, "value": list(value) if isinstance(value, list) else value}
        return {
            "hardware_id": group.hardware, "category": group.category,
            "source_name": entry["source_name"], "source_stamp_ns": entry["source_stamp_ns"],
            "age_s": age, "source_age_s": source_age,
            "diagnostic_level": entry["diagnostic_level"],
            "diagnostic_message": entry["diagnostic_message"],
            "quality": _quality(fields),
            "fields": fields,
        }

    def snapshot(self, now_s):
        groups = {key: self._group_snapshot(key, now_s) for key in GROUPS}
        apply_jtop_quality(groups)
        return {
            "schema_version": 1,
            "groups": groups,
            "unmeasured": {
                "battery_current_a": None,
                "battery_soc_pct": None,
                "robot_total_power_w": None,
                "remaining_runtime_min": None,
            },
        }


STREAM_TIMEOUT_S = 3.0
UNMEASURED = ("battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min")
FIELD_QUALITIES = {VALID, MISSING, INVALID, STALE, UNAVAILABLE, AMBIGUOUS}


def _finite_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def valid_observation_snapshot(payload):
    """Check the observation schema at the World Model boundary; no decision."""
    if (not isinstance(payload, dict) or payload.keys() != {"schema_version", "groups", "unmeasured"}
            or type(payload.get("schema_version")) is not int or payload["schema_version"] != 1):
        return False
    groups = payload.get("groups")
    if not isinstance(groups, dict) or groups.keys() != GROUPS.keys():
        return False
    if payload.get("unmeasured") != dict.fromkeys(UNMEASURED):
        return False
    for key, spec in GROUPS.items():
        group = groups[key]
        if not isinstance(group, dict) or group.get("hardware_id") != spec.hardware or group.get("category") != spec.category:
            return False
        if group.keys() != {"hardware_id", "category", "source_name", "source_stamp_ns",
                            "age_s", "source_age_s", "diagnostic_level", "diagnostic_message",
                            "quality", "fields"}:
            return False
        if group["diagnostic_message"] is not None and not isinstance(group["diagnostic_message"], str):
            return False
        source = group.get("source_name")
        stamp = group.get("source_stamp_ns")
        if source is not None and identify(spec.hardware, source) != key:
            return False
        if stamp is not None and (type(stamp) is not int or stamp <= 0):
            return False
        if group.get("diagnostic_level") is not None and diagnostic_level(group["diagnostic_level"]) is None:
            return False
        for age_key in ("age_s", "source_age_s"):
            age = group.get(age_key)
            if age is not None and (not _finite_number(age) or (age_key == "age_s" and age < 0)):
                return False
        fields = group.get("fields")
        if not isinstance(fields, dict) or fields.keys() != {field.name for field in spec.fields.values()}:
            return False
        for field in spec.fields.values():
            reading = fields[field.name]
            if not isinstance(reading, dict) or reading.get("unit") != (field.unit or None):
                return False
            if reading.keys() != {"quality", "raw", "value", "unit"}:
                return False
            quality = reading["quality"]
            if not isinstance(quality, str) or quality not in FIELD_QUALITIES:
                return False
            if reading["raw"] is not None and not isinstance(reading["raw"], str):
                return False
            if quality == VALID:
                parsed = measurement(field, reading["raw"])
                if (source is None or stamp is None or group.get("age_s") is None
                        or group.get("source_age_s") is None or group["source_age_s"] < -2.0
                        or group["diagnostic_level"] not in (0, 1, 2) or parsed["quality"] != VALID
                        or type(parsed["value"]) is not type(reading["value"])
                        or parsed["value"] != reading["value"]):
                    return False
            elif reading["value"] is not None:
                return False
        if group.get("quality") != _quality(fields):
            return False
    return True


class EnergyWorldState:
    """World Model's copy of the adapter snapshot, with fail-closed transport age.

    Never recovers invalid data or reinterprets diagnostic severity. Only the
    validated adapter can supply new observations; a missing adapter ages out.
    """
    def __init__(self):
        self._snapshot = None
        self._stamp_ns = None
        self._receive_s = None
        self._transit_s = None

    def accept(self, payload, event_stamp_ns, received_s, ros_now_ns):
        if (type(event_stamp_ns) is not int or event_stamp_ns <= 0
                or not _finite_number(received_s) or type(ros_now_ns) is not int):
            return False
        if self._stamp_ns is not None and event_stamp_ns <= self._stamp_ns:
            return False
        transit = (ros_now_ns - event_stamp_ns) / 1e9
        if not -2.0 <= transit < STREAM_TIMEOUT_S or not valid_observation_snapshot(payload):
            return False
        self._snapshot = deepcopy(payload)
        self._stamp_ns = event_stamp_ns
        self._receive_s = received_s
        self._transit_s = max(0.0, transit)
        return True

    def snapshot(self, now_s):
        if self._snapshot is None:
            result = EnergyObservations().snapshot(now_s)
            result["observation_stream"] = {"quality": MISSING, "age_s": None, "stamp_ns": None}
        else:
            result = deepcopy(self._snapshot)
            elapsed = self._transit_s + max(0.0, now_s - self._receive_s)
            stream_quality = STALE if elapsed >= STREAM_TIMEOUT_S else VALID
            for key, group in result["groups"].items():
                for age in ("age_s", "source_age_s"):
                    if group[age] is not None:
                        group[age] += elapsed
                if (stream_quality == STALE
                        or any(group[age] is not None and group[age] >= GROUPS[key].timeout_s
                               for age in ("age_s", "source_age_s"))):
                    group["fields"] = _invalidate(group["fields"], STALE)
                    group["quality"] = STALE
            apply_jtop_quality(result["groups"])
            result["observation_stream"] = {
                "quality": stream_quality, "age_s": elapsed, "stamp_ns": self._stamp_ns,
            }
        result["observation_only"] = True
        return result
