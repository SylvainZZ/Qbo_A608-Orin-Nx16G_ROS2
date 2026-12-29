"""Energy mode arbitration from the qualified World Model only (C1).

No ROS, actions, profile commands, hardware thresholds or history replay.
"""
from copy import deepcopy
import math
import re

from qbo_social.energy_observations import (
    GROUPS, STREAM_TIMEOUT_S, valid_observation_snapshot,
)

CHARGE_DESCRIPTIONS = {
    1: "Charging (constant current)",
    2: "Charging (constant voltage)",
    3: "Fully charged",
    4: "Battery operation",
}
RECOMMENDATIONS = {
    "INSUFFICIENT_INFORMATION": "VERIFY_OBSERVATIONS",
    "CRITICAL": "REQUEST_OPERATOR_ATTENTION",
    "LOW_BATTERY": "REQUEST_RECHARGE",
    "ENERGY_SAVING": "CONSIDER_ENERGY_SAVING",
    "CHARGING": "MONITOR_DECLARED_CHARGE",
    "EXTERNAL_POWER": "MONITOR_EXTERNAL_SUPPLY",
    "NORMAL": "CONTINUE_MONITORING",
}


def finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


class EnergyModePolicy:
    """An observation-only policy used by the existing System Mode Manager."""

    def __init__(self, confirmation_s=5.0):
        if not finite(confirmation_s) or not 1 <= confirmation_s <= 60:
            raise ValueError("confirmation_s must be 1..60 seconds")
        self.confirmation_s = confirmation_s
        self.snapshot = None
        self.stamp = None
        self.received = None
        self.transit = 0.0
        self.mode = "INSUFFICIENT_INFORMATION"
        self.pending = None
        self.pending_since = None
        self.pending_stamp = None
        self.distinct = 0

    def accept(self, snapshot, stamp_ns, now_s, ros_now_ns):
        if (type(stamp_ns) is not int or stamp_ns <= 0
                or type(ros_now_ns) is not int or not finite(now_s)
                or (self.stamp is not None and stamp_ns <= self.stamp)
                or (self.received is not None and now_s < self.received)):
            return False
        transit = (ros_now_ns - stamp_ns) / 1e9
        if not -2.0 <= transit < STREAM_TIMEOUT_S or not isinstance(snapshot, dict):
            return False
        base = {key: snapshot.get(key) for key in ("schema_version", "groups", "unmeasured")}
        stream = snapshot.get("observation_stream")
        if (snapshot.get("observation_only") is not True
                or not valid_observation_snapshot(base) or not isinstance(stream, dict)
                or stream.get("quality") not in ("VALID", "MISSING", "STALE")):
            return False
        age = stream.get("age_s")
        source_stamp = stream.get("stamp_ns")
        if stream["quality"] == "MISSING":
            if age is not None or source_stamp is not None:
                return False
        elif (not finite(age) or age < 0 or type(source_stamp) is not int or source_stamp <= 0
                or source_stamp > stamp_ns + 2_000_000_000
                or (stream["quality"] == "VALID") != (age < STREAM_TIMEOUT_S)):
            return False
        self.snapshot = deepcopy(snapshot)
        self.stamp, self.received, self.transit = stamp_ns, now_s, max(0.0, transit)
        # Observe every accepted snapshot; transitions cannot be hidden by
        # a later snapshot arriving before the publication timer.
        self.evaluate(now_s)
        return True

    def _facts(self, now_s):
        result = {
            "source": "UNKNOWN",
            "battery_voltage_v": None, "battery_diagnostic_level": None,
            "external_power": None, "power_pc": None, "power_qboard": None,
            "charge_mode": None, "status_word": None,
            "jetson_vdd_in_w": None, "jetson_tj_c": None,
            "active_profiles": None, "battery_current_a": None,
            "battery_soc_pct": None, "robot_total_power_w": None,
            "remaining_runtime_min": None,
            "minimal_bootstrap": {"state": "UNKNOWN", "arm_id": None, "ready": False},
            "voice_bootstrap": {"state": "UNKNOWN", "arm_id": None, "ready": False},
            "input_bootstrap": {"state": "UNKNOWN", "arm_id": None, "ready": False},
            "conversation_bootstrap": {"state": "UNKNOWN", "arm_id": None, "ready": False},
            "functional_readiness": {name: None for name in
                                     ("VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE")},
        }
        missing, conflicts, critical, warning = [], [], [], []
        if self.snapshot is None:
            return result, ["WORLD_MODEL_MISSING"], conflicts, critical, warning, None
        elapsed = self.transit + max(0.0, now_s - self.received)
        stream = self.snapshot["observation_stream"]
        if elapsed >= STREAM_TIMEOUT_S:
            return result, ["WORLD_MODEL_STALE"], conflicts, critical, warning, None
        stream_age = (None if stream["age_s"] is None else
                      max(stream["age_s"], (self.stamp - stream["stamp_ns"]) / 1e9) + elapsed)
        if stream["quality"] != "VALID" or stream_age >= STREAM_TIMEOUT_S:
            reason = "OBSERVATIONS_MISSING" if stream["quality"] == "MISSING" else "OBSERVATIONS_STALE"
            return result, [reason], conflicts, critical, warning, None

        def group(key):
            g = self.snapshot["groups"][key]
            if (g["diagnostic_level"] in (0, 1, 2) and g["source_stamp_ns"] is not None
                    and -2.0 <= (self.stamp - g["source_stamp_ns"]) / 1e9
                    and all(finite(g[a]) for a in ("age_s", "source_age_s"))
                    and max(g["age_s"], g["source_age_s"], (self.stamp - g["source_stamp_ns"]) / 1e9)
                    + elapsed < GROUPS[key].timeout_s):
                return g
            return None

        def field(g, name):
            if g is not None:
                item = g["fields"][name]
                if item["quality"] == "VALID":
                    return deepcopy(item["value"])
            return None

        battery = group("battery")
        for key, name in (("battery_voltage_v", "voltage_v"), ("status_word", "status_word"),
                          ("charge_mode", "charge_mode"), ("external_power", "external_power"),
                          ("power_pc", "power_pc"), ("power_qboard", "power_qboard")):
            result[key] = field(battery, name)
            if result[key] is None:
                missing.append("BATTERY_" + name.upper() + "_UNAVAILABLE")
        battery_stamp = battery["source_stamp_ns"] if battery else None
        if battery:
            level, message = battery["diagnostic_level"], battery["diagnostic_message"]
            result["battery_diagnostic_level"] = level
            if result["battery_voltage_v"] is not None:
                if level == 2 and message == "Battery Controller: Empty battery":
                    critical.append("BATTERY_CONTROLLER_EMPTY")
                elif level == 1 and message == "Battery Controller: Low battery":
                    warning.append("BATTERY_CONTROLLER_LOW")
                elif level != 0 or message != "Battery Controller: Battery OK":
                    missing.append("BATTERY_DIAGNOSTIC_NOT_CLASSIFIED")
        word, mode, ext, pc, qb = (result[k] for k in (
            "status_word", "charge_mode", "external_power", "power_pc", "power_qboard"))
        if all(v is not None for v in (word, mode, ext, pc, qb)):
            expected = ((word >> 3) & 7, bool(word & 4), bool(word & 2), bool(word & 1))
            if expected != (mode, ext, pc, qb):
                conflicts.append("QBOARD3_STATUS_BITS_MISMATCH")
            description = field(battery, "charge_mode_description")
            if mode not in CHARGE_DESCRIPTIONS:
                missing.append("CHARGE_MODE_UNQUALIFIED")
            elif description is None:
                missing.append("CHARGE_DESCRIPTION_UNAVAILABLE")
            elif description != CHARGE_DESCRIPTIONS[mode]:
                conflicts.append("CHARGE_DESCRIPTION_MISMATCH")
            if mode in (1, 2, 3) and not ext:
                conflicts.append("CHARGE_MODE_WITHOUT_EXTERNAL_POWER")
            if mode == 4 and ext:
                conflicts.append("BATTERY_MODE_WITH_EXTERNAL_POWER")
            if not pc:
                conflicts.append("PC_POWER_FLAG_OFF_WHILE_SBE_RUNNING")
            if not qb:
                conflicts.append("QBOARD_POWER_FLAG_OFF_REPORTED")
            if not conflicts and mode in CHARGE_DESCRIPTIONS and description == CHARGE_DESCRIPTIONS[mode]:
                result["source"] = {1: "EXTERNAL_CHARGE_DECLARED", 2: "EXTERNAL_CHARGE_DECLARED",
                                    3: "EXTERNAL_FULL_DECLARED", 4: "BATTERY"}[mode]

        if result["source"] == "EXTERNAL_FULL_DECLARED" and "BATTERY_CONTROLLER_LOW" in warning:
            conflicts.append("LOW_BATTERY_WITH_FULL_DECLARATION")

        power, temp = group("jetson_power"), group("jetson_temperature")
        result["jetson_vdd_in_w"] = field(power, "vdd_in_power_w")
        result["jetson_tj_c"] = field(temp, "tj_temp_c")
        if result["jetson_vdd_in_w"] is None:
            missing.append("JETSON_POWER_UNAVAILABLE")
        elif power["diagnostic_level"] != 0:
            missing.append("JETSON_POWER_DIAGNOSTIC_NOT_OK")
        if result["jetson_tj_c"] is None:
            missing.append("JETSON_TEMPERATURE_UNAVAILABLE")
        elif temp["diagnostic_level"] == 2:
            critical.append("JETSON_TEMPERATURE_DIAGNOSTIC_ERROR")
        elif temp["diagnostic_level"] == 1:
            warning.append("JETSON_TEMPERATURE_DIAGNOSTIC_WARN")
        controllers, profiles = group("controllers"), group("profiles")
        if field(controllers, "battery_enabled") is not True or controllers["diagnostic_level"] != 0:
            missing.append("CONTROLLER_BATTERY_NOT_CONFIRMED")
        active = field(profiles, "active_profiles")
        count = field(profiles, "active_profiles_count")
        errors = field(profiles, "error_profiles")
        result["active_profiles"] = active
        state = field(profiles, "minimal_bootstrap_state")
        arm_id = field(profiles, "minimal_bootstrap_id")
        if state in ("DISARMED", "ARMED", "CONSUMED", "CANCELED", "EXPIRED"):
            idle = (profiles["diagnostic_level"] == 0 and active == [] and count == 0
                    and errors == [] and field(profiles, "tracked_profiles") == []
                    and "MINIMAL" in (field(profiles, "available_profiles") or [])
                    and "NAVIGATION" in (field(profiles, "disabled_profiles") or [])
                    and "MINIMAL" not in (field(profiles, "disabled_profiles") or []))
            token = arm_id if isinstance(arm_id, str) and re.fullmatch(r"[a-f0-9]{32}", arm_id) else None
            result["minimal_bootstrap"] = {"state": state, "arm_id": token,
                                           "ready": bool(state == "ARMED" and token and idle)}
        voice_state = field(profiles, "voice_bootstrap_state")
        voice_id = field(profiles, "voice_bootstrap_id")
        if voice_state in ("DISARMED", "ARMED", "CONSUMED", "CANCELED", "EXPIRED"):
            voice_ready = (profiles["diagnostic_level"] == 0 and active == ["MINIMAL"] and count == 1
                           and errors == [] and field(profiles, "tracked_profiles") == ["MINIMAL"]
                           and "VOICE_OUTPUT" in (field(profiles, "available_profiles") or [])
                           and "VOICE_OUTPUT" not in (field(profiles, "disabled_profiles") or [])
                           and "NAVIGATION" in (field(profiles, "disabled_profiles") or []))
            token = voice_id if isinstance(voice_id, str) and re.fullmatch(r"[a-f0-9]{32}", voice_id) else None
            result["voice_bootstrap"] = {"state": voice_state, "arm_id": token,
                                         "ready": bool(voice_state == "ARMED" and token and voice_ready)}
        for prefix, profile, prerequisites in (
            ("voice", "VOICE_OUTPUT", ("MINIMAL",)),
            ("input", "VOICE_INPUT", ("MINIMAL", "VOICE_OUTPUT")),
            ("conversation", "CONVERSATION_ENGINE", ("MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT"))
        ):
            result["functional_readiness"][profile] = field(profiles, prefix+"_functional_ready")
            if prefix == "voice":
                continue  # preserve D5 admission even with older managers
            state = field(profiles, prefix+"_bootstrap_state")
            token = field(profiles, prefix+"_bootstrap_id")
            if state not in ("DISARMED", "ARMED", "CONSUMED", "CANCELED", "EXPIRED"):
                continue
            token = token if isinstance(token, str) and re.fullmatch(r"[a-f0-9]{32}", token) else None
            ready = (state == "ARMED" and token and field(profiles, prefix+"_bootstrap_ready") is True
                     and profiles["diagnostic_level"] == 0 and active is not None
                     and set(active) == set(prerequisites) and count == len(prerequisites)
                     and errors == [] and set(field(profiles, "tracked_profiles") or []) == set(prerequisites)
                     and profile in (field(profiles, "available_profiles") or [])
                     and profile not in (field(profiles, "disabled_profiles") or [])
                     and "NAVIGATION" in (field(profiles, "disabled_profiles") or []))
            result[prefix+"_bootstrap"] = {"state": state, "arm_id": token, "ready": bool(ready)}
        if active is None or count is None or errors is None:
            missing.append("PROFILE_CONTEXT_UNAVAILABLE")
        elif count != len(active):
            conflicts.append("PROFILE_COUNT_MISMATCH")
        elif "MINIMAL" not in active or errors or profiles["diagnostic_level"] != 0:
            missing.append("PROFILE_CONTEXT_NOT_NORMAL")
        return result, missing, conflicts, critical, warning, battery_stamp

    def evaluate(self, now_s):
        if not finite(now_s) or (self.received is not None and now_s < self.received):
            raise ValueError("invalid monotonic evaluation time")
        facts, missing, conflicts, critical, warning, stamp = self._facts(now_s)
        if critical:
            candidate, reasons = "CRITICAL", critical
        elif missing or conflicts:
            candidate, reasons = "INSUFFICIENT_INFORMATION", conflicts + missing
        elif "BATTERY_CONTROLLER_LOW" in warning:
            candidate, reasons = "LOW_BATTERY", warning
        elif warning:
            candidate, reasons = "ENERGY_SAVING", warning
        elif facts["source"] == "EXTERNAL_CHARGE_DECLARED":
            candidate, reasons = "CHARGING", ["COHERENT_CHARGING_DECLARATION"]
        elif facts["source"] == "EXTERNAL_FULL_DECLARED":
            candidate, reasons = "EXTERNAL_POWER", ["COHERENT_FULL_DECLARATION"]
        else:
            candidate, reasons = "NORMAL", ["COHERENT_BATTERY_OPERATION"]
        if candidate == self.mode:
            self.pending = None
        elif (candidate in ("CRITICAL", "INSUFFICIENT_INFORMATION")
              or (candidate == "LOW_BATTERY" and self.mode != "CRITICAL")
              or (candidate == "ENERGY_SAVING" and self.mode not in ("CRITICAL", "LOW_BATTERY"))):
            self.mode, self.pending = candidate, None
        else:
            if self.pending != candidate:
                self.pending, self.pending_since = candidate, now_s
                self.pending_stamp, self.distinct = stamp, 1 if stamp is not None else 0
            elif stamp is not None and stamp > (self.pending_stamp or 0):
                self.distinct += 1
                self.pending_stamp = stamp
            if now_s - self.pending_since >= self.confirmation_s and self.distinct >= 2:
                self.mode, self.pending = candidate, None
        # Higher-load profiles are voluntary; never request them under
        # uncertain, weak, critical or changing energy conditions.
        allowed = (self.mode == candidate and self.pending is None
                   and self.mode in ("NORMAL", "CHARGING", "EXTERNAL_POWER")
                   and not (missing or conflicts or critical or warning))
        for key in ("input_bootstrap", "conversation_bootstrap"):
            facts[key]["ready"] = facts[key]["ready"] and allowed
        recommendation = RECOMMENDATIONS[self.mode]
        if self.mode == "LOW_BATTERY" and facts["source"] == "EXTERNAL_CHARGE_DECLARED":
            recommendation = "MONITOR_DECLARED_CHARGE"
        # Correlation only, not a second source of measurements. The history
        # writer samples every ten seconds; this reference does not guarantee
        # that this particular observation has its own persisted sample.
        observation_stamp, history_id = None, None
        if self.snapshot is not None:
            stream = self.snapshot.get("observation_stream", {})
            source_stamp = stream.get("stamp_ns")
            elapsed = self.transit + max(0.0, now_s - self.received)
            if (stream.get("quality") == "VALID" and type(source_stamp) is int
                    and elapsed < STREAM_TIMEOUT_S and finite(stream.get("age_s"))
                    and max(stream["age_s"], (self.stamp-source_stamp)/1e9) + elapsed < STREAM_TIMEOUT_S):
                observation_stamp = source_stamp
                history = self.snapshot.get("history")
                if isinstance(history, dict) and history.get("state") == "RUNNING":
                    ident = history.get("session_id")
                    if isinstance(ident, str) and re.fullmatch(r"[a-f0-9]{32}", ident):
                        history_id = ident
        return {
            "schema_version": 1, "observation_only": True, "mode": self.mode,
            "candidate_mode": candidate, "confirmation_pending": self.pending is not None,
            "mode_reason": "CONFIRMATION_PENDING" if self.pending is not None else reasons[0],
            "reason_codes": reasons, "missing": missing, "contradictions": conflicts,
            "critical": critical, "warnings": warning, "observed": facts,
            "recommendation": recommendation,
            "action_executed": False, "intent_published": False,
            "world_stamp_ns": self.stamp,
            "observation_stamp_ns": observation_stamp,
            "energy_history_session_id": history_id,
        }
