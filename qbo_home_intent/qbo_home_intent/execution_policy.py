"""Pure B1 guard: explicit intent families, concrete targets and parameters.

This is not a permission grant. During qualification all real writes remain
disabled at both HomeExecutor and the HA bridge.
"""
from __future__ import annotations

import math
import re

READ_ACTIONS = frozenset({"read_state", "read_temperature", "read_power", "read_energy"})
CONTROL_ACTIONS = frozenset({
    "turn_on", "turn_off", "open", "close", "stop", "set_position",
    "set_brightness", "set_temperature", "set_color", "select_option",
})
SENSOR_CLASSES = frozenset({"sensor", "temperature", "power", "energy", "battery"})
DOMAIN_BY_CLASS = {
    **{kind: "sensor" for kind in SENSOR_CLASSES},
    **{kind: kind for kind in ("binary_sensor", "light", "cover", "switch", "climate", "select")},
}
CONTROL_DOMAINS = {
    "turn_on": {"light", "switch"}, "turn_off": {"light", "switch"},
    "open": {"cover"}, "close": {"cover"}, "stop": {"cover"},
    "set_position": {"cover"}, "set_brightness": {"light"},
    "set_temperature": {"climate"}, "set_color": {"light"},
    "select_option": {"select"},
}
READ_CLASSES = {
    "read_temperature": {"temperature"}, "read_power": {"power"},
    "read_energy": {"energy"},
}
PARAM_UNITS = {"position": "%", "brightness_pct": "%", "temperature": "°C"}
PARAM_KEYS = {
    "set_position": "position", "set_brightness": "brightness_pct",
    "set_temperature": "temperature", "set_color": "color_name",
    "select_option": "option",
}
_ENTITY = re.compile(r"[a-z0-9_]+\.[a-z0-9_]+")
_NUMBER = re.compile(r"[+-]?(?:\d+(?:\.\d+)?|\.\d+)")

# HomeIntent.msg values; kept in sync by the ROS-facing tests.
INTENT_CONTROL = 1
INTENT_QUERY = 2


def family_matches(intent_type: int, action: str) -> bool:
    return ((intent_type == INTENT_QUERY and action in READ_ACTIONS) or
            (intent_type == INTENT_CONTROL and action in CONTROL_ACTIONS))


def validate_target(entity_id: str, device_class: str, action: str) -> bool:
    if not _ENTITY.fullmatch(entity_id):
        return False
    domain = entity_id.split(".", 1)[0]
    if DOMAIN_BY_CLASS.get(device_class) != domain:
        return False
    if action in READ_ACTIONS:
        return action == "read_state" or device_class in READ_CLASSES.get(action, set())
    return domain in CONTROL_DOMAINS.get(action, set())


def parameter_dict(parameters) -> dict[str, str] | None:
    """Never collapse duplicated parameters or silently discard units."""
    result = {}
    for parameter in parameters:
        if not parameter.name or parameter.name in result or parameter.unit != PARAM_UNITS.get(parameter.name, ""):
            return None
        result[parameter.name] = parameter.value
    return result


def validate_parameters(action: str, parameters: dict[str, str]) -> bool:
    if action not in READ_ACTIONS | CONTROL_ACTIONS:
        return False
    key = PARAM_KEYS.get(action)
    if key is None:
        return not parameters
    if set(parameters) != {key}:
        return False
    value = next(iter(parameters.values()))
    if not isinstance(value, str) or not value.strip() or not value.isprintable():
        return False
    if action in ("set_color", "select_option"):
        # Exact catalog validation is performed by IntentValidator.
        return key in parameters and len(value) <= 64
    if not _NUMBER.fullmatch(value):
        return False
    number = float(value)
    if not math.isfinite(number):
        return False
    if action in ("set_position", "set_brightness"):
        return 0 <= number <= 100
    # Declared temperature range is checked by IntentValidator.
    return True


def fingerprint(intent):
    """Compare the submitted envelope with a freshly resolved server intent."""
    return (
        intent.raw_text, intent.intent_type, intent.action, intent.status,
        intent.target.entity_id, intent.target.area, intent.target.device_class,
        intent.target.name, tuple(intent.target.aliases),
        tuple((p.name, p.value, p.unit) for p in intent.parameters),
        intent.risk_level, intent.confirmation_required, intent.reason_code,
    )
