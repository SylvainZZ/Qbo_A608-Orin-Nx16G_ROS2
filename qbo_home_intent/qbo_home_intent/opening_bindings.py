"""Private, explicitly reviewed opening actuator / feedback relationships.

A switch is not a physical position. A step-by-step pulse is not a dedicated
open command. This binding describes semantics only; it never grants writes.
"""
from __future__ import annotations

from dataclasses import dataclass, field

from .reference import load_mapping, entity_id, require

_MODES = frozenset({"unverified", "step_by_step", "dedicated_open"})
_STATE_PAIRS = ({"closed", "not_closed"}, {"open", "not_open"}, {"open", "closed"},
                {"indication_open", "indication_closed"})
_FIELDS = {"command_entity_id", "area", "command_mode", "feedback_entity_id",
           "feedback_states", "feedback_device_class"}


@dataclass(frozen=True)
class OpeningBinding:
    command_entity_id: str = field(repr=False)
    area: str = field(repr=False)
    command_mode: str
    feedback_entity_id: str = field(repr=False)
    feedback_states: dict = field(repr=False)
    feedback_device_class: str


def load_opening_bindings(path, physical_objects):
    """No virtual targets, inferred polarity, shared endpoints or unknown fields."""
    data = load_mapping(path)
    rows = data.get("opening_bindings", [])
    require(isinstance(rows, list), "OPENING_BINDINGS_INVALID")
    objects = {o["entity_id"]: o for o in physical_objects}
    used = set()
    result = []
    for row in rows:
        require(isinstance(row, dict) and set(row) <= _FIELDS
                and {"command_entity_id", "command_mode"} <= set(row), "OPENING_BINDING_INVALID")
        command = row["command_entity_id"]
        area = row.get("area", "")
        mode = row["command_mode"]
        feedback = row.get("feedback_entity_id", "")
        states = row.get("feedback_states", {})
        hint = row.get("feedback_device_class", "")
        require(entity_id(command) and command in objects
                and objects[command]["device_class"] == "switch", "OPENING_COMMAND_INVALID")
        require(isinstance(area, str), "OPENING_AREA_INVALID")
        require(isinstance(mode, str) and mode in _MODES, "OPENING_MODE_INVALID")
        require(isinstance(feedback, str) and (not feedback or
                entity_id(feedback) and feedback in objects
                and objects[feedback]["device_class"] == "binary_sensor"), "OPENING_FEEDBACK_INVALID")
        require(command not in used and (not feedback or feedback not in used), "OPENING_ENDPOINT_DUPLICATE")
        require(isinstance(states, dict) and isinstance(hint, str)
                and (not hint or (hint.isascii() and hint.replace("_", "").isalnum()
                                  and len(hint) <= 64)), "OPENING_FEEDBACK_METADATA_INVALID")
        if feedback:
            # Empty map deliberately means that polarity/physical semantics
            # have not yet been qualified. Never infer them from a HA label.
            require(not states or (set(states) == {"on", "off"}
                    and all(isinstance(v, str) for v in states.values())
                    and set(states.values()) in _STATE_PAIRS), "OPENING_STATE_MAP_INVALID")
        else:
            require(not states and not hint, "OPENING_FEEDBACK_METADATA_WITHOUT_TARGET")
        # A functional area can be declared for a currently unassigned HA
        # object; do not overwrite or disregard an existing physical area.
        for endpoint in (command, feedback):
            if endpoint:
                object_area = objects[endpoint].get("area", "")
                require(not object_area or object_area == area, "OPENING_AREA_CONFLICT")
                used.add(endpoint)
        result.append(OpeningBinding(command, area, mode, feedback, dict(states), hint))
    return tuple(result)


def validate_opening_links(bindings, areas, validator):
    """Require independent confirmation policy; the binding cannot grant it."""
    for binding in bindings:
        require(not binding.area or binding.area in areas, "OPENING_AREA_UNKNOWN")
        if binding.feedback_entity_id:
            require(validator.validate_action("binary_sensor", "read_state")[0], "OPENING_FEEDBACK_CAPABILITY")
        if binding.command_mode == "dedicated_open":
            require(validator.validate_action("switch", "turn_on")[0], "OPENING_COMMAND_CAPABILITY")
            risk, warning = validator.get_risk(binding.command_entity_id, "switch", "turn_on", {})
            require(validator.confirmation_required(risk) and bool(warning.strip()), "OPENING_CONFIRMATION_REQUIRED")
