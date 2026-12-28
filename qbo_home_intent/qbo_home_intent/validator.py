"""Validate declared capabilities, bounds, options and restrictive safety rules."""
from __future__ import annotations

import math
from pathlib import Path

from .normalizer import normalize
from .private_data import private_resource
from .reference import load_mapping, mapping, strings, require, entity_id
from .execution_policy import (READ_ACTIONS, CONTROL_ACTIONS, SENSOR_CLASSES, DOMAIN_BY_CLASS,
                               PARAM_KEYS, validate_parameters, validate_target)


def finite(value):
    return type(value) in (float, int) and math.isfinite(value)


class IntentValidator:
    def __init__(self, capabilities_path: Path | None = None, safety_path: Path | None = None):
        self._capabilities = mapping(load_mapping(capabilities_path or
            private_resource("config/capabilities.yaml")).get("capabilities"), "CAPABILITIES_INVALID")
        for kind, cap in self._capabilities.items():
            require(kind in DOMAIN_BY_CLASS, "CAPABILITY_CLASS_INVALID")
            cap = mapping(cap, "CAPABILITY_INVALID")
            actions = strings(cap.get("actions", []), "CAPABILITY_ACTIONS_INVALID")
            require(set(actions) <= READ_ACTIONS | CONTROL_ACTIONS, "CAPABILITY_ACTION_UNKNOWN")
            require(all(validate_target(DOMAIN_BY_CLASS[kind] + ".example", kind, action)
                        for action in actions), "CAPABILITY_ACTION_CLASS_MISMATCH")
            for flag in ("read_only", "supports_dimmer"):
                require(flag not in cap or type(cap[flag]) is bool, "CAPABILITY_FLAG_INVALID")
            require(not (cap.get("read_only") and set(actions) & CONTROL_ACTIONS),
                    "CAPABILITY_READONLY_CONFLICT")
            for field in ("position_range", "temperature_range", "brightness_range"):
                if field in cap:
                    bounds = cap[field]
                    require(isinstance(bounds, list) and len(bounds) == 2 and
                            all(finite(v) for v in bounds) and bounds[0] <= bounds[1],
                            "CAPABILITY_RANGE_INVALID")
                    if field != "temperature_range":
                        require(0 <= bounds[0] <= bounds[1] <= 100, "CAPABILITY_RANGE_INVALID")
            for field in ("options", "colors"):
                if field in cap:
                    values = strings(cap[field], "CAPABILITY_OPTIONS_INVALID")
                    require(len({normalize(v) for v in values}) == len(values),
                            "CAPABILITY_OPTION_AMBIGUOUS")

        safety = load_mapping(safety_path or private_resource("config/safety.yaml"))
        levels = mapping(safety.get("risk_levels"), "RISK_LEVELS_INVALID")
        self._risk_levels = {}
        for key, spec in levels.items():
            require(type(key) is int and 0 <= key <= 255, "RISK_LEVEL_INVALID")
            spec = mapping(spec, "RISK_LEVEL_INVALID")
            require(type(spec.get("requires_confirmation")) is bool, "RISK_CONFIRMATION_INVALID")
            self._risk_levels[key] = spec
        require(0 in self._risk_levels, "RISK_DEFAULT_MISSING")
        self._rules = safety.get("rules")
        require(isinstance(self._rules, list), "RISK_RULES_INVALID")
        rule_ids = set()
        for rule in self._rules:
            rule = mapping(rule, "RISK_RULE_INVALID")
            require(set(rule) <= {"id", "entity_id", "domain", "action", "risk_level", "warning", "condition"},
                    "RISK_RULE_FIELD_UNKNOWN")
            if "id" in rule:
                identifier = rule["id"]
                require(isinstance(identifier, str) and 0 < len(identifier) <= 128 and
                        identifier == identifier.strip() and identifier.isprintable(), "RISK_RULE_ID_INVALID")
                require(identifier.casefold() not in rule_ids, "RISK_RULE_ID_DUPLICATE")
                rule_ids.add(identifier.casefold())
            require(type(rule.get("risk_level")) is int and rule["risk_level"] in self._risk_levels,
                    "RISK_RULE_LEVEL_UNKNOWN")
            require(not rule.get("entity_id") or entity_id(rule["entity_id"]), "RISK_ENTITY_INVALID")
            require(not rule.get("domain") or rule["domain"] in set(DOMAIN_BY_CLASS.values()),
                    "RISK_DOMAIN_INVALID")
            require(not rule.get("action") or rule["action"] in READ_ACTIONS | CONTROL_ACTIONS,
                    "RISK_ACTION_INVALID")
            require(isinstance(rule.get("warning", ""), str), "RISK_WARNING_INVALID")
            if "condition" in rule:
                cond = mapping(rule["condition"], "RISK_CONDITION_INVALID")
                require(set(cond) == {"parameter", "operator", "value"} and
                        cond["parameter"] in {"position", "brightness_pct", "temperature"} and
                        cond["operator"] in {">", ">=", "<", "<=", "==", "!="} and finite(cond["value"]),
                        "RISK_CONDITION_INVALID")

    def _capability(self, device_class):
        cap = self._capabilities.get(device_class)
        if cap is None and device_class in SENSOR_CLASSES:
            cap = self._capabilities.get("sensor")
        return cap

    def validate_action(self, device_class, action):
        cap = self._capability(device_class)
        if cap is None:
            return False, "Unknown device class"
        if action in READ_ACTIONS:
            if cap.get("read_only") is True or action in cap.get("actions", []):
                return True, ""
            return False, "Read not supported for device class"
        if action not in CONTROL_ACTIONS or cap.get("read_only") or action not in cap.get("actions", []):
            return False, "Action not permitted"
        return True, ""

    def canonical_parameters(self, device_class, action, parameters):
        """Return exact canonical keys/values or None. No default capability bounds."""
        if not validate_parameters(action, parameters) or not self.validate_action(device_class, action)[0]:
            return None
        cap = self._capability(device_class)
        key = PARAM_KEYS.get(action)
        if key is None:
            return {}
        value = parameters[key]
        if action in ("set_color", "select_option"):
            field = "colors" if action == "set_color" else "options"
            options = [v for v in cap.get(field, []) if normalize(v) == normalize(value)]
            return {key: options[0]} if len(options) == 1 else None
        if action == "set_brightness" and cap.get("supports_dimmer") is not True:
            return None
        bounds = cap.get({"set_position": "position_range", "set_brightness": "brightness_range",
                          "set_temperature": "temperature_range"}[action])
        if bounds is None:
            # Percent scale is fixed for explicitly enabled dimmers only.
            if action != "set_brightness":
                return None
            bounds = [0, 100]
        return {key: value} if bounds[0] <= float(value) <= bounds[1] else None

    def get_risk(self, entity_id, domain, action, parameters):
        """All matching rules apply. Confirmation dominates non-confirmation."""
        import operator
        operators = {">": operator.gt, ">=": operator.ge, "<": operator.lt,
                     "<=": operator.le, "==": operator.eq, "!=": operator.ne}
        matches = [(0, "")]
        for rule in self._rules:
            if any(rule.get(k) and rule[k] != v for k, v in
                   (("entity_id", entity_id), ("domain", domain), ("action", action))):
                continue
            if "condition" in rule:
                cond = rule["condition"]
                try:
                    value = float(parameters[cond["parameter"]])
                    if not math.isfinite(value):
                        raise ValueError
                    if not operators[cond["operator"]](value, cond["value"]):
                        continue
                except (ValueError, KeyError, TypeError):
                    # An unevaluable safety condition must not lower protection.
                    pass
            matches.append((rule["risk_level"], rule.get("warning", "")))
        return max(matches, key=lambda match: (self.confirmation_required(match[0]), match[0]))

    def confirmation_required(self, risk_level):
        return self._risk_levels.get(risk_level, {}).get("requires_confirmation", True) is not False
