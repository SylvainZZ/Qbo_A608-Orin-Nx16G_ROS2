"""Experimental, exact diagnostic lookup. No ROS, model, FAISS or action."""
from collections import defaultdict
from copy import deepcopy
from dataclasses import dataclass
import unicodedata

from qbo_driver.qbo_aiml.answer_policy import entry_identity, normalize_severity, render_answer


def canonical(text):
    """Only case, Unicode composition and whitespace; preserve punctuation/signs."""
    if not isinstance(text, str):
        return ""
    return " ".join(unicodedata.normalize("NFC", text).casefold().split())


# Explicit experimental routes, including the node-qualified ROS status names.
# No inference from keywords or partial hardware names.
_SCOPES = {
    ("motor", "Qboard_1"): ("Base Controller",),
    ("sensors", "Qboard_1"): ("Sensor Controller",),
    ("battery", "Qboard_3"): ("Battery Controller",),
    ("imu", "Qboard_4"): ("IMU Controller",),
    ("lcd", "LCD"): ("LCD Controller", "LCD"),
    ("mouth", "Qboard_5"): ("Mouth Controller",),
    ("head_pan_joint", "dynamixel"): ("head_pan_joint", "qbo_dynamixel: head_pan_joint"),
    ("head_tilt_joint", "dynamixel"): ("head_tilt_joint", "qbo_dynamixel: head_tilt_joint"),
}
# The QA corpus groups Orin events under one component. Bind each explicitly
# to its status category rather than accepting a temperature error on Power.
_ORIN = {
    "A608 Power": ("Power data unavailable", "Power overload", "High power"),
    "A608 Temp": ("Temperature data unavailable", "Overheat", "High temp"),
    "A608 Fan/RAM/CPU": ("Fan speed unavailable", "Fan not running!", "Fan speed low",
                          "RAM avg (error)", "CPU avg (error)", "GPU avg (error)",
                          "RAM avg (warn)", "CPU avg (warn)", "GPU avg (warn)"),
    "A608 Network": ("No network or no internet access",),
}
_ORIN_SCOPE = {canonical(event): category for category, events in _ORIN.items()
               for event in events}


def keys_for(entry, message):
    meta = entry["meta"]
    domain, component = meta.get("domain"), meta.get("component")
    if (domain, component) == ("hardware", "orin-nx-16g"):
        category = _ORIN_SCOPE.get(canonical(message))
        if not category:
            raise ValueError(f"Unregistered Orin event: {message!r}")
        return [(component, category), (component, "OrinA608Diag_node: " + category)]
    categories = _SCOPES.get((domain, component))
    if not categories:
        raise ValueError(f"Unregistered diagnostic scope: {domain!r}/{component!r}")
    hardware = ("dynamixel", "qbo_dynamixel") if component == "dynamixel" else (component,)
    return [(hw, cat) for hw in hardware for cat in categories]


@dataclass(frozen=True)
class DiagnosticDecision:
    reason: str
    item: object = None
    answer: str | None = None


class DiagnosticLookup:
    """Snapshot known events; detect conflicts before selecting any answer."""
    def __init__(self, pairs):
        table = defaultdict(dict)
        identities = set()
        self.variant_count = 0
        for pair in pairs:
            item = pair["entry"]
            if item.get("meta", {}).get("intent_kind") != "diagnostic":
                continue
            message = canonical(pair["question"])
            severity = normalize_severity(item["meta"].get("severity_min"))
            if not message or not severity:
                raise ValueError("Invalid diagnostic message or severity in corpus")
            identity = entry_identity(item)
            identities.add(identity)
            self.variant_count += 1
            for hw, category in keys_for(item, message):
                table[(canonical(hw), canonical(category), severity, message)][identity] = deepcopy(item)
        if not table:
            raise ValueError("Empty diagnostic lookup")
        self.entry_count = len(identities)
        self.key_count = len(table)
        self.collision_count = sum(len(items) > 1 for items in table.values())
        self._table = table
        self._routes = {(hw, cat) for hw, cat, _, _ in table}

    def resolve(self, key, severity, message, params=None):
        if not isinstance(key, str) or key.count("|") != 1:
            return DiagnosticDecision("invalid_key")
        route = tuple(canonical(part) for part in key.split("|"))
        if route not in self._routes:
            return DiagnosticDecision("unknown_route")
        severity = normalize_severity(severity)
        if not severity:
            return DiagnosticDecision("invalid_severity")
        message = canonical(message)
        if not message:
            return DiagnosticDecision("invalid_message")
        matches = self._table.get((*route, severity, message), {})
        if not matches:
            return DiagnosticDecision("unknown_event_or_severity")
        if len(matches) != 1:
            return DiagnosticDecision("ambiguous_event")
        item = deepcopy(next(iter(matches.values())))
        if params is not None and not isinstance(params, dict):
            return DiagnosticDecision("invalid_parameters")
        answer = render_answer(item, params or {}, lambda answers: answers[0])
        if answer is None:
            return DiagnosticDecision("missing_parameters")
        return DiagnosticDecision("matched", item, answer)
