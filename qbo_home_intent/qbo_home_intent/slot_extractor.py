"""Deterministic single-intent grammar: no last-match wins, no guessed targets."""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from decimal import Decimal, InvalidOperation
from pathlib import Path

from .classifier import (CANCEL, QUESTION, NEGATION, STATUS, family, matches,
                         INTENT_CANCEL, INTENT_UNKNOWN, INTENT_STATUS, INTENT_CONTROL)
from .execution_policy import CONTROL_ACTIONS, CONTROL_DOMAINS, DOMAIN_BY_CLASS, PARAM_KEYS, READ_ACTIONS, SENSOR_CLASSES
from .normalizer import normalize
from .private_data import private_resource
from .reference import load_actions, load_areas, load_aliases

_NUMBER = re.compile(r"(?<![\w.])([+-]?(?:\d+(?:\.\d+)?|\.\d+))(?![\w.])")
_UNIT = re.compile(r"^\s*(%|pour\s*cents?|°\s*c?|degres?(?:\s+celsius)?|celsius)(?!\w)")
_ENTITY = re.compile(r"(?<!\w)[a-z][a-z0-9_]*\.[a-z][a-z0-9_]*(?!\w)")
# Only explicit property-bearing phrases, not isolated words or arbitrary
# overlapping labels. These remain subject to the private action catalog.
_PROPERTY_ACTIONS = {
    "regle la luminosite": ("set_brightness", "luminosite"),
    "luminosite a": ("set_brightness", "luminosite"),
    "regle la temperature": ("set_temperature", "temperature"),
    "temperature a": ("set_temperature", "temperature"),
}
_ADJUST_PREFIX = re.compile(r"^(?:qbo )?(positionne|regle)(?= |$)")
_VALUE_CONNECTOR = re.compile(r"(?<!\w)a(?= [+-]?(?:\d|\.\d))")
# Grammar words are not interpreted as target/action/value. Unknown modifiers
# cause abstention rather than silently dropping a second command or target.
_FILLER = frozenset("qbo bonjour salut stp svp s il te vous plait merci je voudrais veux peux pourrais "
                    "pourrais tu pouvez peux tu me le la les l un une de des du dans au aux a en sur "
                    "pour est ce que il elle quel quelle mon ma mes ton ta tes d".split())


@dataclass
class Slots:
    action: str = ""
    area: str = ""
    device_class: str = ""
    name: str = ""
    entity_id: str = ""
    parameters: dict[str, str] = field(default_factory=dict)
    intent_type: int = INTENT_UNKNOWN
    reason: str = ""
    missing_slot: str = ""


class SlotExtractor:
    def __init__(self, actions_path: Path | None = None, areas_path: Path | None = None,
                 aliases_path: Path | None = None, objects=()):
        objects = tuple(objects)
        self._action_map = load_actions(actions_path or private_resource("config/actions.yaml"))
        self._declared_actions = set().union(*self._action_map.values())
        # Fixed interrogative variants of a declared read, never new control
        # vocabulary or a change to the user's private action policy.
        if "read_temperature" in self._declared_actions:
            for phrase in ("quelle temperature fait il", "quel temperature fait il", "combien fait il"):
                if not self._action_map.get(phrase, set()) & CONTROL_ACTIONS:
                    self._action_map.setdefault(phrase, set()).add("read_temperature")
        self._area_map = {}
        self._device_map = {}
        self._object_areas = {obj["entity_id"]: obj.get("area", "") for obj in objects}
        self._object_classes = {obj["entity_id"]: obj["device_class"] for obj in objects}
        for area, spec in load_areas(areas_path or private_resource("config/areas.yaml")).items():
            for alias in [area, *spec.get("aliases", [])]:
                self._area_map.setdefault(normalize(alias), set()).add(area)
        for group in load_aliases(aliases_path or private_resource("config/aliases.yaml")).values():
            for key, spec in group.items():
                target, kind = spec.get("entity_id", ""), spec.get("device_class", "")
                for alias in [key, *spec.get("aliases", [])]:
                    self._device_map.setdefault(normalize(alias), set()).add((target, kind))
        for obj in objects:
            target, kind = obj["entity_id"], obj["device_class"]
            # A HA display label is not an explicit conversation alias.
            # A label equal to a known area name/alias must remain an area,
            # even if it happens to be the label of one particular device.
            label = normalize(obj.get("label", ""))
            if label and obj.get("label_is_alias", True) and label not in self._area_map:
                self._device_map.setdefault(label, set()).add((target, kind))
            for alias in obj.get("aliases", []):
                if alias:
                    self._device_map.setdefault(normalize(alias), set()).add((target, kind))

    @staticmethod
    def _property_not_target(text, hit, action_hits):
        start, end, targets = hit
        # A quantity name inside an explicit adjustment phrase can also be
        # a sensor alias. That grammatical occurrence names a property, not
        # an actuator. A separate occurrence of the alias is never removed.
        for a, b, values in action_hits:
            spec = _PROPERTY_ACTIONS.get(text[a:b])
            if (spec and values == {spec[0]} and a <= start and end <= b
                    and text[start:end] == spec[1]
                    and all((target.startswith("sensor.") if target else kind in SENSOR_CLASSES)
                            for target, kind in targets)):
                return True
        return False

    def _split_adjustment(self, text, slots, device_spans, covered):
        """Recognize a declared split verb/payload, without absorbing targets.

        'positionne <cover> a N' is a grammatical variant of the configured
        'positionne a'. 'regle <climate> a N degrees' explicitly requests a
        temperature, not an inferred capability. Missing/unknown target,
        unit or another action never produce a fallback guess.
        """
        prefix = _ADJUST_PREFIX.match(text)
        if not prefix or not device_spans:
            return None
        kind = slots.device_class or self._object_classes.get(slots.entity_id, "")
        choices = {"positionne": ("set_position", "cover", "positionne a"),
                   "regle": ("set_temperature", "climate", "regle la temperature")}
        action, required, declared_phrase = choices[prefix[1]]
        if kind != required or self._action_map.get(declared_phrase) != {action}:
            return None
        # The connector must follow *all* recognized scope/target words,
        # not appear inside an alias or a second target after the value.
        connectors = [m for m in _VALUE_CONNECTOR.finditer(text)
                      if prefix.end() < m.start() and all(prefix.end() <= a and b <= m.start()
                                                         for a, b in covered)]
        if len(connectors) != 1:
            return None
        connector = connectors[0]
        if action == "set_temperature":
            number = _NUMBER.search(text, connector.end())
            unit = _UNIT.match(text[number.end():]) if number else None
            if not unit or normalize(unit.group().strip()).replace(" ", "") in ("%", "pourcent", "pourcents"):
                return None
        return (prefix.start(), prefix.end(), {action}), connector.span()

    def _incomplete_adjustment(self, text, slots, covered):
        # A generic 'regle <known target>' does not specify which parameter
        # or operating mode. It is an action request requiring clarification,
        # not a setpoint command. No unrecognized word may be swallowed.
        prefix = _ADJUST_PREFIX.match(text)
        if not prefix or prefix[1] != "regle":
            return False
        kind = slots.device_class or self._object_classes.get(slots.entity_id, "")
        if kind not in {"light", "cover", "climate", "select"}:
            return False
        if not any(self._action_map.get(p) == {a} for p, a in (
                ("regle la luminosite", "set_brightness"), ("regle a", "set_position"),
                ("regle la temperature", "set_temperature"))):
            return False
        if any(a < prefix.end() for a, _ in covered):
            return False
        remaining = list(text)
        for a, b in [prefix.span(), *covered]:
            remaining[a:b] = " " * (b - a)
        return all(token in _FILLER for token in "".join(remaining).split())

    def extract(self, normalized_text: str) -> Slots:
        text = normalized_text
        slots = Slots()
        def fail(reason, missing=""):
            slots.reason, slots.missing_slot = reason, missing
            return slots
        if not text or len(text) > 512:
            return fail("TEXT_INVALID")
        if CANCEL.search(text):
            slots.intent_type = INTENT_CANCEL
            return fail("CANCELLED")
        if NEGATION.search(text):
            return fail("NEGATED_OR_EXCLUDED")
        if re.search(r"\b(et puis|puis|ensuite|ou|tous|toutes|tout|chaque|sauf|si|quand|demain)\b", text):
            return fail("COMPOUND_OR_CONDITIONAL", "action")

        covered = []
        area_hits = matches(text, self._area_map)
        areas = set().union(*(values for _, _, values in area_hits))
        if len(areas) > 1:
            return fail("AREA_AMBIGUOUS", "area")
        slots.area = next(iter(areas), "")
        covered += [(a, b) for a, b, _ in area_hits]

        action_hits = matches(text, self._action_map)
        device_hits = [hit for hit in matches(text, self._device_map)
                       if not self._property_not_target(text, hit, action_hits)]
        # Explicit aliases can also accidentally coincide with a room name.
        # Interpret that span as a room, not as a second target. Without any
        # independent target evidence, an explicitly dual-use term requires
        # clarification instead of silently choosing its equipment meaning.
        area_spans = [(a, b) for a, b, _ in area_hits]
        def in_area_span(start, end):
            return any(a <= start and end <= b for a, b in area_spans)
        unambiguous_hits = [(a, b, values) for a, b, values in device_hits
                            if not in_area_span(a, b)]
        direct_hits = [m for m in _ENTITY.finditer(text) if not in_area_span(*m.span())]
        if len(unambiguous_hits) != len(device_hits) and not (unambiguous_hits or direct_hits):
            return fail("TARGET_AMBIGUOUS", "name")
        device_hits = unambiguous_hits
        targets = set()
        for _, _, values in device_hits:
            generic = {kind for target, kind in values if not target}
            concrete = {(target, kind) for target, kind in values if target}
            if generic:
                # A generic alias must not silently become a particular object
                # merely because an inventory object carries that same alias.
                if len(generic) != 1 or any(kind and kind not in generic for _, kind in concrete):
                    return fail("TARGET_AMBIGUOUS", "name")
                targets.update(("", kind) for kind in generic)
            else:
                if len({target for target, _ in concrete}) > 1 and slots.area:
                    in_area = {(target, kind) for target, kind in concrete
                               if self._object_areas.get(target) == slots.area}
                    if in_area:
                        concrete = in_area
                targets.update(concrete)
        ids = {target for target, _ in targets if target}
        classes = {kind for _, kind in targets if kind}
        # A class alias and a direct alias can agree on one object.
        ids.update(m.group() for m in direct_hits)
        if len(ids) > 1 or len(classes) > 1:
            return fail("TARGET_AMBIGUOUS", "name")
        slots.entity_id = next(iter(ids), "")
        slots.device_class = next(iter(classes), "")
        covered += [(a, b) for a, b, _ in device_hits] + [m.span() for m in direct_hits]

        # A leading "est-ce que" is a question wrapper, not a second
        # independent action when followed by one declared state predicate.
        # Do not suppress repetitions of actual requests or control verbs.
        if len(action_hits) == 2:
            start, end, values = action_hits[0]
            other = action_hits[1]
            if (text[:start].strip() in ("", "qbo") and text[start:end] == "est ce que"
                    and values == {"read_state"} and other[2] == {"read_state"}
                    and text[other[0]:other[1]] in {
                        "est allume", "est allumee", "est eteint", "est eteinte",
                        "est ouvert", "est ouverte", "est ferme", "est fermee",
                    }):
                covered.append((start, end))
                action_hits = [other]
        if not action_hits:
            device_spans = [(a, b) for a, b, _ in device_hits] + [m.span() for m in direct_hits]
            split = self._split_adjustment(text, slots, device_spans, covered)
            if split:
                action_hit, connector_span = split
                action_hits = [action_hit]
                covered.append(connector_span)
            elif self._incomplete_adjustment(text, slots, covered):
                slots.intent_type = INTENT_CONTROL
                return fail("ACTION_UNSPECIFIED", "action")
        # An exact known object can answer a generic interrogative ("quelle
        # est la ...", "combien y a-t-il de ..."). Only a single direct
        # entity alias enables this fallback. All remaining words still
        # have to be recognized; a query cannot be transformed into control.
        if not action_hits and slots.entity_id and slots.entity_id in self._object_classes:
            prefix = re.match(r"^(?:qbo )?(?:quel(?:le)? est (?:le|la|les|l)|combien y a t il de)(?= |$)", text)
            kind = self._object_classes[slots.entity_id]
            inferred = {"temperature": "read_temperature", "power": "read_power",
                        "energy": "read_energy"}.get(kind, "read_state")
            if prefix and inferred in self._declared_actions:
                action_hits = [(prefix.start(), prefix.end(), {inferred})]
        actions = set().union(*(values for _, _, values in action_hits))
        slots.intent_type = family(actions)
        if not actions:
            slots.intent_type = INTENT_STATUS if STATUS.search(text) else INTENT_UNKNOWN
            return fail("ACTION_UNKNOWN")
        if QUESTION.search(text) and actions & CONTROL_ACTIONS:
            return fail("QUERY_CONTROL_CONFLICT")
        # A shared verb can be resolved by a declared device class/domain;
        # two separate verbs are never combined into a command.
        if len(action_hits) != 1:
            return fail("MULTIPLE_ACTIONS", "action")
        if len(actions) > 1:
            domain = DOMAIN_BY_CLASS.get(slots.device_class) or slots.entity_id.partition(".")[0]
            actions = {a for a in actions if domain in CONTROL_DOMAINS.get(a, set())}
        if len(actions) != 1:
            return fail("ACTION_AMBIGUOUS", "action")
        slots.action = next(iter(actions))
        # For a read-only question about a room being lit, the explicit
        # lit/unlit predicate identifies a light category; resolution still
        # requires exactly one object. Never infer a control target this way.
        if (slots.action == "read_state" and slots.area and not slots.entity_id and not slots.device_class
                and any(text[a:b] in {"est allume", "est allumee", "est eteint", "est eteinte",
                                     "est il allume", "est elle allumee", "est il eteint", "est elle eteinte"}
                        for a, b, _ in action_hits)):
            slots.device_class = "light"
        covered += [(a, b) for a, b, _ in action_hits]

        # Remove matched aliases/actions before extracting values. Room numbers
        # and entity identifiers must never be treated as numeric parameters.
        remaining = list(text)
        for a, b in covered:
            remaining[a:b] = " " * (b - a)
        rest = "".join(remaining)
        numbers = list(_NUMBER.finditer(rest))
        key = PARAM_KEYS.get(slots.action)
        if key in ("position", "brightness_pct", "temperature"):
            if len(numbers) != 1:
                return fail("VALUE_MISSING_OR_MULTIPLE", "value")
            number = numbers[0]
            unit = _UNIT.match(rest[number.end():])
            suffix = normalize(unit.group().strip()) if unit else ""
            percent = suffix.replace(" ", "") in ("%", "pourcent", "pourcents")
            temperature = bool(suffix and not percent)
            if (key == "temperature" and percent) or (key != "temperature" and temperature):
                return fail("UNIT_MISMATCH")
            try:
                value = Decimal(number[1])
                slots.parameters[key] = format(value, "f")
            except InvalidOperation:
                return fail("VALUE_INVALID")
            rest = rest[:number.start()] + " " + rest[number.end() + (unit.end() if unit else 0):]
        elif key in ("color_name", "option"):
            # Exact normalized multiword options are validated by the catalog.
            value = " ".join(rest.split())
            # Strip only leading/trailing grammatical words; internal option
            # words must remain part of the exact canonical spelling.
            tokens = value.split()
            while tokens and tokens[0] in _FILLER:
                tokens.pop(0)
            while tokens and tokens[-1] in {"merci", "stp", "svp"}:
                tokens.pop()
            value = " ".join(tokens)
            if not value:
                return fail("VALUE_MISSING_OR_MULTIPLE", "value")
            slots.parameters[key] = value
            rest = ""
        elif numbers:
            return fail("UNEXPECTED_VALUE")
        if any(token not in _FILLER for token in rest.split()):
            return fail("UNRECOGNIZED_WORDS", "name")
        if not (slots.entity_id or slots.area or slots.device_class or slots.name):
            return fail("TARGET_MISSING", "name")
        return slots
