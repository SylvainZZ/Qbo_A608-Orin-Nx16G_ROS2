"""Strict, privacy-safe YAML loading and reference validation for Home Intent."""
from __future__ import annotations

import re
from pathlib import Path

import yaml

from .execution_policy import CONTROL_ACTIONS, READ_ACTIONS, DOMAIN_BY_CLASS
from .normalizer import normalize


class ReferenceError(ValueError):
    """Only stable codes and optional YAML line numbers; never private values."""


class _UniqueLoader(yaml.SafeLoader):
    def construct_mapping(self, node, deep=False):
        result = {}
        for key_node, value_node in node.value:
            # YAML merge keys would reintroduce silently overridden entries.
            if key_node.tag == "tag:yaml.org,2002:merge":
                raise ReferenceError(f"YAML_MERGE_UNSUPPORTED line={key_node.start_mark.line + 1}")
            key = self.construct_object(key_node, deep=deep)
            try:
                duplicate = key in result
            except TypeError:
                raise ReferenceError("YAML_INVALID_KEY") from None
            if duplicate:
                raise ReferenceError(f"YAML_DUPLICATE_KEY line={key_node.start_mark.line + 1}")
            result[key] = self.construct_object(value_node, deep=deep)
        return result


def require(condition, code):
    if not condition:
        raise ReferenceError(code)


def load_mapping(path: Path) -> dict:
    try:
        with path.open(encoding="utf-8") as fh:
            data = yaml.load(fh, Loader=_UniqueLoader)
    except (OSError, UnicodeError, yaml.YAMLError, RecursionError):
        raise ReferenceError("REFERENCE_UNREADABLE_OR_INVALID_YAML") from None
    require(isinstance(data, dict), "REFERENCE_NOT_MAPPING")
    return data


def mapping(value, code):
    require(isinstance(value, dict), code)
    return value


def strings(value, code):
    require(isinstance(value, list) and all(isinstance(v, str) and normalize(v) for v in value), code)
    return value


def entity_id(value):
    return isinstance(value, str) and re.fullmatch(r"[a-z0-9_]+\.[a-z0-9_]+", value) is not None


def load_actions(path):
    data = load_mapping(path)
    require(set(data) == {"control", "query"}, "ACTION_SECTIONS_INVALID")
    index = {}
    for family, allowed in (("control", CONTROL_ACTIONS), ("query", READ_ACTIONS)):
        entries = mapping(data[family], "ACTION_SECTION_INVALID")
        for action, spec in entries.items():
            require(action in allowed, "ACTION_WRONG_FAMILY_OR_UNKNOWN")
            spec = mapping(spec, "ACTION_SPEC_INVALID")
            verbs = strings(spec.get("verbs"), "ACTION_VERBS_INVALID")
            require(bool(verbs), "ACTION_VERBS_EMPTY")
            for verb in verbs:
                index.setdefault(normalize(verb), set()).add(action)
    require(all(v <= CONTROL_ACTIONS or v <= READ_ACTIONS for v in index.values()),
            "ACTION_FAMILY_COLLISION")
    return index


def load_areas(path):
    areas = mapping(load_mapping(path).get("areas"), "AREAS_INVALID")
    for key, spec in areas.items():
        require(isinstance(key, str) and bool(normalize(key)), "AREA_ID_INVALID")
        strings(mapping(spec, "AREA_INVALID").get("aliases", []), "AREA_ALIASES_INVALID")
    return areas


def load_aliases(path):
    data = load_mapping(path)
    result = {}
    for group in ("devices", "sensors"):
        entries = mapping(data.get(group, {}), "ALIASES_INVALID")
        for key, spec in entries.items():
            require(isinstance(key, str) and bool(normalize(key)), "ALIAS_ID_INVALID")
            spec = mapping(spec, "ALIAS_SPEC_INVALID")
            strings(spec.get("aliases", []), "ALIAS_LIST_INVALID")
            kind = spec.get("device_class", "")
            require(isinstance(kind, str) and (not kind or kind in DOMAIN_BY_CLASS), "ALIAS_CLASS_INVALID")
            target = spec.get("entity_id", "")
            require(isinstance(target, str) and (not target or entity_id(target)), "ALIAS_ENTITY_INVALID")
            require(bool(target or kind), "ALIAS_TARGET_MISSING")
            if target and kind:
                require(target.split(".")[0] == DOMAIN_BY_CLASS[kind], "ALIAS_DOMAIN_MISMATCH")
        result[group] = entries
    return result


def load_objects(path, key):
    rows = load_mapping(path).get(key)
    require(isinstance(rows, list), "OBJECTS_INVALID")
    for row in rows:
        row = mapping(row, "OBJECT_INVALID")
        target, kind = row.get("entity_id"), row.get("device_class")
        require(entity_id(target), "OBJECT_ENTITY_INVALID")
        require(isinstance(kind, str) and kind in DOMAIN_BY_CLASS, "OBJECT_CLASS_INVALID")
        require(target.split(".")[0] == DOMAIN_BY_CLASS[kind], "OBJECT_DOMAIN_MISMATCH")
        for field in ("area", "label"):
            require(isinstance(row.get(field, ""), str), "OBJECT_TEXT_INVALID")
        require(type(row.get("label_is_alias", True)) is bool, "OBJECT_LABEL_ALIAS_INVALID")
        strings(row.get("aliases", []), "OBJECT_ALIASES_INVALID")
    return rows
