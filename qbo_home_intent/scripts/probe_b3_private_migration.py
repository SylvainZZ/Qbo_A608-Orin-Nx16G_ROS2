#!/usr/bin/env python3
"""B3.1 migration: preview in memory, explicit token-bound apply with backup.

Only fixed filenames, schema codes, line numbers, counts and plan token
are printed. No HA or ROS; no private data is published.
"""
from __future__ import annotations

import argparse
import copy
import hashlib
import io
import os
import re
import stat
from datetime import datetime, timezone
from pathlib import Path
import sys
import tempfile
import unittest
from dataclasses import dataclass, field

import yaml
from yaml.nodes import MappingNode, ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.execution_policy import CONTROL_ACTIONS, READ_ACTIONS, SENSOR_CLASSES
from qbo_home_intent.private_data import private_resource, private_root
from qbo_home_intent.reference import (
    ReferenceError, load_aliases, load_areas, load_mapping, load_objects,
)
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.validator import IntentValidator

_RESOURCES = (
    "config/actions.yaml", "config/areas.yaml", "config/aliases.yaml",
    "knowledge/home_objects.yaml", "knowledge/virtual_objects.yaml",
    "config/capabilities.yaml", "config/safety.yaml",
)
_STR = "tag:yaml.org,2002:str"
_BOOL = "tag:yaml.org,2002:bool"
_MERGE = "tag:yaml.org,2002:merge"


@dataclass
class MemoryFile:
    text: str = field(repr=False)

    def open(self, encoding="utf-8"):
        return io.StringIO(self.text)


@dataclass
class Plan:
    messages: list[str] = field(default_factory=list)
    candidate: MemoryFile | None = field(default=None, repr=False)
    source_candidate: MemoryFile | None = field(default=None, repr=False)
    original: bytes = field(default=b"", repr=False)
    historical_aliases: list[dict] = field(default_factory=list, repr=False)
    review: int = 0


def equal_data(a, b):
    """Typed equality; preserve sequence order, ignore mapping order."""
    if type(a) is not type(b):
        return False
    if isinstance(a, dict):
        return (len(a) == len(b) and all(any(equal_data(k, kk) and equal_data(v, vv)
                for kk, vv in b.items()) for k, v in a.items()))
    if isinstance(a, list):
        return len(a) == len(b) and all(equal_data(x, y) for x, y in zip(a, b))
    return a == b


def line(node):
    return node.start_mark.line + 1



def last_content_end(node):
    """End of actual syntax, not the next key's mark for block containers."""
    if isinstance(node, MappingNode) and not node.flow_style and node.value:
        return max(max(last_content_end(k), last_content_end(v)) for k, v in node.value)
    if isinstance(node, SequenceNode) and not node.flow_style and node.value:
        return max(last_content_end(v) for v in node.value)
    return node.end_mark.index


def whole_line_span(text, node, end):
    start = node.start_mark.index - node.start_mark.column
    if end <= start:
        raise ValueError("invalid span")
    # Block scalars can end at the very beginning of the next line.
    if end == len(text) or text[end - 1] == "\n":
        return start, end
    newline = text.find("\n", end)
    return start, len(text) if newline < 0 else newline + 1


def apply_source_edits(text, edits):
    selected = []
    for start, end, value in sorted(edits, key=lambda e: (e[0], -e[1])):
        if selected and start < selected[-1][1]:
            if end <= selected[-1][1] and selected[-1][2] == "":
                continue  # redundant edit inside a removed duplicate
            raise ValueError("overlapping edits")
        selected.append((start, end, value))
    for start, end, value in reversed(selected):
        text = text[:start] + value + text[end:]
    return text


def preview_text(relative, text):
    plan = Plan(original=text.encode("utf-8"))
    edits = []
    editable = True
    loader = yaml.SafeLoader("")
    try:
        # Avoid alias expansion and ambiguous source locations.
        if any(getattr(event, "anchor", None) is not None
               for event in yaml.parse(text, Loader=yaml.SafeLoader)):
            plan.messages.append("BLOCK YAML_ANCHOR_REVIEW")
            return plan
        root = yaml.compose(text, Loader=yaml.SafeLoader)
        if not isinstance(root, MappingNode):
            plan.messages.append("BLOCK ROOT_NOT_MAPPING")
            return plan

        def decode(node):
            return loader.construct_object(node, deep=True)

        old = copy.deepcopy(decode(root))
        expected = copy.deepcopy(old)
        blocked = False
        for key in old:
            if not isinstance(key, str):
                raise ValueError("invalid root key")

        def duplicates(node, path=()):
            nonlocal blocked, editable
            if isinstance(node, SequenceNode):
                for i, item in enumerate(node.value):
                    duplicates(item, path + (i,))
                return
            if not isinstance(node, MappingNode):
                return
            seen = {}
            remove = set()
            for i, (key, value) in enumerate(node.value):
                if not isinstance(key, ScalarNode) or key.tag == _MERGE:
                    plan.messages.append(f"BLOCK UNSUPPORTED_KEY line={line(key)}")
                    blocked = True
                    continue
                decoded_key = decode(key)
                if decoded_key in seen:
                    j, prior_key, prior_value = seen[decoded_key]
                    a, b = decode(prior_value), decode(value)
                    pair = f"previous={line(prior_key)} repeated={line(key)}"
                    if equal_data(a, b):
                        plan.messages.append(f"KEEP_LAST_EQUIVALENT {pair}")
                        remove.add(j)
                    elif isinstance(a, dict) and isinstance(b, dict):
                        left_only, right_only = a.keys() - b.keys(), b.keys() - a.keys()
                        differences = sum(not equal_data(a[k], b[k]) for k in a.keys() & b.keys())
                        counts = (f"old_only={len(left_only)} new_only={len(right_only)} "
                                  f"common_changed={differences}")
                        if (relative == "config/actions.yaml" and not path and decoded_key == "query"
                            and left_only and not right_only and not differences
                            and set(b) <= READ_ACTIONS and left_only <= CONTROL_ACTIONS
                            and isinstance(old.get("control"), dict)
                            and all(k in old["control"] and equal_data(a[k], old["control"][k])
                                    for k in left_only)):
                            plan.messages.append(f"KEEP_LAST_MISPLACED_CONTROL_ALREADY_PRESENT {pair} {counts}")
                            remove.add(j)
                        elif (relative == "config/aliases.yaml" and not path and decoded_key == "sensors"
                              and left_only and not right_only and not differences
                              and all(isinstance(a[k], dict) for k in left_only)):
                            # Preserve old *effective* aliases; do not activate
                            # definitions previously overwritten by last-key wins.
                            plan.historical_aliases.extend(a[k] for k in left_only)
                            plan.messages.append(f"KEEP_LAST_RETAIN_HISTORICAL_FOR_REVIEW {pair} {counts}")
                            plan.review += 1
                            remove.add(j)
                        else:
                            plan.messages.append(f"BLOCK DIVERGENT_MAPPING {pair} {counts}")
                            blocked = True
                    else:
                        plan.messages.append(f"BLOCK DIVERGENT_VALUE {pair}")
                        blocked = True
                seen[decoded_key] = (i, key, value)
                duplicates(value, path + (decoded_key,))
            for i in remove:
                key, value = node.value[i]
                start, end = whole_line_span(text, key, max(last_content_end(key), last_content_end(value)))
                prefix = text[start:key.start_mark.index]
                if node.flow_style or prefix.strip():
                    editable = False
                else:
                    edits.append((start, end, ""))
            node.value[:] = [pair for i, pair in enumerate(node.value) if i not in remove]

        duplicates(root)
        if blocked:
            return plan

        def field_node(node, name):
            if isinstance(node, MappingNode):
                return next((v for k, v in node.value if isinstance(k, ScalarNode) and k.value == name), None)
            return None

        if relative == "config/capabilities.yaml":
            caps_node = field_node(root, "capabilities")
            if isinstance(caps_node, MappingNode):
                for kind_node, cap_node in caps_node.value:
                    kind = decode(kind_node)
                    options = field_node(cap_node, "options")
                    if isinstance(options, SequenceNode):
                        for index, option in enumerate(options.value):
                            if isinstance(option, ScalarNode) and option.tag == _BOOL:
                                if option.value.lower() in ("off", "on"):
                                    expected["capabilities"][kind]["options"][index] = option.value
                                    edits.append((option.start_mark.index, option.end_mark.index, '"' + option.value + '"'))
                                    option.tag = _STR
                                    plan.messages.append(f"QUOTE_ON_OFF_OPTION line={line(option)}")
                                else:
                                    plan.messages.append(f"BLOCK OPTION_BOOLEAN_REVIEW line={line(option)}")
                                    return plan
                    cap = old["capabilities"][kind]
                    if "set_color" in cap.get("actions", []) and not cap.get("colors"):
                        plan.messages.append("REVIEW COLOR_CATALOG_MISSING")
                        plan.review += 1

        if relative == "config/safety.yaml":
            rules = expected.get("rules")
            if isinstance(rules, list):
                identifiers = sum(isinstance(rule, dict) and "id" in rule for rule in rules)
                if identifiers:
                    plan.messages.append(f"RULE_ID_METADATA_PRESERVED count={identifiers}")

        if relative == "knowledge/virtual_objects.yaml":
            rows = field_node(root, "virtual_objects")
            if isinstance(rows, SequenceNode) and isinstance(old.get("virtual_objects"), list):
                retained = []
                retained_values = []
                archived = []
                for i, (row, value) in enumerate(zip(rows.value, old["virtual_objects"]), 1):
                    if isinstance(value, dict) and value.get("entity_id") == "":
                        plan.messages.append(f"ARCHIVE_ONLY_VIRTUAL row={i} line={line(row)}")
                        plan.review += 1
                        archived.append(row)
                    else:
                        retained.append(row)
                        retained_values.append(value)
                if archived:
                    if rows.flow_style:
                        if not retained:
                            edits.append((rows.start_mark.index, rows.end_mark.index, "[]"))
                        else:
                            editable = False
                    else:
                        for index, row in enumerate(archived):
                            start, end = whole_line_span(text, row, last_content_end(row))
                            prefix = text[start:row.start_mark.index]
                            if re.fullmatch(r"[ \t]*-[ \t]*", prefix) is None:
                                editable = False
                            else:
                                replacement = ""
                                if index == 0 and not retained:
                                    newline = "\r\n" if "\r\n" in text else "\n"
                                    replacement = prefix.split("-", 1)[0] + "[]" + newline
                                edits.append((start, end, replacement))
                rows.value[:] = retained
                expected["virtual_objects"] = retained_values

        # Structural preview, independently verified against original effective data.
        candidate = yaml.serialize(root, Dumper=yaml.SafeDumper)
        memo = MemoryFile(candidate)
        # Apply the *real* strict loader and verify against old effective data
        # with only the explicitly reported transformations above.
        if not equal_data(load_mapping(memo), expected):
            plan.messages.append("BLOCK EFFECTIVE_DATA_CHANGED_UNEXPECTEDLY")
            return plan
        plan.messages.append("EFFECTIVE_DATA_CHECK PASS")
        plan.candidate = memo
        if editable:
            try:
                proposed = MemoryFile(apply_source_edits(text, edits))
                if not equal_data(load_mapping(proposed), expected):
                    raise ValueError("source edit differs")
                plan.source_candidate = proposed
                plan.messages.append("SOURCE_EDIT_CHECK PASS")
            except Exception:
                plan.messages.append("BLOCK SOURCE_EDIT_CHECK_FAILED")
        else:
            plan.messages.append("BLOCK SOURCE_LAYOUT_REQUIRES_MANUAL_REVIEW")
        return plan
    except Exception:
        plan.messages.append("BLOCK PREVIEW_UNREADABLE_OR_UNSUPPORTED")
        plan.candidate = None
        return plan
    finally:
        loader.dispose()


def preview_resource(relative, resource):
    try:
        return preview_text(relative, resource(relative).read_bytes().decode("utf-8"))
    except Exception:
        return Plan(messages=["BLOCK RESOURCE_UNREADABLE_OR_MISSING"])


def schema_check(fn):
    try:
        fn()
        return "PASS"
    except ReferenceError as exc:
        return "FAIL " + str(exc)
    except Exception:
        return "FAIL RESOURCE_INVALID_OR_MISSING"


def build_plans(resource):
    return {relative: preview_resource(relative, resource) for relative in _RESOURCES}


def plan_token(plans):
    if any(p.source_candidate is None for p in plans.values()):
        return None
    h = hashlib.sha256(b"qbo-b3.1-source-migration-v1")
    for relative in _RESOURCES:
        plan = plans[relative]
        h.update(relative.encode("utf-8") + b"\0")
        h.update(hashlib.sha256(plan.original).digest())
        h.update(hashlib.sha256(plan.source_candidate.text.encode("utf-8")).digest())
    return h.hexdigest()


def audit(resource=private_resource, plans=None):
    """Assemble sanitized lines; never return a private value or serialized candidate."""
    if plans is None:
        plans = build_plans(resource)
    lines = []
    for relative, plan in plans.items():
        lines.append(Path(relative).name + ":")
        lines.extend("  " + message for message in plan.messages)
    def candidate(relative):
        value = plans[relative].candidate
        if value is None:
            raise ValueError("candidate unavailable")
        return value

    # Check capabilities and safety independently so one schema error does not
    # hide the other. The synthetic neutral counterpart is never installed.
    neutral_safety = MemoryFile("risk_levels: {0: {requires_confirmation: true}}\nrules: []\n")
    neutral_cap = MemoryFile("capabilities: {}\n")
    lines.append("capability schema: " + schema_check(lambda: IntentValidator(
        candidate("config/capabilities.yaml"), neutral_safety)))
    lines.append("safety schema: " + schema_check(lambda: IntentValidator(
        neutral_cap, candidate("config/safety.yaml"))))

    try:
        objects = load_objects(candidate("knowledge/home_objects.yaml"), "objects")
        virtual = load_objects(candidate("knowledge/virtual_objects.yaml"), "virtual_objects")
        ids = {o["entity_id"]: o for o in objects + virtual}
        historical = plans["config/aliases.yaml"].historical_aliases
        known_historical = sum(bool(a.get("entity_id") in ids) for a in historical)
        lines.append(f"historical sensor aliases: total={len(historical)} "
                     f"target_in_inventory={known_historical} "
                     f"target_not_in_inventory={len(historical)-known_historical}")
        counts = independent_counts(candidate)
        lines.append("independent inventory checks: " + " ".join(f"{k}={v}" for k, v in counts.items()))
    except Exception:
        lines.append("independent inventory checks: NOT_AVAILABLE")

    strict = check_references(candidate)
    lines.append("Predicted B3 checks (in-memory proposal, NOT installed):")
    lines.extend(f"  {name}: {result}" for name, result in strict.items())
    passing = sum(result == "PASS" for result in strict.values())
    lines.append(f"B3.1 DRY-RUN: predicted={passing}/{len(strict)} "
                 f"candidate_files={sum(p.candidate is not None for p in plans.values())}/{len(plans)} "
                 f"review_items={sum(p.review for p in plans.values())}; NO FILES WRITTEN")
    token = plan_token(plans)
    lines.append("APPLY_PLAN_TOKEN=" + (token if token else "UNAVAILABLE"))
    return lines



class MigrationError(ValueError):
    """Fixed diagnostic codes only."""


def insist(condition, code):
    if not condition:
        raise MigrationError(code)


def checked_paths(root):
    insist(root.is_dir() and not root.is_symlink() and root.resolve() == root
           and not root.stat().st_mode & 0o077, "PRIVATE_ROOT_INVALID")
    paths = {}
    for relative in _RESOURCES:
        path = root / relative
        insist(not path.parent.is_symlink() and not path.is_symlink()
               and path.resolve() == path and path.is_file(), "PRIVATE_RESOURCE_INVALID")
        paths[relative] = path
    return paths


def independent_counts(resource):
    objects = load_objects(resource("knowledge/home_objects.yaml"), "objects")
    virtual = load_objects(resource("knowledge/virtual_objects.yaml"), "virtual_objects")
    ids = {o["entity_id"]: o for o in objects + virtual}
    areas = load_areas(resource("config/areas.yaml"))
    aliases = load_aliases(resource("config/aliases.yaml"))
    caps = load_mapping(resource("config/capabilities.yaml"))["capabilities"]
    active = [a for group in aliases.values() for a in group.values() if a.get("entity_id")]
    return {
        "duplicate_entities": len(objects) + len(virtual) - len(ids),
        "active_alias_targets_missing": sum(a["entity_id"] not in ids for a in active),
        "active_alias_class_mismatch": sum(bool(a.get("device_class") and a["entity_id"] in ids
            and a["device_class"] != ids[a["entity_id"]]["device_class"]
            and not (a["device_class"] == "sensor" and a["entity_id"].startswith("sensor."))) for a in active),
        "object_areas_missing": sum(bool(o.get("area") and o["area"] not in areas) for o in ids.values()),
        "object_capabilities_missing": sum(o["device_class"] not in caps and
            not (o["device_class"] in SENSOR_CLASSES and "sensor" in caps) for o in ids.values()),
    }


def apply_preflight(plans, expected_token, allowed_missing):
    token = plan_token(plans)
    insist(token is not None, "SOURCE_PLAN_UNAVAILABLE")
    insist(expected_token == token, "PLAN_TOKEN_MISMATCH")
    def candidate(relative):
        return plans[relative].source_candidate
    result = check_references(candidate)
    counts = independent_counts(candidate)
    missing = counts.pop("active_alias_targets_missing")
    insist(missing == allowed_missing, "ACTIVE_ALIAS_COUNT_MISMATCH")
    insist(not any(counts.values()), "OTHER_INVENTORY_ISSUES")
    expected_cross = "FAIL ALIAS_ENTITY_UNKNOWN" if missing else "PASS"
    insist(all(v == "PASS" for k, v in result.items() if k != "cross references")
           and result["cross references"] == expected_cross, "UNEXPECTED_PREFLIGHT_FAILURE")
    return result


def fsync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def write_new_file(path, data):
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
    with os.fdopen(fd, "wb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())


def stage_file(path, data, mode=0o600):
    fd, filename = tempfile.mkstemp(prefix=".b3_migration_", dir=path.parent)
    staged = Path(filename)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
            stream.flush()
            os.fchmod(stream.fileno(), mode)
            os.fsync(stream.fileno())
        return staged
    except (Exception, KeyboardInterrupt):
        staged.unlink(missing_ok=True)
        raise


def create_backup(root, plans):
    parent = root / "migration_backups"
    parent.mkdir(mode=0o700, exist_ok=True)
    insist(parent.is_dir() and not parent.is_symlink()
           and not parent.stat().st_mode & 0o077, "BACKUP_DIRECTORY_INVALID")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = Path(tempfile.mkdtemp(prefix="b3_" + stamp + "_", dir=parent))
    for relative in _RESOURCES:
        target = backup / relative
        target.parent.mkdir(mode=0o700, exist_ok=True)
        write_new_file(target, plans[relative].original)
        insist(target.read_bytes() == plans[relative].original, "BACKUP_VERIFICATION_FAILED")
        fsync_directory(target.parent)
    fsync_directory(backup)
    fsync_directory(parent)
    return backup


def perform_apply(root, expected_token, allowed_missing, *, replace=None, emit=print):
    """Explicit transaction over known files; backup precedes replacements.

    Atomic per-file replacements, rollback on ordinary failures. Power loss
    or SIGKILL may interrupt the transaction; backup remains for recovery.
    """
    replace = replace or os.replace
    lock = root / ".b3_migration.lock"
    locked = False
    backup = None
    staged = {}
    replaced = []
    original_modes = {}
    paths = {}
    plans = {}
    try:
        paths = checked_paths(root)
        try:
            fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        except FileExistsError:
            raise MigrationError("MIGRATION_LOCK_EXISTS") from None
        os.close(fd)
        locked = True
        plans = build_plans(paths.__getitem__)
        expected = apply_preflight(plans, expected_token, allowed_missing)
        # Recheck source paths/bytes before touching configuration.
        checked_paths(root)
        insist(all(paths[r].read_bytes() == plans[r].original for r in _RESOURCES),
               "SOURCE_CHANGED_SINCE_PREVIEW")
        changes = [r for r in _RESOURCES
                   if plans[r].source_candidate.text.encode("utf-8") != plans[r].original]
        if not changes:
            emit("B3.1 APPLY: NO_CHANGES; configuration unchanged")
            return True
        original_modes = {r: stat.S_IMODE(paths[r].stat().st_mode) for r in changes}
        backup = create_backup(root, plans)
        emit("BACKUP VERIFIED: " + str(backup.relative_to(root)))
        for r in changes:
            staged[r] = stage_file(paths[r], plans[r].source_candidate.text.encode("utf-8"))
        # Detect changes from an editor or another process, including
        # unchanged members of this plan, before any first replacement.
        insist(all(paths[r].read_bytes() == plans[r].original for r in _RESOURCES),
               "SOURCE_CHANGED_BEFORE_REPLACE")
        for r in changes:
            checked_paths(root)
            insist(paths[r].read_bytes() == plans[r].original, "SOURCE_CHANGED_DURING_APPLY")
            # Track attempted replacement before entering the atomic syscall.
            # This also permits rollback if interrupted immediately afterwards.
            replaced.append(r)
            replace(staged[r], paths[r])
            fsync_directory(paths[r].parent)
        for r in _RESOURCES:
            insist(paths[r].read_bytes() == plans[r].source_candidate.text.encode("utf-8"),
                   "POST_WRITE_VERIFICATION_FAILED")
        installed = check_references(paths.__getitem__)
        insist(installed == expected, "POST_WRITE_PREFLIGHT_CHANGED")
        emit(f"B3.1 APPLY PASS: {len(changes)} file(s) updated, 7/7 backup verified")
        for name, result in installed.items():
            emit(f"{name}: {result}")
        count = sum(v == "PASS" for v in installed.values())
        emit(f"B3 PRIVATE: {count}/{len(installed)}; unresolved active aliases retained={allowed_missing}")
        return True
    except (Exception, KeyboardInterrupt) as exc:
        # Never echo exception details (private paths or values).
        code = (str(exc) if isinstance(exc, MigrationError) else
                "MIGRATION_INTERRUPTED" if isinstance(exc, KeyboardInterrupt) else
                "MIGRATION_IO_OR_VALIDATION_ERROR")
        emit("B3.1 APPLY FAIL: " + code)
        rollback_ok = True
        for r in reversed(replaced):
            try:
                checked_paths(root)
                # Refuse to overwrite any concurrent external edit.
                current = paths[r].read_bytes()
                if current == plans[r].original:
                    continue  # atomic replace was attempted but did not change this file
                insist(current == plans[r].source_candidate.text.encode("utf-8"),
                       "ROLLBACK_EXTERNAL_CHANGE")
                original = (backup / r).read_bytes()
                insist(original == plans[r].original, "ROLLBACK_BACKUP_MISMATCH")
                tmp = stage_file(paths[r], original, original_modes[r])
                try:
                    os.replace(tmp, paths[r])
                    fsync_directory(paths[r].parent)
                finally:
                    tmp.unlink(missing_ok=True)
                insist(paths[r].read_bytes() == original, "ROLLBACK_VERIFICATION_FAILED")
            except Exception:
                rollback_ok = False
        if replaced:
            emit("ROLLBACK " + ("PASS" if rollback_ok else "MANUAL_RECOVERY_REQUIRED"))
        else:
            emit("NO ACTIVE FILES CHANGED BY MIGRATION")
        if backup is not None:
            emit("BACKUP LOCATION: " + str(backup.relative_to(root)))
        return False
    finally:
        for path in staged.values():
            try:
                path.unlink(missing_ok=True)
            except OSError:
                emit("STAGING_CLEANUP_REQUIRES_REVIEW")
        if locked:
            try:
                lock.unlink()
            except OSError:
                emit("LOCK_CLEANUP_REQUIRES_REVIEW")


class PreviewTests(unittest.TestCase):
    def test_identical_preserves_effective(self):
        plan = preview_text("config/areas.yaml", "areas: {private_a: {aliases: [a]}, private_a: {aliases: [a]}}")
        self.assertIn("KEEP_LAST_EQUIVALENT", plan.messages[0])
        self.assertEqual(load_mapping(plan.candidate), {"areas": {"private_a": {"aliases": ["a"]}}})

    def test_misplaced_control(self):
        plan = preview_text("config/actions.yaml",
                            "control: {turn_on: {verbs: [on]}}\n"
                            "query: {turn_on: {verbs: [on]}, read_state: {verbs: [state]}}\n"
                            "query: {read_state: {verbs: [state]}}\n")
        self.assertIn("KEEP_LAST_MISPLACED_CONTROL_ALREADY_PRESENT", plan.messages[0])
        self.assertEqual(set(load_mapping(plan.candidate)["query"]), {"read_state"})

    def test_differing_misplaced_control_blocked(self):
        plan = preview_text("config/actions.yaml",
                            "control: {turn_on: {verbs: [a]}}\n"
                            "query: {turn_on: {verbs: [b]}, read_state: {verbs: [state]}}\n"
                            "query: {read_state: {verbs: [state]}}\n")
        self.assertIsNone(plan.candidate)

    def test_historical_aliases_never_activated(self):
        plan = preview_text("config/aliases.yaml",
                            "sensors: {private_old: {entity_id: sensor.example}, kept: {entity_id: sensor.kept}}\n"
                            "sensors: {kept: {entity_id: sensor.kept}}\n")
        self.assertEqual(len(plan.historical_aliases), 1)
        self.assertEqual(set(load_mapping(plan.candidate)["sensors"]), {"kept"})
        self.assertNotIn("private_old", str(plan))

    def test_conflicting_alias_values_block(self):
        plan = preview_text("config/aliases.yaml",
                            "sensors: {private_key: {entity_id: sensor.example}}\n"
                            "sensors: {private_key: {entity_id: sensor.other}}\n")
        self.assertIsNone(plan.candidate)
        self.assertNotIn("private_key", str(plan))

    def test_quote_off_preserves_spelling(self):
        plan = preview_text("config/capabilities.yaml", "capabilities: {select: {options: [Off, Eco]}}")
        self.assertEqual(load_mapping(plan.candidate)["capabilities"]["select"]["options"], ["Off", "Eco"])

    def test_boolean_true_not_guessed(self):
        plan = preview_text("config/capabilities.yaml", "capabilities: {select: {options: [true]}}")
        self.assertIsNone(plan.candidate)

    def test_safety_ids_unchanged(self):
        text = "risk_levels: {0: {requires_confirmation: false}}\nrules: [{id: rule_example, risk_level: 0}]\nrules: [{id: rule_example, risk_level: 0}]\n"
        plan = preview_text("config/safety.yaml", text)
        self.assertEqual(load_mapping(plan.candidate), yaml.safe_load(text))
        self.assertIn("RULE_ID_METADATA_PRESERVED count=1", plan.messages)

    def test_archive_virtual_only_empty(self):
        plan = preview_text("knowledge/virtual_objects.yaml",
                            "virtual_objects: [{id: virtual_example, entity_id: ''}, {entity_id: sensor.example}]")
        self.assertEqual(load_mapping(plan.candidate)["virtual_objects"], [{"entity_id": "sensor.example"}])

    def test_type_sensitive_check(self):
        self.assertFalse(equal_data(True, 1))
        self.assertFalse(equal_data(["Off"], [False]))
        self.assertTrue(equal_data({"a": 1, "b": 2}, {"b": 2, "a": 1}))

    def test_full_dry_run_no_files_changed(self):
        # A complete fictitious private dataset. No writes by audit itself.
        fixture = {
            "config/actions.yaml": "control: {turn_on: {verbs: [allume]}}\nquery: {}\n",
            "config/areas.yaml": "areas: {}\n",
            "config/aliases.yaml": "devices: {}\nsensors: {}\n",
            "knowledge/home_objects.yaml": "objects: []\n",
            "knowledge/virtual_objects.yaml": "virtual_objects: [{id: private_marker, entity_id: ''}]\n",
            "config/capabilities.yaml": "capabilities: {light: {actions: [turn_on]}}\n",
            "config/safety.yaml": "risk_levels: {0: {requires_confirmation: true}}\nrules: []\n",
        }
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for relative, content in fixture.items():
                target = root / relative
                target.parent.mkdir(parents=True, exist_ok=True)
                target.write_text(content, encoding="utf-8")
            before = {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}
            report = "\n".join(audit(lambda relative: root / relative))
            after = {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}
            self.assertEqual(before, after)
            self.assertIn("predicted=9/9", report)
            self.assertNotIn("private_marker", report)


    def test_source_comments_preserved(self):
        text = ("# header\r\nareas:\r\n"
                "  old: {aliases: [a]}  # duplicate\r\n"
                "  # comment on retained definition\r\n"
                "  old: {aliases: [a]}  # retained\r\n"
                "  # useful trailing comment\r\n")
        plan = preview_text("config/areas.yaml", text)
        self.assertIsNotNone(plan.source_candidate)
        source = plan.source_candidate.text
        self.assertIn("# header\r\n", source)
        self.assertIn("# comment on retained definition\r\n", source)
        self.assertIn("# retained\r\n", source)
        self.assertIn("# useful trailing comment\r\n", source)
        self.assertNotIn("# duplicate", source)

    def test_virtual_block_archive_all(self):
        text = ("# virtual header\nvirtual_objects:\n"
                "  - id: fictive_a\n    entity_id: ''\n"
                "  # explanation between rows\n"
                "  - id: fictive_b\n    entities: [sensor.example]\n    entity_id: ''\n"
                "# end\n")
        plan = preview_text("knowledge/virtual_objects.yaml", text)
        self.assertIsNotNone(plan.source_candidate, plan.messages)
        self.assertEqual(load_mapping(plan.source_candidate), {"virtual_objects": []})
        self.assertIn("# virtual header", plan.source_candidate.text)
        self.assertIn("# end", plan.source_candidate.text)

    def test_flow_duplicate_not_writable(self):
        plan = preview_text("config/areas.yaml", "areas: {a: {aliases: [a]}, a: {aliases: [a]}}")
        self.assertIsNotNone(plan.candidate)
        self.assertIsNone(plan.source_candidate)
        self.assertIn("BLOCK SOURCE_LAYOUT_REQUIRES_MANUAL_REVIEW", plan.messages)

    def test_rule_ids_metadata_optional_and_no_effect(self):
        no_id = MemoryFile("risk_levels: {0: {requires_confirmation: false}, 2: {requires_confirmation: true}}\n"
                           "rules: [{domain: cover, action: open, risk_level: 2}]\n")
        with_id = MemoryFile("risk_levels: {0: {requires_confirmation: false}, 2: {requires_confirmation: true}}\n"
                             "rules: [{id: rule_example, domain: cover, action: open, risk_level: 2}]\n")
        cap = MemoryFile("capabilities: {}")
        old, new = IntentValidator(cap, no_id), IntentValidator(cap, with_id)
        for action in ("open", "close"):
            self.assertEqual(old.get_risk("cover.example", "cover", action, {}),
                             new.get_risk("cover.example", "cover", action, {}))
        self.assertTrue(new.confirmation_required(new.get_risk("cover.example", "cover", "open", {})[0]))

    def test_rule_ids_invalid_and_duplicate(self):
        cap = MemoryFile("capabilities: {}")
        for rule_yaml, code in (
                ("[{id: '', risk_level: 0}]", "RISK_RULE_ID_INVALID"),
                ("[{id: 42, risk_level: 0}]", "RISK_RULE_ID_INVALID"),
                ("[{id: ' x ', risk_level: 0}]", "RISK_RULE_ID_INVALID"),
                ("[{id: Example, risk_level: 0}, {id: example, risk_level: 0}]", "RISK_RULE_ID_DUPLICATE"),
                ("[{unknown: x, risk_level: 0}]", "RISK_RULE_FIELD_UNKNOWN")):
            with self.subTest(code=code):
                with self.assertRaisesRegex(ReferenceError, code):
                    IntentValidator(cap, MemoryFile("risk_levels: {0: {requires_confirmation: false}}\nrules: " + rule_yaml))

    def apply_fixture(self, missing=1):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        fixture = {
            "config/actions.yaml": "control: {turn_on: {verbs: [allume]}}\nquery: {}\n",
            "config/areas.yaml": "# header\nareas:\n  area_example: {aliases: [zone]}\n  area_example: {aliases: [zone]}  # retained\n",
            "config/aliases.yaml": "devices: {}\nsensors:\n" + "".join(
                f"  sensor_{i}: {{entity_id: sensor.example_{i}}}\n" for i in range(missing)) if missing else "devices: {}\nsensors: {}\n",
            "knowledge/home_objects.yaml": "objects: []\n",
            "knowledge/virtual_objects.yaml": "virtual_objects:\n  - id: virtual_example\n    entity_id: ''\n",
            "config/capabilities.yaml": "capabilities: {select: {actions: [select_option], options: [Off, Eco]}}\n",
            "config/safety.yaml": "risk_levels: {0: {requires_confirmation: true}}\nrules: [{id: example, risk_level: 0}]\nrules: [{id: example, risk_level: 0}]\n",
        }
        for r, content in fixture.items():
            path = root / r
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")
        paths = {r: root / r for r in _RESOURCES}
        original = {r: p.read_bytes() for r, p in paths.items()}
        token = plan_token(build_plans(paths.__getitem__))
        self.assertIsNotNone(token)
        return root, paths, original, token

    def test_apply_backup_and_explicit_alias_exception(self):
        root, paths, original, token = self.apply_fixture()
        output = []
        self.assertTrue(perform_apply(root, token, 1, emit=output.append), output)
        backups = list((root / "migration_backups").iterdir())
        self.assertEqual(len(backups), 1)
        for r in _RESOURCES:
            self.assertEqual((backups[0] / r).read_bytes(), original[r])
            self.assertEqual((backups[0] / r).stat().st_mode & 0o777, 0o600)
        self.assertEqual(paths["config/aliases.yaml"].read_bytes(), original["config/aliases.yaml"])
        self.assertEqual(paths["knowledge/home_objects.yaml"].read_bytes(), original["knowledge/home_objects.yaml"])
        self.assertIn("# retained", paths["config/areas.yaml"].read_text())
        self.assertEqual(load_mapping(paths["knowledge/virtual_objects.yaml"]), {"virtual_objects": []})
        self.assertEqual(load_mapping(paths["config/capabilities.yaml"])["capabilities"]["select"]["options"], ["Off", "Eco"])
        self.assertTrue(any("8/9" in msg for msg in output))
        self.assertFalse((root / ".b3_migration.lock").exists())

    def test_apply_without_missing_alias_permission_fails(self):
        root, paths, original, token = self.apply_fixture()
        output = []
        self.assertFalse(perform_apply(root, token, 0, emit=output.append))
        self.assertIn("B3.1 APPLY FAIL: ACTIVE_ALIAS_COUNT_MISMATCH", output)
        self.assertFalse((root / "migration_backups").exists())
        self.assertEqual({r: p.read_bytes() for r, p in paths.items()}, original)

    def test_apply_stale_plan_fails(self):
        root, paths, original, token = self.apply_fixture()
        paths["config/areas.yaml"].write_bytes(original["config/areas.yaml"] + b"# external edit\n")
        changed = {r: p.read_bytes() for r, p in paths.items()}
        output = []
        self.assertFalse(perform_apply(root, token, 1, emit=output.append))
        self.assertIn("B3.1 APPLY FAIL: PLAN_TOKEN_MISMATCH", output)
        self.assertEqual({r: p.read_bytes() for r, p in paths.items()}, changed)
        self.assertFalse((root / "migration_backups").exists())

    def test_apply_rollback_on_replacement_failure(self):
        root, paths, original, token = self.apply_fixture()
        calls = 0
        def fail_second(src, dst):
            nonlocal calls
            calls += 1
            if calls == 2:
                raise OSError("synthetic I/O failure")
            os.replace(src, dst)
        output = []
        self.assertFalse(perform_apply(root, token, 1, replace=fail_second, emit=output.append))
        self.assertIn("ROLLBACK PASS", output)
        self.assertEqual({r: p.read_bytes() for r, p in paths.items()}, original)
        self.assertFalse((root / ".b3_migration.lock").exists())

    def test_apply_interrupt_after_replace_rolls_back(self):
        root, paths, original, token = self.apply_fixture()
        def interrupted(src, dst):
            os.replace(src, dst)
            raise KeyboardInterrupt
        output = []
        self.assertFalse(perform_apply(root, token, 1, replace=interrupted, emit=output.append))
        self.assertIn("B3.1 APPLY FAIL: MIGRATION_INTERRUPTED", output)
        self.assertIn("ROLLBACK PASS", output)
        self.assertEqual({r: p.read_bytes() for r, p in paths.items()}, original)

    def test_apply_backup_failure_no_active_changes(self):
        root, paths, original, token = self.apply_fixture()
        # Existing backup path is not a private directory.
        (root / "migration_backups").write_text("fictitious marker")
        output = []
        self.assertFalse(perform_apply(root, token, 1, emit=output.append))
        self.assertEqual({r: p.read_bytes() for r, p in paths.items()}, original)
        self.assertIn("NO ACTIVE FILES CHANGED BY MIGRATION", output)

    def test_bad_yaml_redacted(self):
        plan = preview_text("config/actions.yaml", "private_marker: [")
        self.assertIsNone(plan.candidate)
        self.assertNotIn("private_marker", str(plan))

    def test_anchors_refused(self):
        plan = preview_text("config/actions.yaml", "a: &a [1]\nb: *a")
        self.assertIsNone(plan.candidate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--self-test", action="store_true")
    mode.add_argument("--apply", action="store_true")
    parser.add_argument("--expect-plan", help="Exact token from the preceding dry-run")
    parser.add_argument("--allow-unresolved-active-aliases", type=int, default=0,
                        help="Explicit exact number of missing active alias targets to retain")
    args = parser.parse_args()
    if args.apply:
        if not args.expect_plan or not re.fullmatch(r"[a-f0-9]{64}", args.expect_plan):
            parser.error("--apply requires the exact --expect-plan token")
        if args.allow_unresolved_active_aliases < 0:
            parser.error("alias count must be non-negative")
        try:
            root = private_root()
        except Exception:
            print("B3.1 APPLY FAIL: PRIVATE_ROOT_INVALID")
            return 1
        return 0 if perform_apply(root, args.expect_plan, args.allow_unresolved_active_aliases) else 1
    if args.expect_plan is not None or args.allow_unresolved_active_aliases:
        parser.error("apply options require --apply")
    if args.self_test:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(PreviewTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        print(f"B3.1 SELF-TEST {'PASS' if result.wasSuccessful() else 'FAIL'}: "
              f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
        return 0 if result.wasSuccessful() else 1
    print("\n".join(audit()))
    # Successful generation of a preview is not a qualification of the data.
    return 0


if __name__ == "__main__":
    sys.exit(main())
