#!/usr/bin/env python3
"""B3 reconciliation of the operator-approved six matches and four inactive aliases.

Use an explicit recent private HA JSON export. Dry-run is read-only. Apply
requires the exact reviewed plan token and checks 9/9 before writing. All
originals and the four inactive alias definitions are kept in a private backup.
No ROS, network, or HA requests. Output contains no private entity values.
"""
from __future__ import annotations

import argparse
from collections import Counter
import copy
import hashlib
import os
from pathlib import Path
import re
import stat
import sys
import tempfile
import unittest
from dataclasses import dataclass, field
from datetime import datetime, timezone

import yaml
from yaml.nodes import MappingNode, ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.private_data import private_root
from qbo_home_intent.reference import (
    ReferenceError, load_aliases, load_mapping, load_objects,
)
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.execution_policy import SENSOR_CLASSES
from probe_b3_alias_inventory import (
    SnapshotError, parse_snapshot, class_evidence, example_snapshot, _SNAPSHOT_MAX_BYTES,
)
from probe_b3_private_migration import (
    _RESOURCES, MemoryFile, Plan, MigrationError, insist, checked_paths,
    equal_data, whole_line_span, last_content_end, apply_source_edits,
    independent_counts, create_backup, write_new_file, stage_file, fsync_directory,
)

_OBJECTS = "knowledge/home_objects.yaml"
_ALIASES = "config/aliases.yaml"
_EXPECTED_CLASSES = {"switch": 3, "temperature": 1, "sensor": 1, "binary_sensor": 1}
_EXPECTED_ARCHIVE_DOMAINS = {"binary_sensor": 1, "sensor": 3}
_APPROVED_DECISIONS = (
    ("ADD", "switch"), ("ADD", "switch"), ("ADD", "switch"),
    ("ADD", "temperature"), ("ADD", "sensor"), ("ARCHIVE", "binary_sensor"),
    ("ADD", "binary_sensor"), ("ARCHIVE", "sensor"), ("ARCHIVE", "sensor"),
    ("ARCHIVE", "sensor"),
)
_MAX_EXPORT_AGE_HOURS = 24


@dataclass
class Reconciliation:
    plans: dict = field(repr=False)
    archive: bytes = field(repr=False)
    snapshot_bytes: bytes = field(repr=False)
    token: str = field(repr=False)
    report: list[str] = field(default_factory=list)


def snapshot_path(root, filename):
    insist(Path(filename).name == filename and filename.endswith(".json"), "SNAPSHOT_NAME_INVALID")
    path = root / "knowledge" / filename
    insist(not path.parent.is_symlink() and not path.is_symlink() and
           path.resolve() == path and path.is_file(), "SNAPSHOT_FILE_INVALID")
    return path


def snapshot_raw(path):
    with path.open("rb") as stream:
        raw = stream.read(_SNAPSHOT_MAX_BYTES + 1)
    insist(len(raw) <= _SNAPSHOT_MAX_BYTES, "SNAPSHOT_TOO_LARGE")
    return raw


def unique_root(text):
    # Source editing is deliberately conservative; reject aliases/anchors.
    insist(not any(getattr(e, "anchor", None) is not None
                   for e in yaml.parse(text, Loader=yaml.SafeLoader)), "YAML_ANCHOR_REVIEW")
    root = yaml.compose(text, Loader=yaml.SafeLoader)
    insist(isinstance(root, MappingNode), "ROOT_NOT_MAPPING")
    return root


def find_field(node, key):
    if not isinstance(node, MappingNode):
        return None
    return next((v for k, v in node.value if isinstance(k, ScalarNode) and k.value == key), None)


def dump(value, flow=False):
    return yaml.safe_dump(value, allow_unicode=True, sort_keys=False, default_flow_style=flow,
                          width=100000 if flow else 100)


def append_objects(text, additions):
    """Append only new objects, preserving original source and comments."""
    root = unique_root(text)
    rows = find_field(root, "objects")
    insist(isinstance(rows, SequenceNode), "OBJECTS_SEQUENCE_REQUIRED")
    newline = "\r\n" if "\r\n" in text else "\n"
    if rows.flow_style:
        insist(not rows.value, "OBJECTS_FLOW_LAYOUT_REQUIRES_MANUAL_REVIEW")
        # Empty inline list is the supported flow case, preserve surrounding text.
        return apply_source_edits(text, [(rows.start_mark.index, rows.end_mark.index,
                                          dump(additions, flow=True).strip())])
    insist(bool(rows.value), "OBJECTS_LAYOUT_REQUIRES_MANUAL_REVIEW")
    last = rows.value[-1]
    start, end = whole_line_span(text, last, last_content_end(last))
    prefix = text[start:last.start_mark.index]
    insist(re.fullmatch(r"[ \t]*-[ \t]*", prefix) is not None,
           "OBJECTS_LAYOUT_REQUIRES_MANUAL_REVIEW")
    indent = prefix.split("-", 1)[0]
    block = newline.join(indent + line for line in dump(additions).splitlines()) + newline
    if end > 0 and text[end - 1] != "\n":
        block = newline + block
    return apply_source_edits(text, [(end, end, block)])


def archive_aliases(text, archive):
    """Remove only the specified definitions; untouched source remains intact."""
    root = unique_root(text)
    edits = []
    newline = "\r\n" if "\r\n" in text else "\n"
    for group, records in archive.items():
        if not records:
            continue
        node = find_field(root, group)
        insist(isinstance(node, MappingNode) and not node.flow_style,
               "ALIASES_LAYOUT_REQUIRES_MANUAL_REVIEW")
        removed = 0
        all_removed = len(records) == len(node.value)
        for key_node, value_node in node.value:
            if not isinstance(key_node, ScalarNode) or key_node.value not in records:
                continue
            start, end = whole_line_span(text, key_node, max(last_content_end(key_node), last_content_end(value_node)))
            prefix = text[start:key_node.start_mark.index]
            insist(not prefix.strip(), "ALIASES_LAYOUT_REQUIRES_MANUAL_REVIEW")
            replacement = prefix + "{}" + newline if all_removed and removed == 0 else ""
            edits.append((start, end, replacement))
            removed += 1
        insist(removed == len(records), "ARCHIVE_SOURCE_MISMATCH")
    return apply_source_edits(text, edits)


def make_plan(paths, snapshot_file):
    originals = {r: p.read_bytes() for r, p in paths.items()}
    plans = {r: Plan(original=raw, source_candidate=MemoryFile(raw.decode("utf-8")))
             for r, raw in originals.items()}
    def candidate(relative):
        return plans[relative].source_candidate

    before = check_references(candidate)
    insist(all(v == "PASS" for k, v in before.items() if k != "cross references") and
           before["cross references"] == "FAIL ALIAS_ENTITY_UNKNOWN", "UNEXPECTED_STARTING_PREFLIGHT")
    counts = independent_counts(candidate)
    insist(counts.pop("active_alias_targets_missing") == 10 and not any(counts.values()),
           "UNEXPECTED_ALIAS_OR_INVENTORY_COUNT")

    raw = snapshot_raw(snapshot_file)
    snapshot = parse_snapshot(raw.decode("utf-8"))
    insist(snapshot.time_status == "RECORDED_EXPORT_TIME" and snapshot.age_hours is not None and
           snapshot.age_hours < _MAX_EXPORT_AGE_HOURS, "SNAPSHOT_NOT_RECENT")
    active = load_aliases(candidate(_ALIASES))
    existing = load_objects(candidate(_OBJECTS), "objects")
    virtual = load_objects(candidate("knowledge/virtual_objects.yaml"), "virtual_objects")
    ids = {o["entity_id"] for o in existing + virtual}
    caps = load_mapping(candidate("config/capabilities.yaml"))["capabilities"]
    additions = []
    archived = {"devices": {}, "sensors": {}}
    classes = Counter()
    archive_domains = Counter()
    distinct = set()
    decisions = []
    for group, entries in active.items():
        for key, spec in entries.items():
            target = spec.get("entity_id")
            if not target or target in ids:
                continue
            insist(target not in distinct, "SHARED_MISSING_TARGET_REVIEW")
            distinct.add(target)
            domain = target.split(".", 1)[0]
            row = snapshot.entities.get(target)
            if row is None:
                archived[group][key] = copy.deepcopy(spec)
                archive_domains[domain] += 1
                decisions.append(("ARCHIVE", domain))
                continue
            kind, evidence, _ = class_evidence(domain, spec.get("device_class", ""), row)
            insist(kind in _EXPECTED_CLASSES and evidence in (
                "DOMAIN_ONLY", "HA_DEVICE_CLASS_HINT", "GENERIC_SENSOR_ONLY"),
                "UNVERIFIED_CLASS_REVIEW")
            insist(kind in caps or (kind in SENSOR_CLASSES and "sensor" in caps),
                   "CAPABILITY_MISSING")
            label = row.get("friendly_name")
            insist(isinstance(label, str) and 0 < len(label.strip()) <= 256 and label.isprintable(),
                   "LABEL_REVIEW")
            area_id = row.get("area_id")
            # All six approved rows lack a HA zone; other metadata needs review.
            insist(area_id is None or area_id == "", "AREA_METADATA_CHANGED_REVIEW")
            state = row.get("state")
            insist(isinstance(state, str) and bool(state) and state not in ("unknown", "unavailable"),
                   "SNAPSHOT_STATE_REVIEW")
            additions.append({"entity_id": target, "device_class": kind, "area": "",
                              "label": label, "aliases": []})
            classes[kind] += 1
            decisions.append(("ADD", kind))
    insist(len(distinct) == 10 and len(additions) == 6 and
           sum(len(g) for g in archived.values()) == 4 and
           dict(classes) == _EXPECTED_CLASSES and dict(archive_domains) == _EXPECTED_ARCHIVE_DOMAINS,
           "APPROVED_RECONCILIATION_SHAPE_CHANGED")
    insist(tuple(decisions) == _APPROVED_DECISIONS, "APPROVED_ALIAS_DECISIONS_CHANGED")

    # Verify both exact expected data and that all other source bytes are intact.
    old_objects = load_mapping(candidate(_OBJECTS))
    expected_objects = copy.deepcopy(old_objects)
    expected_objects["objects"].extend(additions)
    object_text = append_objects(candidate(_OBJECTS).text, additions)
    object_file = MemoryFile(object_text)
    insist(equal_data(load_mapping(object_file), expected_objects), "OBJECT_SOURCE_EDIT_MISMATCH")
    load_objects(object_file, "objects")
    plans[_OBJECTS].source_candidate = object_file

    old_aliases = load_mapping(candidate(_ALIASES))
    expected_aliases = copy.deepcopy(old_aliases)
    for group, records in archived.items():
        for key in records:
            del expected_aliases[group][key]
    alias_text = archive_aliases(candidate(_ALIASES).text, archived)
    alias_file = MemoryFile(alias_text)
    insist(equal_data(load_mapping(alias_file), expected_aliases), "ALIAS_SOURCE_EDIT_MISMATCH")
    plans[_ALIASES].source_candidate = alias_file

    archive_text = ("# Inactive aliases retained for operator review; not loaded by Home Intent.\n"
                    + dump(archived))
    insist(equal_data(load_mapping(MemoryFile(archive_text)), archived), "ARCHIVE_DATA_MISMATCH")
    archive_bytes = archive_text.encode("utf-8")
    after = check_references(candidate)
    insist(len(after) == 9 and all(result == "PASS" for result in after.values()), "PREDICTED_PREFLIGHT_NOT_9_OF_9")
    h = hashlib.sha256(b"qbo-b3-approved-alias-reconciliation-v1")
    h.update(snapshot_file.name.encode("utf-8") + b"\0")
    h.update(hashlib.sha256(raw).digest())
    h.update(hashlib.sha256(archive_bytes).digest())
    for r in _RESOURCES:
        h.update(r.encode("utf-8") + b"\0")
        h.update(hashlib.sha256(plans[r].original).digest())
        h.update(hashlib.sha256(plans[r].source_candidate.text.encode("utf-8")).digest())
    report = [
        f"RECENT_SNAPSHOT_CHECK PASS age_hours={snapshot.age_hours}",
        *[f"A{i:02d} {action} class_or_domain={kind}" for i, (action, kind) in enumerate(decisions, 1)],
        "ADD_OBJECTS count=6 classes=" + ",".join(f"{k}:{v}" for k, v in sorted(classes.items())),
        "ARCHIVE_ALIASES count=4 domains=" + ",".join(f"{k}:{v}" for k, v in sorted(archive_domains.items())),
        "SOURCE_DATA_CHECK PASS; 5 other YAML unchanged",
        "PREDICTED_B3_PRIVATE PASS: 9/9",
        "APPLY_PLAN_TOKEN=" + h.hexdigest(),
    ]
    return Reconciliation(plans, archive_bytes, raw, h.hexdigest(), report)


def verify_sources(root, paths, plan, snapshot_file):
    checked_paths(root)
    insist(snapshot_path(root, snapshot_file.name) == snapshot_file and
           snapshot_raw(snapshot_file) == plan.snapshot_bytes, "SNAPSHOT_CHANGED_SINCE_PREVIEW")
    insist(all(paths[r].read_bytes() == plan.plans[r].original for r in _RESOURCES),
           "SOURCE_CHANGED_SINCE_PREVIEW")


def reconcile_apply(root, filename, token, *, emit=print, replace=None):
    """Backup, stage, replace exactly two files, verify, rollback on failure."""
    replace = replace or os.replace
    lock = root / ".b3_migration.lock"
    locked = False
    backup = None
    staged = {}
    attempted = []
    modes = {}
    active_files = (_OBJECTS, _ALIASES)
    try:
        paths = checked_paths(root)
        snap_path = snapshot_path(root, filename)
        try:
            fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        except FileExistsError:
            raise MigrationError("MIGRATION_LOCK_EXISTS") from None
        os.close(fd)
        locked = True
        plan = make_plan(paths, snap_path)
        insist(plan.token == token, "PLAN_TOKEN_MISMATCH")
        verify_sources(root, paths, plan, snap_path)
        changes = {r for r in _RESOURCES if plan.plans[r].source_candidate.text.encode() != plan.plans[r].original}
        insist(changes == set(active_files), "UNEXPECTED_ACTIVE_FILES_CHANGED")
        modes = {r: stat.S_IMODE(paths[r].stat().st_mode) for r in active_files}
        backup = create_backup(root, plan.plans)
        archive_file = backup / "archived_aliases.yaml"
        write_new_file(archive_file, plan.archive)
        insist(archive_file.read_bytes() == plan.archive, "ARCHIVE_VERIFICATION_FAILED")
        fsync_directory(backup)
        emit("BACKUP VERIFIED: " + str(backup.relative_to(root)))
        emit("INACTIVE ALIAS ARCHIVE VERIFIED: archived_aliases.yaml (4 definitions)")
        for r in active_files:
            staged[r] = stage_file(paths[r], plan.plans[r].source_candidate.text.encode("utf-8"))
        verify_sources(root, paths, plan, snap_path)

        for r in active_files:
            checked_paths(root)
            insist(paths[r].read_bytes() == plan.plans[r].original, "SOURCE_CHANGED_DURING_APPLY")
            attempted.append(r)
            replace(staged[r], paths[r])
            fsync_directory(paths[r].parent)
        for r in _RESOURCES:
            insist(paths[r].read_bytes() == plan.plans[r].source_candidate.text.encode("utf-8"),
                   "POST_WRITE_VERIFICATION_FAILED")
        insist(snapshot_raw(snap_path) == plan.snapshot_bytes, "SNAPSHOT_CHANGED_DURING_APPLY")
        installed = check_references(paths.__getitem__)
        insist(len(installed) == 9 and all(v == "PASS" for v in installed.values()),
               "POST_WRITE_PREFLIGHT_NOT_9_OF_9")
        emit("B3 RECONCILE APPLY PASS: 6 objects added, 4 aliases archived, 2 files updated")
        for label, result in installed.items():
            emit(f"{label}: {result}")
        emit("B3 PRIVATE PASS: 9/9")
        return True
    except (Exception, KeyboardInterrupt) as exc:
        # Never output private exception details.
        code = str(exc) if isinstance(exc, (MigrationError, SnapshotError, ReferenceError)) else (
            "RECONCILIATION_INTERRUPTED" if isinstance(exc, KeyboardInterrupt) else "RECONCILIATION_IO_OR_VALIDATION_ERROR")
        emit("B3 RECONCILE APPLY FAIL: " + code)
        rollback_ok = True
        for r in reversed(attempted):
            try:
                checked_paths(root)
                current = paths[r].read_bytes()
                if current == plan.plans[r].original:
                    continue
                insist(current == plan.plans[r].source_candidate.text.encode("utf-8"),
                       "ROLLBACK_EXTERNAL_CHANGE")
                original = (backup / r).read_bytes()
                insist(original == plan.plans[r].original, "ROLLBACK_BACKUP_MISMATCH")
                tmp = stage_file(paths[r], original, modes[r])
                try:
                    os.replace(tmp, paths[r])
                    fsync_directory(paths[r].parent)
                finally:
                    tmp.unlink(missing_ok=True)
                insist(paths[r].read_bytes() == original, "ROLLBACK_VERIFICATION_FAILED")
            except Exception:
                rollback_ok = False
        emit(("ROLLBACK PASS" if rollback_ok else "ROLLBACK MANUAL_RECOVERY_REQUIRED")
             if attempted else "NO ACTIVE FILES CHANGED BY RECONCILIATION")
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


class ReconcileTests(unittest.TestCase):
    def fixture(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        devices = {"d" + str(i): {"entity_id": "switch.example_" + str(i)} for i in range(3)}
        sensors = {
            "temp": {"entity_id": "sensor.example_temp"},
            "generic": {"entity_id": "sensor.example_generic"},
            "binary_missing": {"entity_id": "binary_sensor.example_missing"},
            "binary_known": {"entity_id": "binary_sensor.example_known"},
            **{"missing" + str(i): {"entity_id": "sensor.example_missing_" + str(i)} for i in range(3)},
        }
        fixture = {
            "config/actions.yaml": "control: {}\nquery: {read_state: {verbs: [etat]}}\n",
            "config/areas.yaml": "areas: {}\n",
            "config/aliases.yaml": "# header\n" + dump({"devices": devices, "sensors": sensors}) + "# footer\n",
            "knowledge/home_objects.yaml": "# inventory header\nobjects:\n"
                "  - entity_id: light.example\n    device_class: light\n    area: ''\n    label: Fictive\n# inventory footer\n",
            "knowledge/virtual_objects.yaml": "virtual_objects: []\n",
            "config/capabilities.yaml": dump({"capabilities": {
                k: {"actions": ["read_state"]} for k in ("light", "switch", "sensor", "binary_sensor")}}),
            "config/safety.yaml": "risk_levels: {0: {requires_confirmation: true}}\nrules: []\n",
        }
        for r, text in fixture.items():
            p = root / r
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(text, encoding="utf-8")
        rows = []
        for target in [*(d["entity_id"] for d in devices.values()),
                       "sensor.example_temp", "sensor.example_generic", "binary_sensor.example_known"]:
            attrs = {"device_class": "temperature", "unit_of_measurement": "°C"} if target.endswith("_temp") else {}
            rows.append({"entity_id": target, "state": "on", "attributes": attrs, "area_id": "",
                         "friendly_name": "private_fixture_label_" + str(len(rows))})
        snap = root / "knowledge" / "ha_entities_test.json"
        snap.write_text(example_snapshot(rows, datetime.now(timezone.utc).isoformat()), encoding="utf-8")
        return root, checked_paths(root), snap

    def test_preview_9_of_9_no_private_data_or_writes(self):
        root, paths, snap = self.fixture()
        before = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        plan = make_plan(paths, snap)
        self.assertIn("PREDICTED_B3_PRIVATE PASS: 9/9", plan.report)
        self.assertNotIn("private_fixture_label", str(plan.report))
        self.assertNotIn("switch.example", str(plan.report))
        self.assertEqual(before, {p: p.read_bytes() for p in root.rglob("*") if p.is_file()})
        self.assertIn("# inventory footer", plan.plans[_OBJECTS].source_candidate.text)
        self.assertIn("# footer", plan.plans[_ALIASES].source_candidate.text)

    def test_apply_backup_archive_and_nine_of_nine(self):
        root, paths, snap = self.fixture()
        original = {r: p.read_bytes() for r, p in paths.items()}
        plan = make_plan(paths, snap)
        out = []
        self.assertTrue(reconcile_apply(root, snap.name, plan.token, emit=out.append), out)
        self.assertIn("B3 PRIVATE PASS: 9/9", out)
        self.assertEqual(len(load_objects(paths[_OBJECTS], "objects")), 7)
        archive_dir = next((root / "migration_backups").iterdir())
        for r in _RESOURCES:
            self.assertEqual((archive_dir / r).read_bytes(), original[r])
            if r not in (_OBJECTS, _ALIASES):
                self.assertEqual(paths[r].read_bytes(), original[r])
        archive = load_aliases(archive_dir / "archived_aliases.yaml")
        self.assertEqual(sum(len(x) for x in archive.values()), 4)
        self.assertEqual(sum(len(x) for x in load_aliases(paths[_ALIASES]).values()), 6)
        self.assertEqual((archive_dir / "archived_aliases.yaml").stat().st_mode & 0o777, 0o600)

    def test_token_binds_snapshot_and_files(self):
        root, paths, snap = self.fixture()
        plan = make_plan(paths, snap)
        paths["config/areas.yaml"].write_bytes(paths["config/areas.yaml"].read_bytes() + b"# edit\n")
        out = []
        self.assertFalse(reconcile_apply(root, snap.name, plan.token, emit=out.append))
        self.assertIn("B3 RECONCILE APPLY FAIL: PLAN_TOKEN_MISMATCH", out)
        self.assertFalse((root / "migration_backups").exists())

    def test_rollback_after_second_replacement(self):
        root, paths, snap = self.fixture()
        original = {r: p.read_bytes() for r, p in paths.items()}
        plan = make_plan(paths, snap)
        count = 0
        def fail_second(src, dst):
            nonlocal count
            count += 1
            if count == 2:
                raise OSError("synthetic")
            os.replace(src, dst)
        out = []
        self.assertFalse(reconcile_apply(root, snap.name, plan.token, replace=fail_second, emit=out.append))
        self.assertIn("ROLLBACK PASS", out)
        self.assertEqual(original, {r: p.read_bytes() for r, p in paths.items()})

    def test_token_binds_snapshot_content(self):
        root, paths, snap = self.fixture()
        plan = make_plan(paths, snap)
        import json
        data = json.loads(snap.read_text())
        data["domains"]["switch"]["entities"][0]["friendly_name"] = "changed fictive label"
        snap.write_text(json.dumps(data))
        original = {r: p.read_bytes() for r, p in paths.items()}
        out = []
        self.assertFalse(reconcile_apply(root, snap.name, plan.token, emit=out.append))
        self.assertIn("B3 RECONCILE APPLY FAIL: PLAN_TOKEN_MISMATCH", out)
        self.assertEqual(original, {r: p.read_bytes() for r, p in paths.items()})
        self.assertFalse((root / "migration_backups").exists())

    def test_unknown_specialized_class_not_guessed(self):
        root, paths, snap = self.fixture()
        import json
        data = json.loads(snap.read_text())
        row = next(r for r in data["domains"]["sensor"]["entities"]
                   if r["entity_id"] == "sensor.example_temp")
        row["attributes"] = {"unit_of_measurement": "°C"}
        snap.write_text(json.dumps(data))
        with self.assertRaisesRegex(MigrationError, "APPROVED_RECONCILIATION_SHAPE_CHANGED"):
            make_plan(paths, snap)

    def test_zone_not_guessed(self):
        root, paths, snap = self.fixture()
        import json
        data = json.loads(snap.read_text())
        data["domains"]["switch"]["entities"][0]["area_id"] = "fictitious_area"
        snap.write_text(json.dumps(data))
        with self.assertRaisesRegex(MigrationError, "AREA_METADATA_CHANGED_REVIEW"):
            make_plan(paths, snap)

    def test_archive_all_group_retains_mapping(self):
        text = "devices: {}\nsensors:\n  fictive: {entity_id: sensor.example}\n# footer\n"
        result = archive_aliases(text, {"devices": {}, "sensors": {"fictive": {"entity_id": "sensor.example"}}})
        self.assertEqual(load_mapping(MemoryFile(result)), {"devices": {}, "sensors": {}})
        self.assertIn("# footer", result)

    def test_backup_failure_no_writes(self):
        root, paths, snap = self.fixture()
        plan = make_plan(paths, snap)
        original = {r: p.read_bytes() for r, p in paths.items()}
        (root / "migration_backups").write_text("fictitious")
        out = []
        self.assertFalse(reconcile_apply(root, snap.name, plan.token, emit=out.append))
        self.assertIn("NO ACTIVE FILES CHANGED BY RECONCILIATION", out)
        self.assertEqual(original, {r: p.read_bytes() for r, p in paths.items()})

    def test_interrupt_after_atomic_replace(self):
        root, paths, snap = self.fixture()
        plan = make_plan(paths, snap)
        original = {r: p.read_bytes() for r, p in paths.items()}
        def interrupt(src, dst):
            os.replace(src, dst)
            raise KeyboardInterrupt
        out = []
        self.assertFalse(reconcile_apply(root, snap.name, plan.token, emit=out.append, replace=interrupt))
        self.assertIn("ROLLBACK PASS", out)
        self.assertEqual(original, {r: p.read_bytes() for r, p in paths.items()})

    def test_old_snapshot_rejected(self):
        root, paths, snap = self.fixture()
        import json
        data = json.loads(snap.read_text())
        data["generated_at"] = "2000-01-01T00:00:00+00:00"
        snap.write_text(json.dumps(data))
        with self.assertRaisesRegex(MigrationError, "SNAPSHOT_NOT_RECENT"):
            make_plan(paths, snap)

    def test_swapped_match_same_counts_rejected(self):
        root, paths, snap = self.fixture()
        import json
        data = json.loads(snap.read_text())
        generic = next(r for r in data["domains"]["sensor"]["entities"]
                       if r["entity_id"] == "sensor.example_generic")
        generic["entity_id"] = "sensor.example_missing_0"
        snap.write_text(json.dumps(data))
        with self.assertRaisesRegex(MigrationError, "APPROVED_ALIAS_DECISIONS_CHANGED"):
            make_plan(paths, snap)

    def test_changed_match_count_rejected(self):
        root, paths, snap = self.fixture()
        import json
        data = json.loads(snap.read_text())
        data["domains"]["switch"]["entities"].pop()
        data["domains"]["switch"]["count"] -= 1
        data["total_entities"] -= 1
        snap.write_text(json.dumps(data))
        with self.assertRaisesRegex(MigrationError, "APPROVED_RECONCILIATION_SHAPE_CHANGED"):
            make_plan(paths, snap)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    mode.add_argument("--self-test", action="store_true")
    parser.add_argument("--snapshot", help="Recent, reviewed JSON filename under private knowledge/")
    parser.add_argument("--expect-plan")
    args = parser.parse_args()
    if args.self_test:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(ReconcileTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        print(f"B3 RECONCILE SELF-TEST {'PASS' if result.wasSuccessful() else 'FAIL'}: "
              f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
        return 0 if result.wasSuccessful() else 1
    if not args.snapshot:
        parser.error("--snapshot is required")
    if args.apply and (not args.expect_plan or not re.fullmatch(r"[a-f0-9]{64}", args.expect_plan)):
        parser.error("--apply requires the exact --expect-plan token")
    if args.dry_run and args.expect_plan:
        parser.error("--expect-plan requires --apply")
    try:
        root = private_root()
        if args.apply:
            return 0 if reconcile_apply(root, args.snapshot, args.expect_plan) else 1
        plan = make_plan(checked_paths(root), snapshot_path(root, args.snapshot))
        print("\n".join(plan.report))
        print("B3 RECONCILE DRY-RUN: NO FILES WRITTEN")
        return 0
    except (MigrationError, SnapshotError, ReferenceError) as exc:
        print("B3 RECONCILE FAIL: " + str(exc))
    except Exception:
        print("B3 RECONCILE FAIL: RESOURCE_OR_LAYOUT_INVALID")
    return 1


if __name__ == "__main__":
    sys.exit(main())
