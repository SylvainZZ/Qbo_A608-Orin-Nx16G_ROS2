#!/usr/bin/env python3
"""Compare missing Home Intent alias targets against a private saved HA snapshot.

Read-only, offline. Exact entity IDs only; no fuzzy matching or automatic
object creation. The report contains fixed codes, YAML line numbers and counts,
never entity IDs, labels, states, measurements, aliases, or arbitrary paths.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import tempfile
import unittest

import yaml
from yaml.nodes import MappingNode, ScalarNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.execution_policy import DOMAIN_BY_CLASS, SENSOR_CLASSES
from qbo_home_intent.private_data import private_resource
from qbo_home_intent.reference import (
    ReferenceError, entity_id, load_aliases, load_areas, load_mapping,
)
from qbo_home_intent.resolver import HomeResolver

_UNITS = {
    "temperature": {"°C", "°F", "K"},
    "power": {"W", "kW", "MW"},
    "energy": {"Wh", "kWh", "MWh", "J", "kJ", "MJ", "GJ"},
    "battery": {"%"},
}
_SNAPSHOT_MAX_BYTES = 64 * 1024 * 1024


class SnapshotError(ValueError):
    """Fixed diagnostic codes only."""


@dataclass
class Snapshot:
    entities: dict = field(repr=False)
    time_status: str
    age_hours: int | None


def unique_json(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise SnapshotError("DUPLICATE_JSON_KEY")
        result[key] = value
    return result


def require(condition, code):
    if not condition:
        raise SnapshotError(code)


def parse_snapshot(text, now=None):
    """Validate the structure produced by ha_entities_sync._write_json.

    A valid snapshot may still be filtered, incomplete or stale. In particular,
    an absent ID is NOT evidence that an entity has been deleted from HA.
    """
    now = now or datetime.now(timezone.utc)
    try:
        data = json.loads(text, object_pairs_hook=unique_json)
    except SnapshotError:
        raise
    except Exception:
        raise SnapshotError("SNAPSHOT_INVALID_JSON") from None
    require(isinstance(data, dict), "SNAPSHOT_SCHEMA_INVALID")
    domains = data.get("domains")
    require(isinstance(domains, dict), "SNAPSHOT_SCHEMA_INVALID")
    require(type(data.get("total_domains")) is int and data["total_domains"] == len(domains),
            "SNAPSHOT_DOMAIN_COUNT_MISMATCH")
    entities = {}
    for domain, group in domains.items():
        require(isinstance(group, dict), "SNAPSHOT_GROUP_INVALID")
        rows = group.get("entities")
        require(isinstance(rows, list) and type(group.get("count")) is int
                and group["count"] == len(rows), "SNAPSHOT_GROUP_COUNT_MISMATCH")
        for row in rows:
            require(isinstance(row, dict), "SNAPSHOT_ROW_INVALID")
            target = row.get("entity_id")
            require(entity_id(target) and target.split(".", 1)[0] == domain,
                    "SNAPSHOT_ENTITY_INVALID")
            require(target not in entities, "SNAPSHOT_DUPLICATE_ENTITY")
            entities[target] = row
    require(type(data.get("total_entities")) is int and data["total_entities"] == len(entities),
            "SNAPSHOT_ENTITY_COUNT_MISMATCH")

    age_hours = None
    try:
        stamp = data["generated_at"]
        require(isinstance(stamp, str), "SNAPSHOT_TIME_INVALID")
        created = datetime.fromisoformat(stamp.replace("Z", "+00:00"))
        require(created.tzinfo is not None, "SNAPSHOT_TIME_INVALID")
        elapsed = (now - created).total_seconds()
        if elapsed < 0:
            time_status = "FUTURE_OR_CLOCK_SKEW"
        else:
            time_status = "RECORDED_EXPORT_TIME"
            age_hours = int(elapsed // 3600)
    except (KeyError, ValueError, TypeError, OverflowError):
        time_status = "EXPORT_TIME_UNKNOWN"
    return Snapshot(entities, time_status, age_hours)


def read_snapshot(resource, relative="knowledge/ha_entities.json"):
    try:
        path = resource(relative)
        # Bound the read, not only the reported file size.
        with path.open("rb") as stream:
            raw = stream.read(_SNAPSHOT_MAX_BYTES + 1)
        require(len(raw) <= _SNAPSHOT_MAX_BYTES, "SNAPSHOT_TOO_LARGE")
        return parse_snapshot(raw.decode("utf-8")), "AVAILABLE"
    except FileNotFoundError:
        return None, "NOT_AVAILABLE"
    except SnapshotError as exc:
        return None, str(exc)
    except Exception:
        return None, "SNAPSHOT_UNREADABLE"


def class_evidence(domain, alias_kind, row):
    """Describe metadata; never infer specialized sensors from names/units."""
    attrs = row.get("attributes")
    attrs = attrs if isinstance(attrs, dict) else {}
    if domain not in set(DOMAIN_BY_CLASS.values()):
        return None, "UNSUPPORTED_DOMAIN", "NOT_APPLICABLE"
    if domain != "sensor":
        if alias_kind and alias_kind != domain:
            return None, "ALIAS_CLASS_CONFLICT", "NOT_APPLICABLE"
        return domain, "DOMAIN_ONLY", "NOT_APPLICABLE"
    ha_kind = attrs.get("device_class")
    known_kind = ha_kind if isinstance(ha_kind, str) and ha_kind in SENSOR_CLASSES - {"sensor"} else None
    if alias_kind in SENSOR_CLASSES - {"sensor"}:
        if known_kind and known_kind != alias_kind:
            return None, "ALIAS_CLASS_CONFLICT", "NOT_QUALIFIED"
        if known_kind != alias_kind:
            return None, "SPECIALIZED_CLASS_UNVERIFIED", "NOT_QUALIFIED"
    kind = known_kind or "sensor"
    if not known_kind:
        return kind, "GENERIC_SENSOR_ONLY", "NOT_APPLICABLE"
    unit = attrs.get("unit_of_measurement")
    unit_status = ("DECLARED_UNIT_HINT" if isinstance(unit, str) and unit in _UNITS[known_kind]
                   else "UNIT_MISSING" if unit is None or unit == "" else "UNIT_REVIEW")
    return kind, "HA_DEVICE_CLASS_HINT", unit_status


def metadata_evidence(row, areas, caps, alias_kind):
    domain = row["entity_id"].split(".", 1)[0]
    kind, evidence, unit = class_evidence(domain, alias_kind, row)
    state = row.get("state")
    availability = ("SNAPSHOT_UNAVAILABLE" if state == "unavailable" else
                    "SNAPSHOT_UNKNOWN" if state == "unknown" or not isinstance(state, str) or not state
                    else "SNAPSHOT_STATE_RECORDED")
    area = row.get("area_id")
    area_status = ("ABSENT_OR_UNASSIGNED" if area is None or area == "" else
                   "AREA_ID_MATCH" if isinstance(area, str) and area in areas else "AREA_REVIEW")
    label = row.get("friendly_name")
    label_status = "RECORDED" if isinstance(label, str) and label.strip() else "MISSING"
    capability = ("DECLARED" if kind and (kind in caps or
                  kind in SENSOR_CLASSES and "sensor" in caps) else "REVIEW")
    return (
        f"class_hint={kind or 'NONE'} evidence={evidence} unit={unit} "
        f"state={availability} area={area_status} label={label_status} capability={capability}"
    )


def alias_lines(path):
    """Map private keys to source lines internally, never print the keys."""
    root = yaml.compose(path.read_text(encoding="utf-8"), Loader=yaml.SafeLoader)
    locations = {}
    if isinstance(root, MappingNode):
        for group, values in root.value:
            if isinstance(group, ScalarNode) and isinstance(values, MappingNode):
                for key, _ in values.value:
                    if isinstance(key, ScalarNode):
                        locations[(group.value, key.value)] = key.start_mark.line + 1
    return locations


def audit(resource=private_resource, snapshot_relative="knowledge/ha_entities.json"):
    lines = []
    try:
        resolver = HomeResolver(resource("knowledge/home_objects.yaml"),
                                resource("knowledge/virtual_objects.yaml"))
        objects = {row["entity_id"] for row in resolver.objects}
        alias_path = resource("config/aliases.yaml")
        aliases = load_aliases(alias_path)
        locations = alias_lines(alias_path)
        areas = load_areas(resource("config/areas.yaml"))
        caps = load_mapping(resource("config/capabilities.yaml"))["capabilities"]
        require(isinstance(caps, dict), "CAPABILITY_SCHEMA_INVALID")
    except ReferenceError as exc:
        return [f"B3 ALIAS CHECK FAIL: {exc}"], False
    except SnapshotError as exc:
        return [f"B3 ALIAS CHECK FAIL: {exc}"], False
    except Exception:
        return ["B3 ALIAS CHECK FAIL: PRIVATE_REFERENCE_UNREADABLE"], False

    missing = []
    direct = 0
    for group, entries in aliases.items():
        for key, spec in entries.items():
            target = spec.get("entity_id")
            if target:
                direct += 1
                if target not in objects:
                    missing.append((group, locations.get((group, key), 0), spec))
    targets = Counter(spec["entity_id"] for _, _, spec in missing)
    lines.append(f"Home Intent: direct_aliases={direct} missing_aliases={len(missing)} "
                 f"distinct_missing_targets={len(targets)}")
    snapshot, status = read_snapshot(resource, snapshot_relative)
    lines.append(f"HA snapshot: {status}; LIVE_VERIFICATION=NOT_PERFORMED")
    if snapshot:
        age = str(snapshot.age_hours) if snapshot.age_hours is not None else "UNKNOWN"
        lines.append(f"snapshot metadata: export_time={snapshot.time_status} age_hours={age} "
                     "coverage=UNDECLARED; no proof of current HA state")
    found, absent, unverified = 0, 0, 0
    for index, (group, lineno, spec) in enumerate(missing, 1):
        target = spec["entity_id"]
        domain = target.split(".", 1)[0]
        safe_domain = domain if domain in set(DOMAIN_BY_CLASS.values()) else "OTHER"
        prefix = (f"A{index:02d} group={group} line={lineno} domain={safe_domain} "
                  f"shared_target={'YES' if targets[target] > 1 else 'NO'}")
        if snapshot is None:
            unverified += 1
            lines.append(prefix + " result=NOT_CHECKED")
        elif target not in snapshot.entities:
            absent += 1
            lines.append(prefix + " result=ABSENT_FROM_SNAPSHOT")
        else:
            found += 1
            lines.append(prefix + " result=EXACT_SNAPSHOT_MATCH " +
                         metadata_evidence(snapshot.entities[target], areas, caps, spec.get("device_class", "")))
    lines.append(f"B3 ALIAS SNAPSHOT: matched={found} absent={absent} not_checked={unverified} "
                 f"total={len(missing)}; NO FILES WRITTEN")
    return lines, snapshot is not None


def example_snapshot(rows, stamp="2026-01-01T10:00:00+00:00"):
    domains = {}
    for row in rows:
        group = domains.setdefault(row["entity_id"].split(".")[0], {"entities": [], "count": 0})
        group["entities"].append(row)
        group["count"] += 1
    return json.dumps({"generated_at": stamp, "total_entities": len(rows),
                       "total_domains": len(domains), "domains": domains})


class AliasTests(unittest.TestCase):
    def test_exact_snapshot_and_time(self):
        value = parse_snapshot(example_snapshot([{"entity_id": "sensor.example"}]),
                               datetime(2026, 1, 2, 10, tzinfo=timezone.utc))
        self.assertIn("sensor.example", value.entities)
        self.assertEqual(value.age_hours, 24)
        self.assertEqual(value.time_status, "RECORDED_EXPORT_TIME")

    def test_future_and_naive_time_not_qualified(self):
        value = parse_snapshot(example_snapshot([], "2027-01-01T00:00:00+00:00"),
                               datetime(2026, 1, 2, tzinfo=timezone.utc))
        self.assertEqual(value.time_status, "FUTURE_OR_CLOCK_SKEW")
        self.assertIsNone(value.age_hours)
        self.assertEqual(parse_snapshot(example_snapshot([], "2026-01-01T10:00:00")).time_status,
                         "EXPORT_TIME_UNKNOWN")

    def test_duplicate_entity(self):
        with self.assertRaisesRegex(SnapshotError, "SNAPSHOT_DUPLICATE_ENTITY"):
            parse_snapshot(example_snapshot([{"entity_id": "sensor.example"}] * 2))

    def test_duplicate_json_key(self):
        with self.assertRaisesRegex(SnapshotError, "DUPLICATE_JSON_KEY"):
            parse_snapshot('{"domains": {}, "domains": {}}')

    def test_count_mismatch(self):
        data = json.loads(example_snapshot([{"entity_id": "sensor.example"}]))
        data["total_entities"] = 2
        with self.assertRaisesRegex(SnapshotError, "SNAPSHOT_ENTITY_COUNT_MISMATCH"):
            parse_snapshot(json.dumps(data))

    def test_domain_mismatch(self):
        data = json.loads(example_snapshot([{"entity_id": "sensor.example"}]))
        data["domains"]["light"] = data["domains"].pop("sensor")
        with self.assertRaisesRegex(SnapshotError, "SNAPSHOT_ENTITY_INVALID"):
            parse_snapshot(json.dumps(data))

    def test_class_requires_metadata(self):
        self.assertEqual(class_evidence("sensor", "", {"attributes": {"unit_of_measurement": "°C"}}),
                         ("sensor", "GENERIC_SENSOR_ONLY", "NOT_APPLICABLE"))
        self.assertEqual(class_evidence("sensor", "temperature", {"attributes": {}})[1],
                         "SPECIALIZED_CLASS_UNVERIFIED")

    def test_sensor_class_conflict(self):
        self.assertEqual(class_evidence("sensor", "temperature", {"attributes": {"device_class": "power"}})[1],
                         "ALIAS_CLASS_CONFLICT")

    def test_units_and_state_hint(self):
        row = {"entity_id": "sensor.private_marker", "friendly_name": "private_label",
               "state": "unavailable", "area_id": "", "attributes": {"device_class": "power", "unit_of_measurement": "W"}}
        result = metadata_evidence(row, {}, {"sensor": {}}, "")
        self.assertIn("class_hint=power", result)
        self.assertIn("DECLARED_UNIT_HINT", result)
        self.assertIn("SNAPSHOT_UNAVAILABLE", result)
        self.assertIn("ABSENT_OR_UNASSIGNED", result)
        self.assertNotIn("private_marker", result)
        self.assertNotIn("private_label", result)

    def test_wrong_unit_is_review(self):
        self.assertEqual(class_evidence("sensor", "", {"attributes": {
            "device_class": "energy", "unit_of_measurement": "W"}})[2], "UNIT_REVIEW")

    def test_unsupported_domain(self):
        self.assertEqual(class_evidence("camera", "", {})[1], "UNSUPPORTED_DOMAIN")

    def fixture(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        files = {
            "knowledge/home_objects.yaml": "objects: []\n",
            "knowledge/virtual_objects.yaml": "virtual_objects: []\n",
            "config/aliases.yaml": "devices: {}\nsensors:\n  private_marker: {entity_id: sensor.example, aliases: [private_alias]}\n  another: {entity_id: sensor.exampler}\n",
            "config/areas.yaml": "areas: {}\n",
            "config/capabilities.yaml": "capabilities: {sensor: {read_only: true, actions: []}}\n",
        }
        for relative, content in files.items():
            path = root / relative
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(content, encoding="utf-8")
        return root

    def test_audit_no_fuzzy_or_private_output_or_writes(self):
        root = self.fixture()
        (root / "knowledge/ha_entities.json").write_text(example_snapshot([
            {"entity_id": "sensor.example", "state": "123.456private", "friendly_name": "private_label",
             "attributes": {"device_class": "temperature", "unit_of_measurement": "°C"}}
        ]), encoding="utf-8")
        before = {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines, ok = audit(lambda relative: root / relative)
        after = {p.relative_to(root): p.read_bytes() for p in root.rglob("*") if p.is_file()}
        report = "\n".join(lines)
        self.assertTrue(ok)
        self.assertIn("matched=1 absent=1 not_checked=0 total=2", report)
        self.assertIn("line=3", report)
        for marker in ("sensor.example", "private_marker", "private_alias", "private_label", "123.456private"):
            self.assertNotIn(marker, report)
        self.assertEqual(before, after)

    def test_missing_snapshot_is_not_absence(self):
        root = self.fixture()
        lines, ok = audit(lambda relative: root / relative)
        self.assertFalse(ok)
        self.assertIn("matched=0 absent=0 not_checked=2", "\n".join(lines))

    def test_malformed_snapshot_redacted(self):
        root = self.fixture()
        (root / "knowledge/ha_entities.json").write_text('{"private_label":', encoding="utf-8")
        lines, ok = audit(lambda relative: root / relative)
        self.assertFalse(ok)
        self.assertIn("SNAPSHOT_INVALID_JSON", "\n".join(lines))
        self.assertNotIn("private_label", "\n".join(lines))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--snapshot", default="ha_entities.json",
                        help="Existing JSON filename in private knowledge/; no external paths")
    args = parser.parse_args()
    if args.self_test:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(AliasTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        print(f"B3 ALIAS SELF-TEST {'PASS' if result.wasSuccessful() else 'FAIL'}: "
              f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
        return 0 if result.wasSuccessful() else 1
    name = Path(args.snapshot)
    if name.name != args.snapshot or name.suffix != ".json":
        parser.error("--snapshot requires a JSON filename within private knowledge/")
    lines, ok = audit(snapshot_relative="knowledge/" + name.name)
    print("\n".join(lines))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
