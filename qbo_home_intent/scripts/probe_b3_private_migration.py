#!/usr/bin/env python3
"""B3.1 migration preview. Strictly in memory: no changes or backup creation.

Only fixed filenames, schema codes, line numbers and counts are printed.
--apply is intentionally not implemented until the plan is reviewed.
"""
from __future__ import annotations

import argparse
import copy
import io
from pathlib import Path
import sys
import tempfile
import unittest
from dataclasses import dataclass, field

import yaml
from yaml.nodes import MappingNode, ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.execution_policy import CONTROL_ACTIONS, READ_ACTIONS, SENSOR_CLASSES
from qbo_home_intent.private_data import private_resource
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


def preview_text(relative, text):
    plan = Plan()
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
            nonlocal blocked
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
                    plan.messages.append(f"REVIEW RULE_ID_METADATA_PRESERVED count={identifiers}")
                    plan.review += 1

        if relative == "knowledge/virtual_objects.yaml":
            rows = field_node(root, "virtual_objects")
            if isinstance(rows, SequenceNode) and isinstance(old.get("virtual_objects"), list):
                retained = []
                retained_values = []
                for i, (row, value) in enumerate(zip(rows.value, old["virtual_objects"]), 1):
                    if isinstance(value, dict) and value.get("entity_id") == "":
                        plan.messages.append(f"ARCHIVE_ONLY_VIRTUAL row={i} line={line(row)}")
                        plan.review += 1
                    else:
                        retained.append(row)
                        retained_values.append(value)
                rows.value[:] = retained
                expected["virtual_objects"] = retained_values

        # Serialization is in-memory only; the eventual writer must preserve
        # source comments or archive the source and verify the resulting data.
        candidate = yaml.serialize(root, Dumper=yaml.SafeDumper)
        memo = MemoryFile(candidate)
        # Apply the *real* strict loader and verify against old effective data
        # with only the explicitly reported transformations above.
        if not equal_data(load_mapping(memo), expected):
            plan.messages.append("BLOCK EFFECTIVE_DATA_CHANGED_UNEXPECTEDLY")
            return plan
        plan.messages.append("EFFECTIVE_DATA_CHECK PASS")
        plan.candidate = memo
        return plan
    except Exception:
        plan.messages.append("BLOCK PREVIEW_UNREADABLE_OR_UNSUPPORTED")
        plan.candidate = None
        return plan
    finally:
        loader.dispose()


def preview_resource(relative, resource):
    try:
        return preview_text(relative, resource(relative).read_text(encoding="utf-8"))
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


def audit(resource=private_resource):
    """Assemble sanitized lines; never return a private value or serialized candidate."""
    plans = {relative: preview_resource(relative, resource) for relative in _RESOURCES}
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
        areas = load_areas(candidate("config/areas.yaml"))
        aliases = load_aliases(candidate("config/aliases.yaml"))
        caps = load_mapping(candidate("config/capabilities.yaml"))["capabilities"]
        historical = plans["config/aliases.yaml"].historical_aliases
        known_historical = sum(bool(a.get("entity_id") in ids) for a in historical)
        lines.append(f"historical sensor aliases: total={len(historical)} "
                     f"target_in_inventory={known_historical} "
                     f"target_not_in_inventory={len(historical)-known_historical}")
        active = [a for group in aliases.values() for a in group.values() if a.get("entity_id")]
        lines.append("independent inventory checks: "
                     f"duplicate_entities={len(objects)+len(virtual)-len(ids)} "
                     f"active_alias_targets_missing={sum(a['entity_id'] not in ids for a in active)} "
                     f"active_alias_class_mismatch={sum(bool(a.get('device_class') and a['entity_id'] in ids and a['device_class'] != ids[a['entity_id']]['device_class'] and not (a['device_class'] == 'sensor' and a['entity_id'].startswith('sensor.'))) for a in active)} "
                     f"object_areas_missing={sum(bool(o.get('area') and o['area'] not in areas) for o in ids.values())} "
                     f"object_capabilities_missing={sum(o['device_class'] not in caps and not (o['device_class'] in SENSOR_CLASSES and 'sensor' in caps) for o in ids.values())}")
    except Exception:
        lines.append("independent inventory checks: NOT_AVAILABLE")

    strict = check_references(candidate)
    lines.append("Predicted B3 checks (in-memory proposal, NOT installed):")
    lines.extend(f"  {name}: {result}" for name, result in strict.items())
    passing = sum(result == "PASS" for result in strict.values())
    lines.append(f"B3.1 DRY-RUN: predicted={passing}/{len(strict)} "
                 f"candidate_files={sum(p.candidate is not None for p in plans.values())}/{len(plans)} "
                 f"review_items={sum(p.review for p in plans.values())}; NO FILES WRITTEN")
    return lines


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
        self.assertIn("REVIEW RULE_ID_METADATA_PRESERVED count=1", plan.messages)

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
    args = parser.parse_args()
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
