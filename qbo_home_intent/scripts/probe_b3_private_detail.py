#!/usr/bin/env python3
"""Read-only, redacted follow-up to B3 --private-check.

Reports ALL duplicate mapping keys and invalid virtual entity shapes without
printing private YAML keys, values, names or paths. No ROS or network.
"""
from __future__ import annotations

import argparse
from pathlib import Path
import sys
import unittest

import yaml
from yaml.nodes import MappingNode, ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.private_data import private_resource
from qbo_home_intent.reference import entity_id

_RESOURCES = (
    "config/actions.yaml", "config/areas.yaml", "config/aliases.yaml",
    "knowledge/home_objects.yaml", "knowledge/virtual_objects.yaml",
    "config/capabilities.yaml", "config/safety.yaml",
)
_VIRTUAL_FIELDS = frozenset({
    "entity_id", "id", "device_class", "area", "label", "aliases",
    "entities", "entity_ids", "members", "targets", "target", "source",
    "sources", "service", "command", "actions", "type", "virtual_type",
    "expression", "components", "items", "group", "domain",
})
_STR = "tag:yaml.org,2002:str"
_NULL = "tag:yaml.org,2002:null"
_MERGE = "tag:yaml.org,2002:merge"


def line(node):
    return node.start_mark.line + 1


def shape(node):
    """Fixed labels only."""
    if isinstance(node, MappingNode):
        return "MAPPING"
    if isinstance(node, SequenceNode):
        return "SEQUENCE"
    if isinstance(node, ScalarNode):
        if node.tag == _NULL:
            return "NULL"
        if node.tag == _STR:
            return "EMPTY_STRING" if not node.value.strip() else "STRING"
        return "OTHER_SCALAR"
    return "UNKNOWN"


def same_structure(left, right):
    """Compare exact YAML structures, including sequence and mapping order.

    This does NOT establish semantic equivalence or authorize removal.
    Formatting, comments and scalar styles are not considered.
    """
    if type(left) is not type(right) or left.tag != right.tag:
        return False
    if isinstance(left, ScalarNode):
        return left.value == right.value
    if len(left.value) != len(right.value):
        return False
    if isinstance(left, SequenceNode):
        return all(same_structure(a, b) for a, b in zip(left.value, right.value))
    return all(same_structure(ka, kb) and same_structure(va, vb)
               for (ka, va), (kb, vb) in zip(left.value, right.value))


def duplicate_findings(root):
    findings = []
    loader = yaml.SafeLoader("")

    def walk(node):
        if isinstance(node, MappingNode):
            seen = {}
            for key, value in node.value:
                if key.tag == _MERGE:
                    findings.append(f"YAML_MERGE_UNSUPPORTED line={line(key)}")
                elif not isinstance(key, ScalarNode):
                    findings.append(f"YAML_NONSCALAR_KEY line={line(key)}")
                else:
                    # Use the same key typing as the actual strict loader:
                    # e.g. 1 and true compare equal as Python dictionary keys.
                    try:
                        decoded = loader.construct_object(key, deep=True)
                        hash(decoded)
                        if decoded in seen:
                            original, prior = seen[decoded]
                            kind = ("IDENTICAL_STRUCTURE" if same_structure(prior, value)
                                    else "DIFFERENT_OR_REORDERED")
                            findings.append(f"DUPLICATE previous={line(original)} repeated={line(key)} "
                                            f"{kind} old={shape(prior)} new={shape(value)}")
                        seen[decoded] = (key, value)
                    except (TypeError, ValueError, yaml.YAMLError):
                        findings.append(f"YAML_KEY_UNSUPPORTED line={line(key)}")
                walk(value)
        elif isinstance(node, SequenceNode):
            for entry in node.value:
                walk(entry)

    try:
        walk(root)
    finally:
        loader.dispose()
    return findings


def virtual_findings(root):
    if not isinstance(root, MappingNode):
        return ["VIRTUAL_ROOT_NOT_MAPPING"]
    sections = [v for k, v in root.value if isinstance(k, ScalarNode)
                and k.tag == _STR and k.value == "virtual_objects"]
    if len(sections) != 1 or not isinstance(sections[0], SequenceNode):
        return ["VIRTUAL_SECTION_NOT_UNIQUE_SEQUENCE"]
    findings = []
    for index, row in enumerate(sections[0].value, 1):
        if not isinstance(row, MappingNode):
            findings.append(f"VIRTUAL row={index} line={line(row)} OBJECT_NOT_MAPPING")
            continue
        fields = {}
        for k, v in row.value:
            if isinstance(k, ScalarNode) and k.tag == _STR:
                fields[k.value] = v
        node = fields.get("entity_id")
        if node is None:
            reason = "ENTITY_ID_MISSING"
        elif not isinstance(node, ScalarNode) or node.tag != _STR:
            reason = "ENTITY_ID_" + shape(node)
        elif not node.value.strip():
            reason = "ENTITY_ID_EMPTY"
        elif not entity_id(node.value):
            reason = "ENTITY_ID_NOT_HA_FORMAT"
        else:
            continue
        # A whitelist of schema field names, never actual arbitrary YAML keys.
        known = " ".join(f"{key}={shape(fields[key])}" for key in sorted(fields.keys() & _VIRTUAL_FIELDS))
        other = len(row.value) - len(fields.keys() & _VIRTUAL_FIELDS)
        findings.append(f"VIRTUAL row={index} line={line(row)} {reason} "
                        f"fields=[{known}] other_fields={other}")
    return findings


def inspect_text(text, virtual=False):
    """Return sanitized findings. Never expose parser exception content."""
    try:
        # Alias nodes share source marks and can be recursive; require manual
        # review instead of emitting potentially inaccurate line pairs.
        if any(getattr(event, "anchor", None) is not None
               for event in yaml.parse(text, Loader=yaml.SafeLoader)):
            return ["YAML_ANCHORS_REQUIRE_MANUAL_REVIEW"]
        root = yaml.compose(text, Loader=yaml.SafeLoader)
        if not isinstance(root, MappingNode):
            return ["YAML_ROOT_NOT_MAPPING"]
        findings = duplicate_findings(root)
        if virtual:
            findings.extend(virtual_findings(root))
        return findings
    except Exception:
        return ["YAML_UNREADABLE_OR_UNSUPPORTED"]


def inspect_resource(relative, resource=private_resource):
    try:
        return inspect_text(resource(relative).read_text(encoding="utf-8"),
                            virtual=relative == "knowledge/virtual_objects.yaml")
    except Exception:
        return ["RESOURCE_UNREADABLE_OR_MISSING"]


class DetailTests(unittest.TestCase):
    def test_identical_and_different_duplicates(self):
        text = "private_marker: [1, 2]\nprivate_marker: [1, 2]\nprivate_marker: [2, 1]\n"
        self.assertEqual(inspect_text(text), [
            "DUPLICATE previous=1 repeated=2 IDENTICAL_STRUCTURE old=SEQUENCE new=SEQUENCE",
            "DUPLICATE previous=2 repeated=3 DIFFERENT_OR_REORDERED old=SEQUENCE new=SEQUENCE",
        ])

    def test_nested_and_root_duplicates(self):
        text = "private_marker:\n  secret: a\n  secret: b\nprivate_marker:\n  secret: b\n"
        result = inspect_text(text)
        self.assertEqual(len(result), 2)
        self.assertIn("previous=2 repeated=3", result[0])
        self.assertIn("previous=1 repeated=4", result[1])
        self.assertNotIn("private_marker", str(result))
        self.assertNotIn("secret", str(result))

    def test_typed_duplicate(self):
        self.assertIn("previous=1 repeated=2", inspect_text("1: old\ntrue: new\n")[0])

    def test_virtual_shapes(self):
        result = inspect_text(
            "virtual_objects:\n"
            "  - id: private_marker\n    members: [private_member]\n"
            "  - entity_id: ''\n"
            "  - entity_id: [private_member]\n"
            "  - entity_id: not_a_ha_entity\n"
            "  - entity_id: light.example\n", virtual=True)
        self.assertEqual(len(result), 4)
        self.assertIn("row=1 line=2 ENTITY_ID_MISSING", result[0])
        self.assertIn("members=SEQUENCE", result[0])
        self.assertIn("ENTITY_ID_EMPTY", result[1])
        self.assertIn("ENTITY_ID_SEQUENCE", result[2])
        self.assertIn("ENTITY_ID_NOT_HA_FORMAT", result[3])
        self.assertNotIn("private_marker", str(result))
        self.assertNotIn("private_member", str(result))

    def test_invalid_yaml_is_redacted(self):
        self.assertEqual(inspect_text("private_marker: [unfinished"), ["YAML_UNREADABLE_OR_UNSUPPORTED"])

    def test_anchor_requires_manual_review(self):
        self.assertEqual(inspect_text("a: &a [1]\nb: *a\n"), ["YAML_ANCHORS_REQUIRE_MANUAL_REVIEW"])

    def test_healthy(self):
        self.assertEqual(inspect_text("virtual_objects: []\n", virtual=True), [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--self-test", action="store_true", help="Run synthetic tests only")
    args = parser.parse_args()
    if args.self_test:
        suite = unittest.defaultTestLoader.loadTestsFromTestCase(DetailTests)
        result = unittest.TextTestRunner(verbosity=2).run(suite)
        print(f"B3 PRIVATE DETAIL SELF-TEST {'PASS' if result.wasSuccessful() else 'FAIL'}: "
              f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
        return 0 if result.wasSuccessful() else 1

    total = 0
    for relative in _RESOURCES:
        findings = inspect_resource(relative)
        print(Path(relative).name + ":")
        for finding in findings:
            print("  " + finding)
        if not findings:
            print("  NO_DUPLICATES_OR_VIRTUAL_SHAPE_ISSUES")
        total += len(findings)
    print(f"B3 PRIVATE DETAIL: {total} finding(s); read-only, no changes")
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
