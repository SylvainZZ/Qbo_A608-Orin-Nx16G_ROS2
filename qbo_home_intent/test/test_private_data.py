"""Offline regression tests for the private Home Intent resource layout."""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import yaml

from qbo_home_intent.classifier import IntentClassifier
from qbo_home_intent.slot_extractor import SlotExtractor
from qbo_home_intent.resolver import HomeResolver
from qbo_home_intent.validator import IntentValidator
from qbo_home_intent.private_data import (
    private_root, private_resource, private_test_files,
    private_inventory_path, write_private_inventory,
)


class PrivateDataTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.home = Path(self.temp.name)
        self.root = self.home / "qbo_private" / "home_intent"
        self.root.mkdir(mode=0o700, parents=True)
        patcher = patch("qbo_home_intent.private_data.Path.home", return_value=self.home)
        patcher.start()
        self.addCleanup(patcher.stop)
        self.write_yaml("config/actions.yaml", {
            "control": {"turn_on": {"verbs": ["allume"], "targets": ["light"]}},
            "query": {},
        })
        self.write_yaml("config/areas.yaml", {
            "areas": {"piece_exemple": {"aliases": ["piece exemple"]}},
        })
        self.write_yaml("config/aliases.yaml", {
            "devices": {"lampe": {"aliases": ["lampe"], "device_class": "light"}},
            "sensors": {},
        })
        self.write_yaml("config/capabilities.yaml", {
            "capabilities": {
                "light": {"actions": ["turn_on"]},
                "sensor": {"read_only": True},
            },
        })
        self.write_yaml("config/safety.yaml", {
            "risk_levels": {0: {"requires_confirmation": False}, 2: {"requires_confirmation": True}},
            "rules": [{
                "entity_id": "light.exemple", "action": "turn_on",
                "risk_level": 2, "warning": "synthetic",
            }],
        })
        self.write_yaml("knowledge/home_objects.yaml", {"objects": [{
            "entity_id": "light.exemple", "area": "piece_exemple",
            "device_class": "light", "label": "lampe", "aliases": ["lampe"],
        }]})
        self.write_yaml("knowledge/virtual_objects.yaml", {"virtual_objects": []})
        self.write_yaml("tests/example.yaml", {"tests": []})

    def write_yaml(self, relative, data):
        target = self.root / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_text(yaml.safe_dump(data), encoding="utf-8")
        return target

    def test_classifier_extractor_resolver_and_rules_use_private_files(self):
        text = "allume lampe piece exemple"
        self.assertEqual(IntentClassifier().classify(text), IntentClassifier.INTENT_CONTROL)
        slots = SlotExtractor().extract(text)
        self.assertEqual((slots.action, slots.area, slots.device_class),
                         ("turn_on", "piece_exemple", "light"))
        objects = HomeResolver().resolve(area=slots.area, device_class=slots.device_class)
        self.assertEqual([o["entity_id"] for o in objects], ["light.exemple"])
        validator = IntentValidator()
        self.assertEqual(validator.validate_action("light", "turn_on"), (True, ""))
        risk, warning = validator.get_risk("light.exemple", "light", "turn_on", {})
        self.assertEqual((risk, warning), (2, "synthetic"))
        self.assertTrue(validator.confirmation_required(risk))
        self.assertFalse(validator.validate_action("sensor", "turn_on")[0])

    def test_missing_private_config_fails_without_public_fallback(self):
        (self.root / "config/safety.yaml").unlink()
        with self.assertRaises(FileNotFoundError):
            IntentValidator()

    def test_missing_private_root_fails(self):
        self.root.rename(self.root.with_name("moved"))
        with self.assertRaises(FileNotFoundError):
            private_root()

    def test_permissive_root_is_rejected(self):
        self.root.chmod(0o755)
        with self.assertRaises(PermissionError):
            private_root()

    def test_resource_cannot_escape_private_root(self):
        outside = self.home / "outside.yaml"
        outside.write_text("objects: []")
        (self.root / "knowledge/home_objects.yaml").unlink()
        (self.root / "knowledge/home_objects.yaml").symlink_to(outside)
        with self.assertRaises(ValueError):
            HomeResolver()

    def test_explicit_constructor_override_is_preserved(self):
        external = self.home / "explicit.yaml"
        external.write_text("control: {turn_on: {verbs: [active]}}\nquery: {}\n")
        self.assertEqual(IntentClassifier(actions_path=external).classify("active"),
                         IntentClassifier.INTENT_CONTROL)

    def test_default_private_corpus_and_no_false_empty_success(self):
        self.assertEqual(private_test_files(), [self.root / "tests/example.yaml"])
        (self.root / "tests/example.yaml").unlink()
        with self.assertRaises(FileNotFoundError):
            private_test_files()

    def test_default_inventory_written_privately_and_overwritten_atomically(self):
        path = write_private_inventory({"total_entities": 0})
        self.assertEqual(path, self.root / "knowledge/ha_entities.json")
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        write_private_inventory({"total_entities": 1})
        self.assertEqual(json.loads(path.read_text()), {"total_entities": 1})

    def test_explicit_inventory_path_restricted_to_private_json(self):
        custom = self.root / "knowledge/filtered.json"
        self.assertEqual(private_inventory_path(custom), custom)
        safety = self.root / "config/safety.yaml"
        before = safety.read_bytes()
        for outside in (self.home / "qbo_ws/src/qbo_home_intent/knowledge/ha_entities.json",
                        safety):
            with self.assertRaises(ValueError):
                write_private_inventory({"total_entities": 1}, outside)
        self.assertEqual(safety.read_bytes(), before)
        self.assertFalse((self.home / "qbo_ws").exists())

    def test_inventory_symlink_escape_is_rejected(self):
        outside = self.home / "other.json"
        link = self.root / "knowledge/custom.json"
        link.symlink_to(outside)
        with self.assertRaises(ValueError):
            write_private_inventory({"total_entities": 1}, link)
        self.assertFalse(outside.exists())

    def test_knowledge_directory_symlink_is_rejected(self):
        (self.root / "knowledge").rename(self.root / "knowledge_saved")
        outside = self.home / "outside"
        outside.mkdir()
        (self.root / "knowledge").symlink_to(outside, target_is_directory=True)
        with self.assertRaises(ValueError):
            write_private_inventory({"total_entities": 1})
        self.assertFalse((outside / "ha_entities.json").exists())


if __name__ == "__main__":
    unittest.main()
