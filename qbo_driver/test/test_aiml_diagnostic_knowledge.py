import json
from pathlib import Path
import tempfile
import unittest
from qbo_driver.qbo_aiml.diagnostic_knowledge import DiagnosticKnowledge, level_name

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "config/knowledge_v2/diagnostics"
BATTERY = "Qboard_3|battery_ctrl: Battery Status"
LOW = "Battery Controller: Low battery"


class DiagnosticKnowledgeTests(unittest.TestCase):
    def setUp(self):
        self.registry = DiagnosticKnowledge(DATA)

    def test_exact_battery(self):
        self.assertEqual(self.registry.resolve(BATTERY, 1, LOW).intent_id, "diagnostic.battery.low")

    def test_ros_bytes(self):
        self.assertEqual(self.registry.resolve(BATTERY, b"\x01", LOW).intent_id, "diagnostic.battery.low")

    def test_stale_not_error(self):
        event = "Battery Controller: No communication with the Qboard_3"
        self.assertEqual(self.registry.resolve(BATTERY, 3, event).intent_id, "diagnostic.battery.communication")
        self.assertIsNone(self.registry.resolve(BATTERY, 2, event).response)

    def test_invalid_level(self):
        for level in (True, False, -1, 4, "1", b"", b"\x01\x02", None):
            self.assertIsNone(level_name(level))
            self.assertIsNone(self.registry.resolve(BATTERY, level, LOW).response)

    def test_wrong_category(self):
        self.assertIsNone(self.registry.resolve("Qboard_3|Battery Controller", 1, LOW).response)

    def test_wrong_hardware(self):
        self.assertIsNone(self.registry.resolve("Qboard_1|battery_ctrl: Battery Status", 1, LOW).response)

    def test_not_fuzzy(self):
        self.assertIsNone(self.registry.resolve(BATTERY, 1, LOW + "?",).response)

    def test_variant(self):
        a = self.registry.resolve(BATTERY, 1, LOW)
        b = self.registry.resolve(BATTERY, 1, LOW, 1)
        self.assertEqual(a.intent_id, b.intent_id)
        self.assertNotEqual(a.response, b.response)
        self.assertIsNone(self.registry.resolve(BATTERY, 1, LOW, 2).response)

    def test_axes(self):
        for joint in ("head_pan_joint", "head_tilt_joint"):
            result = self.registry.resolve("qbo_dynamixel|qbo_dynamixel: " + joint, "error", "Register read failed")
            self.assertEqual(result.intent_id, "diagnostic." + joint + ".register")

    def test_lcd_conflict(self):
        key = "LCD|lcd_ctrl: LCD Status"
        self.assertEqual(self.registry.resolve(key, 0, "LCD Operational").intent_id, "diagnostic.lcd.startup_ok")
        self.assertEqual(self.registry.resolve(key, 2, "LCD Operational").intent_id, "diagnostic.lcd.inconsistent")

    def test_reject_duplicate_and_template(self):
        for problem in ("duplicate", "template", "event"):
            doc = json.loads((DATA / "intents.json").read_text())
            if problem == "duplicate":
                doc["intents"].append(doc["intents"][0])
            elif problem == "template":
                doc["intents"][0]["response_variants"] = ["{unknown}"]
            else:
                item = dict(doc["intents"][0])
                item["id"] = "diagnostic.motor.duplicate"
                doc["intents"].append(item)
            with tempfile.TemporaryDirectory() as folder:
                (Path(folder) / "intents.json").write_text(json.dumps(doc))
                with self.assertRaises(ValueError):
                    DiagnosticKnowledge(folder)

    def test_migration(self):
        corpus = ROOT / "config/data_pairs"
        if not corpus.exists():
            corpus = ROOT.parent / "corpus"  # partial local audit checkout
        counts = self.registry.verify_migration(DATA, corpus)
        self.assertEqual(counts["mapped"], 41)
        self.assertEqual(sum(counts.values()), 92)

    def test_source_provenance(self):
        root = ROOT.parent
        if not (root / "qbo_arduqbo/src/controllers/base_controller.cpp").exists():
            root = root / "diag_sources"  # partial local audit checkout
        self.registry.verify_sources(root)


if __name__ == "__main__":
    unittest.main()
