import copy
import json
from pathlib import Path
import tempfile
import unittest

from qbo_driver.qbo_aiml.deterministic_diagnostics import DiagnosticLookup
from qbo_driver.qbo_aiml.diagnostic_benchmark import run

DATA = Path(__file__).resolve().parents[1] / "config" / "data_pairs"


def pair(domain="head_pan_joint", component="dynamixel", message="High temperature",
         severity="warn", answer="Avertissement pan."):
    return {"question": message, "entry": {
        "question_variants": [message], "answer": [answer],
        "meta": {"intent_kind": "diagnostic", "domain": domain,
                 "component": component, "severity_min": severity}}}


class LookupTests(unittest.TestCase):
    def setUp(self):
        self.lookup = DiagnosticLookup([pair(), pair(domain="head_tilt_joint", answer="Tilt."),
                                        pair("hardware", "orin-nx-16g", "Overheat", "error"),
                                        pair("hardware", "orin-nx-16g", "High power", "warn")])

    def test_exact_and_normalization(self):
        for level in (1, "1", "warning", "WARN"):
            with self.subTest(level=level):
                result = self.lookup.resolve(" QBO_DYNAMIXEL | HEAD_PAN_JOINT ", level,
                                             " HIGH   temperature ")
                self.assertEqual(result.answer, "Avertissement pan.")

    def test_axes_are_distinct(self):
        self.assertEqual(self.lookup.resolve("qbo_dynamixel|head_tilt_joint", "warn",
                                             "High temperature").answer, "Tilt.")
        for cat in ("head_pan_joint head_tilt_joint", "head_pan_joint unknown",
                    "head_pan_joint|head_tilt_joint", ""):
            self.assertIsNone(self.lookup.resolve("qbo_dynamixel|" + cat, "warn",
                                                 "High temperature").item)

    def test_orin_categories(self):
        self.assertEqual(self.lookup.resolve("orin-nx-16g|OrinA608Diag_node: A608 Temp",
                                             "error", "Overheat").reason, "matched")
        for cat in ("A608 Power", "Unrecognized", "A608 Temp A608 Power"):
            self.assertIsNone(self.lookup.resolve("orin-nx-16g|" + cat, "error", "Overheat").answer)

    def test_unknown_message_and_severity(self):
        for message in ("No high temperature", "High temperature!", "High temperatures",
                        "High temperature; another fault", "", None):
            self.assertIsNone(self.lookup.resolve("qbo_dynamixel|head_pan_joint", "warn",
                                                 message).answer)
        for level in ("error", "info", "stale", 3, True, None, 1.0):
            self.assertIsNone(self.lookup.resolve("qbo_dynamixel|head_pan_joint", level,
                                                 "High temperature").answer)

    def test_duplicate_and_collision(self):
        p = pair()
        duplicate = copy.deepcopy(p)
        lookup = DiagnosticLookup([p, duplicate])
        self.assertEqual(lookup.collision_count, 0)
        self.assertEqual(lookup.entry_count, 1)
        conflicting = pair(answer="Different warning.")
        lookup = DiagnosticLookup([p, conflicting])
        self.assertGreater(lookup.collision_count, 0)
        self.assertEqual(lookup.resolve("dynamixel|head_pan_joint", "warn",
                                        "High temperature").reason, "ambiguous_event")

    def test_missing_params_and_snapshot(self):
        p = pair(answer="Température {temperature}.")
        lookup = DiagnosticLookup([p])
        p["entry"]["answer"] = ["Changed."]
        self.assertEqual(lookup.resolve("dynamixel|head_pan_joint", "warn",
                                        "High temperature").reason, "missing_parameters")
        result = lookup.resolve("dynamixel|head_pan_joint", "warn", "High temperature",
                                {"temperature": 42})
        self.assertEqual(result.answer, "Température 42.")
        result.item["answer"] = ["Changed."]
        self.assertEqual(lookup.resolve("dynamixel|head_pan_joint", "warn", "High temperature",
                                        {"temperature": 42}).answer, "Température 42.")

    def test_invalid_corpus_fails_closed(self):
        for p in (pair(severity="stale"), pair(domain="unknown"),
                  pair("hardware", "orin-nx-16g", "Unregistered")):
            with self.assertRaises(ValueError):
                DiagnosticLookup([p])
        with self.assertRaises(ValueError):
            DiagnosticLookup([])

    def test_non_diagnostic_never_matches(self):
        p = pair(answer="Unwanted command")
        p["entry"]["meta"]["intent_kind"] = "command"
        lookup = DiagnosticLookup([pair(), p])
        self.assertEqual(lookup.resolve("dynamixel|head_pan_joint", "warn",
                                        "High temperature").answer, "Avertissement pan.")


class BenchmarkTests(unittest.TestCase):
    def test_frozen_cases_and_corpus(self):
        report = run(DATA)
        self.assertEqual(len(report["cases"]), 15)
        self.assertEqual(sum(r["expected"] == "matched" for r in report["cases"]), 10)
        self.assertEqual(report["fixture_sha256"], "7f3e837c4f66cfe882a95b41b8af5f8e6813743689e2856e232895b3fbefe3f7")
        self.assertTrue(report["passed"], report["coverage_failures"])
        self.assertEqual(report["variants"], 92)

    def test_generation_read_only_and_mismatch(self):
        hashes = run(DATA)["corpus_hashes"]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            generation = "a" * 32
            (root / generation).mkdir()
            pointer = root / "current.json"
            manifest = root / generation / "manifest.json"
            pointer.write_text(json.dumps({"generation": generation}))
            manifest.write_text(json.dumps({"generation": generation, "corpus": hashes}))
            before = (pointer.read_bytes(), manifest.read_bytes())
            self.assertEqual(run(DATA, root)["generation"], generation)
            self.assertEqual(before, (pointer.read_bytes(), manifest.read_bytes()))
            manifest.write_text(json.dumps({"generation": generation, "corpus": {}}))
            with self.assertRaises(ValueError):
                run(DATA, root)
