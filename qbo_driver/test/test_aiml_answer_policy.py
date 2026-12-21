"""Regression of the response policy against the actual Qbo QA corpus."""
import unittest
from pathlib import Path
from qbo_driver.qbo_aiml.answer_policy import (
    DEFAULT_THRESHOLDS, select_conversation, select_diagnostic, render_answer,
    missing_data_answer, query_text, normalize, entry_identity,
)
from qbo_driver.qbo_aiml.index_store import read_corpus

FIRST = lambda values: values[0]


class PolicyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, pairs = read_corpus(Path(__file__).resolve().parents[1] / "config/data_pairs")
        cls.candidates = [{"item": p["entry"], "score": .94} for p in pairs]

    def select(self, text):
        return select_conversation(self.candidates, text, DEFAULT_THRESHOLDS)

    def test_identity_and_introduction(self):
        for text in ("Qui es-tu ?", "Parle-moi un peu de toi"):
            d = self.select(text)
            self.assertEqual(d.reason, "matched")
            self.assertIn("Qbo", render_answer(d.item, {}, FIRST))

    def test_unrelated_question_abstains_even_at_high_score(self):
        self.assertIsNone(self.select("Quelle est la capitale du Japon ?").item)

    def test_action_not_confirmed(self):
        for c in self.candidates:
            item = c["item"]
            if item["meta"]["intent_kind"] in ("set", "test"):
                for q in item["question_variants"]:
                    self.assertIsNone(self.select(q).item, q)

    def test_voltage_parameters(self):
        d = self.select("Quelle est la tension actuelle de la batterie ?")
        self.assertEqual(d.reason, "matched")
        for value in (None, float("nan"), float("inf"), True, "N/A", "12V", "{voltage}", []):
            self.assertIsNone(render_answer(d.item, {"voltage": value}, FIRST))
        self.assertIsNone(render_answer(d.item, {}, FIRST))
        self.assertIn("tension", missing_data_answer(d.item))
        self.assertIn("12.63", render_answer(d.item, {"voltage":12.63}, FIRST))

    def test_separate_axes_and_battery(self):
        cases = [
            ("Qboard_3|Battery Controller", "warn", "Battery Controller: Low battery", "battery"),
            ("qbo_dynamixel|head_pan_joint", "error", "Register read failed", "head_pan_joint"),
            ("qbo_dynamixel|head_tilt_joint", "error", "Register read failed", "head_tilt_joint"),
        ]
        for key, severity, msg, domain in cases:
            d = select_diagnostic(self.candidates, key, severity, msg, .88)
            self.assertEqual(d.item["meta"]["domain"], domain, key)
            self.assertIsNotNone(render_answer(d.item, {}, FIRST))

    def test_unknown_diagnostic_does_not_invent_alarm(self):
        for key, severity, msg in [
            ("other|head_pan_joint","error","Register read failed"),
            ("qbo_dynamixel|head_joint","error","Register read failed"),
            ("qbo_dynamixel|head_pan_joint","warn","Register read failed"),
            ("qbo_dynamixel|head_pan_joint","error","Register write failed"),
            ("Qboard_3|LCD","warn","Battery Controller: Low battery"),
        ]:
            self.assertIsNone(select_diagnostic(self.candidates,key,severity,msg,.88).item)

    def test_threshold_applies_to_non_exact_queries_and_diagnostics(self):
        low = [{"item": c["item"], "score": .2} for c in self.candidates]
        self.assertIsNone(select_conversation(low, "Quelle est la tension actuelle de la batterie ?", DEFAULT_THRESHOLDS).item)
        self.assertIsNone(select_diagnostic(low,"qbo_dynamixel|head_pan_joint","error","Register read failed",.88).item)

    def test_no_false_live_status(self):
        self.assertIsNone(self.select("le nez est operationnel").item)

    def test_margin_and_distinct_candidates(self):
        def item(q, ans):
            return {"question_variants":[q],"answer":ans,"meta":{"intent_kind":"conversation","domain":"dialog"}}
        a, b = item("chat joue dehors", "a"), item("chat joue dedans", "b")
        c = [{"item": a,"score":.90},{"item":a,"score":.89},{"item":b,"score":.89}]
        self.assertEqual(select_conversation(c,"chat joue jardin",DEFAULT_THRESHOLDS).reason,"ambiguous")
        self.assertEqual(select_conversation(c[:2],"chat joue jardin",DEFAULT_THRESHOLDS).item,a)

    def test_negated_paraphrase_not_affirmed(self):
        a = {"question_variants":["chat joue dehors"],"answer":"a","meta":{"intent_kind":"conversation"}}
        self.assertIsNone(select_conversation([{"item":a,"score":.99}],"chat joue pas dehors",DEFAULT_THRESHOLDS).item)

    def test_render_multiple_templates(self):
        item = {"answer":["{x} et {y}","{x}"]}
        self.assertEqual(render_answer(item,{"x":3},FIRST),"3")
        self.assertIsNone(render_answer({"answer":"{unknown-field}"},{},FIRST))


if __name__ == "__main__":
    unittest.main()
