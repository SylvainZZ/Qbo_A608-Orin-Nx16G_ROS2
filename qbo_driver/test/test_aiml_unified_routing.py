"""Contract tests for the experimental dispatcher."""
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.unified_routing_benchmark import run
from qbo_driver.qbo_aiml.technical_benchmark import NOW, sample
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import LOW, PAN_ERR, TILT_ERR, UNKNOWN, BASE_STOP, SENS_OK
from qbo_driver.qbo_aiml.action_knowledge import ActionProposal, SET_COLOR

ROOT = Path(__file__).resolve().parents[1]
KNOWLEDGE = ROOT / "config/knowledge_v2"
DATA = ROOT / "config/data_pairs"
SOURCE = ROOT.parent
if not (SOURCE / "qbo_msgs/msg/Nose.msg").exists():
    SOURCE /= "diag_sources"


class UnifiedRoutingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.router = UnifiedRouter(KNOWLEDGE, DATA, SOURCE)

    def utter(self, q, **kwargs):
        return self.router.route(dict(kind="utterance", text=q), **kwargs)

    def test_inventory(self):
        self.assertEqual(len(self.router.dialog["intents"]), 95)
        self.assertEqual(len(self.router.dialog_exact), 330)
        self.assertEqual(len(self.router.technical["fields"]), 28)
        self.assertEqual(self.router.actions.phrase_count, 105)

    def test_conversation_exact_and_alias(self):
        for q in ("QUI ES-TU ?", "Quel est ton prénom ?", "Parle-moi un peu de toi"):
            d = self.utter(q)
            self.assertEqual((d["family"], d["intent_id"], d["reason"]),
                             ("conversation", "conversation.identity", "matched"))
            self.assertIn("Qbo", d["response"])

    def test_static_answer_repeatable(self):
        self.assertEqual(self.utter("Qui es-tu ?"), self.utter("Qui es-tu ?"))

    def test_read_valid(self):
        d = self.utter("Combien de volts possède ta batterie ?",
                       snapshot={"battery.voltage": sample("battery.voltage", 12.63)}, now_s=NOW)
        self.assertEqual((d["family"], d["reason"], d["details"]["value"], d["details"]["unit"]),
                         ("technical", "matched", 12.63, "V"))
        self.assertIn("12,63", d["response"])

    def test_read_zero_and_false(self):
        for q, fid, value in (("Quelle est ta charge GPU ?", "orin.gpu", 0.0),
                              ("Es-tu branché sur le secteur ?", "battery.external_power", False)):
            d = self.utter(q, snapshot={fid: sample(fid, value)}, now_s=NOW)
            self.assertEqual(d["reason"], "matched")
            self.assertIs(type(d["details"]["value"]), type(value))
            self.assertEqual(d["details"]["value"], value)

    def test_read_missing_has_no_cross_family_fallback(self):
        d = self.utter("Tension actuelle batterie", now_s=NOW)
        self.assertEqual((d["family"], d["reason"]), ("technical", "missing_data"))
        self.assertIsNone(d["details"]["value"])
        self.assertNotIn("volt", d["response"])

    def test_read_stale(self):
        d = self.utter("Tension actuelle batterie", now_s=NOW,
                       snapshot={"battery.voltage": sample("battery.voltage", 12.63, observed_at_s=0)})
        self.assertEqual(d["reason"], "stale_data")
        self.assertIsNone(d["details"]["value"])

    def test_unregistered_nose_state_never_test(self):
        with patch.object(self.router.actions, "resolve", wraps=self.router.actions.resolve) as resolver:
            d = self.utter("Est-ce que ton nez fonctionne correctement ?")
            self.assertEqual((d["family"], d["reason"]), ("technical", "unregistered_field"))
            self.assertIsNone(d["details"])
            resolver.assert_called_once()

    def test_action_blocked(self):
        d = self.utter("Mets ton nez en jaune")
        self.assertEqual(d["details"], ActionProposal(SET_COLOR, "yellow").as_dict())
        self.assertIsNone(d["response"])
        self.assertFalse(d["authorized"])
        self.assertFalse(d["executed"])

    def test_action_test_blocked(self):
        d = self.utter("Teste les LEDs de ton nez")
        self.assertEqual(d["intent_id"], "action.nose.test_leds")
        self.assertEqual(d["reason"], "blocked_pending_qboard2_audit")
        self.assertIsNone(d["response"])

    def test_negation_compound_and_controls(self):
        for q in ("Ne mets pas ton nez en jaune", "Mets ton nez en jaune puis avance",
                  "Qui es-tu\n", '"Mets ton nez en jaune"', "Mets ton nez en jaune\u200b",
                  "Donne la tension batterie puis avance", "Mets ton nez en jaune??"):
            with self.subTest(q=q):
                d = self.utter(q)
                self.assertIsNone(d["family"])
                self.assertIsNone(d["details"])

    def test_free_text_cannot_invoke_diagnostics(self):
        with patch.object(self.router.diagnostics, "synthesize", side_effect=AssertionError("unexpected dispatch")):
            for q in ("Register read failed", "Battery Controller: Low battery",
                      "Pourquoi ton moteur est-il en défaut ?"):
                self.assertEqual(self.utter(q)["reason"], "unrecognized")

    def test_diagnostics_bypass_text_engines(self):
        with patch.object(self.router, "_matches", side_effect=AssertionError("unexpected text routing")):
            batch = [PAN_ERR, TILT_ERR, LOW]
            d = self.router.route(dict(kind="diagnostics", batch=batch))
        self.assertEqual(d["family"], "diagnostic")
        self.assertEqual(d["details"], self.router.diagnostics.synthesize(batch))
        self.assertIn("Mes deux servomoteurs", d["response"])

    def test_partial_diagnostic_not_matched(self):
        d = self.router.route(dict(kind="diagnostics", batch=[UNKNOWN, LOW]))
        self.assertEqual(d["reason"], "partial")
        self.assertEqual(d["details"]["unknown_count"], 1)
        self.assertNotIn("SECRET", d["response"])

    def test_restriction_and_unconfirmed_stop(self):
        d = self.router.route(dict(kind="diagnostics", batch=[SENS_OK, BASE_STOP]))
        self.assertIn("désactivée", d["response"])
        self.assertIn("reste à confirmer", d["response"])

    def test_bad_diagnostic_not_converted_to_utterance(self):
        d = self.router.route(dict(kind="diagnostics", batch="Mets ton nez en jaune"))
        self.assertEqual((d["family"], d["reason"], d["response"]), ("diagnostic", "invalid_batch", None))

    def test_ambiguous_routes_refuse(self):
        with patch.object(self.router.actions, "resolve", return_value=ActionProposal(SET_COLOR, "yellow")):
            d = self.utter("Qui es-tu ?")
        self.assertEqual(d["reason"], "ambiguous_family")
        self.assertIsNone(d["details"])
        self.assertIsNone(d["family"])

    def test_mixed_envelope_and_spoofed_authorization(self):
        for req in ({"kind":"utterance", "text":"Mets ton nez en jaune", "authorized":True},
                    {"kind":"utterance", "text":"Tension actuelle batterie", "snapshot":{}},
                    {"kind":"diagnostics", "batch":[LOW], "text":"Qui es-tu ?"}):
            self.assertEqual(self.router.route(req)["reason"], "invalid_request")

    def test_benchmark(self):
        report = run(SimpleNamespace(knowledge_dir=KNOWLEDGE, data_dir=DATA, source_root=SOURCE))
        self.assertEqual(report["total"], 1574)
        self.assertEqual(report["passed"], report["total"],
                         [r for r in report["cases"] if not r["passed"]][:10])
        self.assertTrue(report["prerequisite_actions_passed"])
        self.assertTrue(report["prerequisite_diagnostics_passed"])
        self.assertEqual(report["groups"]["diagnostic_batch"]["total"], 105)

    def test_heldout_report_is_separate(self):
        report = run(SimpleNamespace(knowledge_dir=KNOWLEDGE, data_dir=DATA, source_root=SOURCE))
        observed = report["heldout_observation"]
        self.assertEqual((observed["total"], observed["positive"]), (36, 20))
        self.assertEqual(observed["negative_routed"], 0)
        self.assertEqual(observed["positive_correct"], 0)
