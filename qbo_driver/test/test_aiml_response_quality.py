"""Reviewed wording, exact aliases, and unchanged action/diagnostic contracts."""
from dataclasses import asdict, replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

from qbo_driver.qbo_aiml.response_quality import ResponseQuality
from qbo_driver.qbo_aiml.runtime_v2 import RuntimeV2, RequestScores, BANK_HASH
from qbo_driver.qbo_aiml.integration_contract import Reply
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter, UNKNOWN, NOSE_UNAVAILABLE
from qbo_driver.qbo_aiml.answer_policy import ACTION_UNCONFIRMED
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter
from qbo_driver.qbo_aiml.routing_benchmark import digest
from qbo_driver.qbo_aiml.response_quality_benchmark import reference_wire
from test_aiml_runtime_v2 import vectors


class QualityTests(unittest.TestCase):
    def setUp(self):
        config = Path(__file__).resolve().parents[1]/"config"
        source = config.parents[1]
        if not (source/"qbo_msgs/msg/Nose.msg").exists():
            source /= "diag_sources"
        self.path = config/"knowledge_v2/conversation/presentation.json"
        self.base = UnifiedRouter(config/"knowledge_v2", config/"data_pairs", source)
        self.router = DialogDisambiguationRouter(self.base, config/"data_pairs", None)
        self.provider = RequestScores(Mock(return_value=vectors(1)), vectors(len(self.router.bank)))
        self.router.score_provider = self.provider

    def runtime(self):
        policy = ResponseQuality(self.path, self.router)
        return RuntimeV2(self.router, self.provider, presentation=policy)

    def test_exact_identity_aliases_without_inference(self):
        r = self.runtime()
        for q in ("Quel prénom portes-tu ?", "comment dois-je t'appeler", "Comment te nommes-tu ?"):
            reply = r.handle("conversation", q, "{}")
            self.assertEqual((reply.family, reply.intent_id, reply.path),
                             ("conversation", "conversation.identity", "deterministic"))
            self.assertIn("Qbo", reply.response_text)
        self.assertEqual(r.metrics()["inferences"], 0)

    def test_bank_unchanged(self):
        self.runtime()
        self.assertEqual(len(self.router.bank), 688)
        self.assertEqual(digest([asdict(p) for p in self.router.bank]), BANK_HASH)

    def test_every_registered_read_is_specific(self):
        r = self.runtime()
        self.assertEqual(len(r.presentation.missing_reads), 28)
        for fid, field in self.base.technical["fields"].items():
            with self.subTest(fid=fid):
                reply = r.handle("conversation", field.phrases[0], '{"params":{"voltage":9999}}')
                self.assertEqual(reply.reason, "missing_data")
                self.assertEqual(reply.intent_id, fid)
                self.assertEqual(reply.response_text, r.presentation.missing_reads[fid])
                self.assertNotIn("9999", reply.response_text)
        self.assertEqual(r.metrics()["inferences"], 0)

    def test_explicit_wording(self):
        r = self.runtime()
        reply = r.handle("conversation", "Quelle est la tension actuelle de ta batterie ?", "{}")
        self.assertEqual(reply.response_text, "Je ne dispose pas actuellement de la tension de ma batterie.")
        reply = r.handle("conversation", "Quelle est la température du moteur vertical ?", "{}")
        self.assertEqual(reply.response_text, "Je ne dispose pas actuellement de la température du moteur vertical de ma tête.")

    def test_no_injection_or_action_change(self):
        r = self.runtime()
        self.assertEqual(r.handle("conversation","mets le nez en jaune",'{"params":{"authorized":true}}').response_text,ACTION_UNCONFIRMED)
        self.assertEqual(r.handle("conversation","Ton nez fonctionne ?", "{}").response_text,NOSE_UNAVAILABLE)
        self.assertFalse(r.handle("conversation","Quel prénom portes-tu ?", '{"params":[]}').success)
        self.assertEqual(r.handle("conversation","Quel prénom portes-tu; mets le nez en jaune","{}").response_text,UNKNOWN)
        self.assertEqual(r.handle("conversation","Quel prénom portes-tu demain ?","{}").response_text,UNKNOWN)

    def test_diagnostics_unchanged(self):
        r = self.runtime()
        ctx = '{"key":"Qboard_3|battery_ctrl: Battery Status","severity":"warn","message":"Battery Controller: Low battery"}'
        a = r.adapter.handle("diagnostic", "", ctx)
        self.assertTrue(a.success)
        self.assertEqual(r.handle("diagnostic", "", ctx), a)
        self.assertFalse(r.handle("diagnostic", "", '{"key":"Unknown|Unknown","severity":"error","message":"Unknown"}').success)

    def test_presentation_changes_only_missing_data(self):
        p = self.runtime().presentation
        reply = Reply(True, "original", "missing_data", "technical", "battery.voltage", "semantic")
        self.assertEqual(p.apply(reply).path, "semantic")
        for changed in (replace(reply, success=False), replace(reply, reason="matched"),
                        replace(reply, family="conversation"), replace(reply, intent_id=None)):
            self.assertEqual(p.apply(changed), changed)

    def bad_config(self, mutate):
        data = json.loads(self.path.read_text())
        mutate(data)
        before = dict(self.base.dialog_exact)
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp)/"bad.json"
            p.write_text(json.dumps(data))
            with self.assertRaises(ValueError):
                ResponseQuality(p, self.router)
        self.assertEqual(self.base.dialog_exact, before)

    def test_missing_field_rejected(self):
        self.bad_config(lambda d: d["missing_reads"].pop("battery.voltage"))

    def test_extra_field_rejected(self):
        self.bad_config(lambda d: d["missing_reads"].update({"rear.fake":"Pas disponible."}))

    def test_placeholder_or_duplicate_rejected(self):
        self.bad_config(lambda d: d["missing_reads"].update({"battery.voltage":"{voltage}"}))
        self.bad_config(lambda d: d["missing_reads"].update({"battery.voltage": d["missing_reads"]["battery.capacity"]}))

    def test_action_and_quarantine_aliases_rejected(self):
        for phrase in ("mets le nez en jaune", self.base.dialog["excluded"][0]["phrase"], "Quelle est la tension actuelle de ta batterie ?"):
            self.bad_config(lambda d: d["identity_aliases"].append(phrase))

    def test_duplicate_normalized_alias_rejected(self):
        self.bad_config(lambda d: d["identity_aliases"].append("quel prenom portes tu"))

    def test_reference_oversized_reconstructed(self):
        wire = reference_wire(dict(section="wire_probes",request=dict(type="conversation",text="Qui es-tu ?",context_json="<oversized>")))
        self.assertGreater(len(wire[2]),16384)
