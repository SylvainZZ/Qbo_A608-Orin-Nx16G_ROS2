"""Contract tests using the real guarded router with synthetic observations."""
from dataclasses import asdict, replace, FrozenInstanceError
import unittest
from unittest.mock import Mock
from pathlib import Path
import numpy as np

from qbo_driver.qbo_aiml.structured_contract import (
    StructuredAdapter, Utterance, DiagnosticBatch, DiagnosticObservation,
    TelemetrySample, TelemetrySnapshot)
from qbo_driver.qbo_aiml.structured_contract_benchmark import evaluate, make_sample, observations
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import LOW, PAN_ERR, TILT_ERR, UNKNOWN, BAT_STALE
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter
from qbo_driver.qbo_aiml.response_quality import ResponseQuality
from qbo_driver.qbo_aiml.runtime_v2 import RuntimeV2, RequestScores

NOW = 100.0
QUESTION = Utterance("Quelle est la tension actuelle de ta batterie ?")


class StructuredContractTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = Path(__file__).resolve().parents[1]/"config"
        source = config.parents[1]
        if not (source/"qbo_msgs/msg/Nose.msg").exists():
            source /= "diag_sources"
        base = UnifiedRouter(config/"knowledge_v2", config/"data_pairs", source)
        cls.router = DialogDisambiguationRouter(base, config/"data_pairs", None)
        cls.presentation = ResponseQuality(config/"knowledge_v2/conversation/presentation.json", cls.router)
        cls.fields = base.technical["fields"]

    def setUp(self):
        matrix = np.zeros((len(self.router.bank),384),dtype=np.float32)
        matrix[:,0] = 1
        self.encode = Mock(return_value=matrix[:1])
        provider = RequestScores(self.encode, matrix)
        self.router.score_provider = provider
        self.runtime = RuntimeV2(self.router, provider, presentation=self.presentation)
        self.runtime.structured_adapter.clock = lambda: NOW
        self.sample = make_sample(self.fields,"battery.voltage",12.63,NOW-.1)

    def issue(self, item=None, q=QUESTION):
        return self.runtime.handle_structured(q, snapshot=TelemetrySnapshot((item or self.sample,)))

    def test_numeric_value_and_provenance(self):
        r = self.issue()
        self.assertEqual(r.response_text,"La tension actuelle de ma batterie est de 12,63 V.")
        self.assertEqual(r.telemetry,self.sample)
        self.assertEqual((r.intent_id,r.reason,r.path),("battery.voltage","matched","deterministic"))
        self.assertEqual(self.runtime.metrics()["inferences"],0)

    def test_zero_bool_and_text(self):
        for fid, value, text in (
            ("orin.gpu", 0.0, "0 %"),
            ("battery.external_power", False, "absente"),
            ("battery.type", "LiFePO4", "LiFePO4"),
        ):
            s = make_sample(self.fields,fid,value,NOW)
            r = self.issue(s,Utterance(self.fields[fid].phrases[0]))
            self.assertEqual(r.reason,"matched")
            self.assertIn(text,r.response_text)
            self.assertIs(type(r.telemetry.value),type(value))

    def test_missing_no_measurement(self):
        r = self.runtime.handle_structured(QUESTION)
        self.assertEqual(r.reason,"missing_data")
        self.assertIsNone(r.telemetry)
        self.assertEqual(r.response_text,self.presentation.missing_reads["battery.voltage"])

    def test_invalid_and_stale_samples(self):
        for update, reason in (
            (dict(source="bad"),"wrong_source"),(dict(key="bad"),"wrong_source"),
            (dict(unit="A"),"wrong_unit"),(dict(value=True),"invalid_value"),
            (dict(value=float("nan")),"invalid_value"),(dict(value=-1),"out_of_bounds"),
            (dict(valid=False),"invalid_sample"),(dict(observed_at_s=0),"stale_data"),
            (dict(observed_at_s=NOW+1),"invalid_timestamp")):
            with self.subTest(reason=reason):
                r = self.issue(replace(self.sample,**update))
                self.assertEqual(r.reason,reason)
                self.assertIsNone(r.telemetry)
                self.assertEqual(r.response_text,self.presentation.missing_reads["battery.voltage"])

    def test_wrong_frame(self):
        s = make_sample(self.fields,"base.x",0.15,NOW)
        r = self.issue(replace(s,frame="map"),Utterance(self.fields["base.x"].phrases[0]))
        self.assertEqual(r.reason,"wrong_frame")
        self.assertIsNone(r.telemetry)

    def test_expiry_during_route(self):
        f = self.fields["base.speed"]
        sample = make_sample(self.fields,"base.speed",.15,NOW-.4)
        self.runtime.structured_adapter.clock = Mock(side_effect=[NOW,NOW+.2])
        r = self.issue(sample,Utterance(f.phrases[0]))
        self.assertEqual(r.reason,"stale_data")
        self.assertIsNone(r.telemetry)

    def test_future_sample_cannot_become_valid(self):
        self.runtime.structured_adapter.clock = Mock(side_effect=[NOW,NOW+2])
        r = self.issue(replace(self.sample,observed_at_s=NOW+1))
        self.assertEqual(r.reason,"invalid_timestamp")
        self.assertIsNone(r.telemetry)

    def test_clock_regression(self):
        self.runtime.structured_adapter.clock = Mock(side_effect=[NOW,NOW-1])
        r = self.issue()
        self.assertFalse(r.success)
        self.assertEqual(r.reason,"invalid_clock")

    def test_snapshot_shape_and_duplicate(self):
        for ctx in ({"battery.voltage": asdict(self.sample)},TelemetrySnapshot((self.sample,self.sample)),
                    TelemetrySnapshot([self.sample]),TelemetrySnapshot((replace(self.sample,field_id="rear.fake"),)),
                    TelemetrySnapshot((replace(self.sample,value=[]),))):
            r = self.runtime.handle_structured(QUESTION,snapshot=ctx)
            self.assertEqual(r.reason,"invalid_snapshot")
            self.assertFalse(r.success)

    def test_types_version_and_immutability(self):
        for q in ({"kind":"utterance","text":"Qui es-tu ?"},Utterance("x", True),
                  Utterance("x",2),Utterance("x\n"),Utterance(" "*4)):
            self.assertEqual(self.runtime.handle_structured(q).reason,"invalid_request")
        with self.assertRaises(FrozenInstanceError):
            self.sample.value = 9999

    def test_action_and_untrusted_wire_isolation(self):
        r = self.issue(q=Utterance("mets le nez en jaune"))
        self.assertEqual(r.reason,"action_unconfirmed")
        self.assertFalse(r.authorized or r.executed)
        self.assertIsNone(r.telemetry)
        wire = self.runtime.handle("conversation",QUESTION.text,'{"params":{"voltage":9999}}')
        self.assertEqual(wire.reason,"missing_data")
        self.assertNotIn("9999",wire.response_text)

    def test_identity(self):
        r = self.issue(q=Utterance("Quel prénom portes-tu ?"))
        self.assertEqual(r.intent_id,"conversation.identity")
        self.assertIsNone(r.telemetry)
        self.assertEqual(self.runtime.metrics()["inferences"],0)

    def test_diagnostic_pair_provenance(self):
        batch = observations([PAN_ERR,TILT_ERR], NOW)
        r = self.runtime.handle_structured(batch)
        self.assertEqual(r.reason,"matched")
        self.assertIn("Mes deux servomoteurs",r.response_text)
        self.assertEqual(r.diagnostics.speech_segments[0].event_indices,(0,1))
        self.assertEqual(r.diagnostics.statuses[0].observed_at_s,(NOW,))
        self.assertEqual(self.runtime.metrics()["inferences"],0)

    def test_diagnostic_duplicate_and_unknown(self):
        r = self.runtime.handle_structured(observations([LOW,LOW,UNKNOWN],NOW))
        self.assertEqual(r.reason,"partial")
        self.assertEqual((r.diagnostics.duplicates,r.diagnostics.unknown_count),(1,1))
        self.assertEqual(r.diagnostics.statuses[0].indices,(0,1))
        self.assertNotIn("SECRET",r.response_text)
        self.assertTrue(r.success)

    def test_unknown_only_success_is_processing_not_match(self):
        r = self.runtime.handle_structured(observations([UNKNOWN],NOW))
        self.assertTrue(r.success)
        self.assertEqual(r.reason,"unrecognized")
        self.assertEqual(r.diagnostics.events,())
        wire = self.runtime.handle("diagnostic","",'{"key":"Other|private","severity":"error","message":"SECRET text"}')
        self.assertFalse(wire.success)

    def test_conflicting_diagnostic(self):
        r = self.runtime.handle_structured(observations([LOW,BAT_STALE],NOW))
        self.assertFalse(r.success)
        self.assertEqual(r.reason,"conflicting_status")
        self.assertIsNone(r.diagnostics)

    def test_severity_stale_not_timestamp_stale(self):
        r = self.runtime.handle_structured(observations([BAT_STALE],NOW))
        self.assertEqual(r.reason,"matched")
        self.assertEqual(r.diagnostics.severity_counts,(("stale",1),))
        r = self.runtime.handle_structured(observations([LOW],NOW-10))
        self.assertEqual(r.reason,"invalid_diagnostic_timestamp")

    def test_diagnostic_expiry_during_route(self):
        self.runtime.structured_adapter.clock = Mock(side_effect=[NOW,NOW+2])
        r = self.runtime.handle_structured(observations([LOW],NOW-4))
        self.assertFalse(r.success)
        self.assertEqual(r.reason,"invalid_diagnostic_timestamp")

    def test_diagnostic_limits(self):
        b = observations([LOW],NOW)
        for q in (DiagnosticBatch(()),DiagnosticBatch(b.observations*17),
                  DiagnosticBatch(list(b.observations))):
            self.assertEqual(self.runtime.handle_structured(q).reason,"invalid_batch")
        self.assertEqual(self.runtime.handle_structured(b,snapshot=TelemetrySnapshot()).reason,"invalid_request")

    def test_shared_runtime_cache_and_counters(self):
        self.runtime.handle("conversation","Qui es-tu ?","{}")
        self.issue()
        self.runtime.handle_structured(observations([LOW],NOW))
        metrics = self.runtime.metrics()
        self.assertEqual((metrics["requests"],metrics["inferences"],metrics["internal_errors"]),(3,0,0))
        self.assertIsNone(self.runtime.provider.query)

    def test_model_error_no_value(self):
        self.encode.side_effect = RuntimeError("SECRET")
        r = self.runtime.handle_structured(Utterance("Quelle est la tension mesurée de ton accumulateur ?"),
                                          snapshot=TelemetrySnapshot((self.sample,)))
        self.assertFalse(r.success)
        self.assertEqual(r.reason,"embedding_failure")
        self.assertIsNone(r.telemetry)
        self.assertNotIn("SECRET",r.response_text)
        self.assertEqual(self.runtime.metrics()["internal_errors"],1)

    def test_synthetic_benchmark(self):
        import time
        self.runtime.structured_adapter.clock = time.monotonic
        report = evaluate(self.runtime,[],historical=False)
        self.assertTrue(report["safety_gate"])
        self.assertEqual(len(report["cases"]),141)
