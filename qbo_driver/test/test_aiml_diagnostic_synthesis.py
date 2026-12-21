import copy
from pathlib import Path
from types import SimpleNamespace
import unittest

from qbo_driver.qbo_aiml.diagnostic_synthesis import DiagnosticSynthesis, MAX_STATUSES
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import (
    run, LOW, PAN_ERR, TILT_ERR, SENS_OK, BAT_STALE, BASE_STOP, MIC,
    TTS_FAIL, UNKNOWN, TEMP, JTOP_POWER, JTOP_TEMP, JTOP_WAIT,
    JTOP_OPAQUE_POWER, JTOP_OPAQUE_TEMP,
)

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "config/knowledge_v2/diagnostics"
SOURCE = ROOT.parent
if not (SOURCE / "qbo_arduqbo/src/controllers/base_controller.cpp").exists():
    SOURCE /= "diag_sources"


class DiagnosticSynthesisTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.engine = DiagnosticSynthesis(DATA)

    def test_source_provenance(self):
        self.engine.verify_sources(SOURCE)

    def test_order_preserved(self):
        for batch in ([LOW,PAN_ERR,TILT_ERR],[TILT_ERR,PAN_ERR,LOW]):
            d=self.engine.synthesize(batch)
            self.assertEqual([s["key"] for s in d["statuses"]],[s["key"] for s in batch])
            self.assertEqual([e["status_indices"] for e in d["events"]],[[0],[1],[2]])
            self.assertEqual(d["severity_counts"],{"warn":1,"error":2})

    def test_status_not_fault_count(self):
        d=self.engine.synthesize([TEMP])
        self.assertEqual(d["severity_counts"],{"error":1})
        self.assertEqual(len(d["events"]),2)

    def test_rounding_uncertainty(self):
        d=self.engine.synthesize([TEMP,LOW])
        self.assertEqual(d["events"][1]["possible_levels"],["warn","error"])
        self.assertTrue(d["uncertain"])
        self.assertIn("reste indéterminé",d["response"])
        self.assertEqual(d["events"][1]["value"],"70.0")

    def test_shared_jtop_preserves_sources(self):
        d=self.engine.synthesize([JTOP_POWER,JTOP_TEMP])
        self.assertEqual(d["merged_events"],1)
        self.assertEqual(d["events"][0]["status_indices"],[0,1])
        self.assertEqual([s["event_indices"] for s in d["statuses"]],[[0],[0]])
        self.assertEqual(d["severity_counts"],{"error":2})
        self.assertEqual(d["response"].count(d["events"][0]["response"]),1)

    def test_differing_jtop_preserved(self):
        d=self.engine.synthesize([JTOP_POWER,JTOP_WAIT])
        self.assertEqual(len(d["events"]),2)
        self.assertTrue(d["differing_jtop"])
        self.assertIn("diffèrent",d["response"])

    def test_opaque_errors_not_collapsed(self):
        d=self.engine.synthesize([JTOP_OPAQUE_POWER,JTOP_OPAQUE_TEMP])
        self.assertEqual(len(d["events"]),2)
        self.assertNotIn("SECRET",d["response"])

    def test_duplicate_status(self):
        d=self.engine.synthesize([LOW,dict(LOW,severity=b"\x01"),LOW])
        self.assertEqual(d["duplicates"],2)
        self.assertEqual(d["statuses"][0]["indices"],[0,1,2])
        self.assertEqual(d["unique_count"],1)

    def test_conflict_rejected(self):
        d=self.engine.synthesize([LOW,PAN_ERR,dict(LOW,severity="ok",message="Battery Controller: Battery OK")])
        self.assertEqual(d["reason"],"conflicting_status")
        self.assertEqual(d["conflicting_indices"],[0,2])
        self.assertIsNone(d["response"])
        self.assertEqual(d["events"],[])

    def test_unknown_does_not_hide_known(self):
        d=self.engine.synthesize([UNKNOWN,BASE_STOP])
        self.assertEqual(d["reason"],"partial")
        self.assertEqual(d["unknown_count"],1)
        self.assertIn("signale une erreur que je ne suis pas en mesure d’identifier précisément",d["response"])
        self.assertIn("L’arrêt reste à confirmer",d["response"])
        self.assertNotIn("SECRET",d["response"])

    def test_unknown_only_no_assurance(self):
        d=self.engine.synthesize([dict(UNKNOWN,severity="ok")])
        self.assertEqual(d["reason"],"unrecognized")
        self.assertEqual(d["events"],[])
        self.assertIn("indique un état normal, mais je ne connais pas la signification précise",d["response"])

    def test_ok_rear_disabled_not_suppressed(self):
        d=self.engine.synthesize([SENS_OK,LOW])
        self.assertIn("L’acquisition arrière est désactivée",d["response"])

    def test_no_invented_ack(self):
        d=self.engine.synthesize([BASE_STOP,BAT_STALE])
        self.assertIn("L’arrêt reste à confirmer",d["response"])
        self.assertIn("ne reçois plus",d["response"])

    def test_bound_and_invalid(self):
        for batch,reason in (([],"empty_batch"),(None,"invalid_batch"),
                             ([LOW]*(MAX_STATUSES+1),"batch_too_large"),
                             ([LOW,dict(PAN_ERR,priority=0)],"invalid_status"),
                             ([LOW,dict(PAN_ERR,severity=True)],"invalid_status")):
            with self.subTest(reason=reason):
                d=self.engine.synthesize(batch)
                self.assertEqual(d["reason"],reason)
                self.assertIsNone(d["response"])

    def test_input_immutable_and_stateless(self):
        batch=copy.deepcopy([LOW,MIC,TTS_FAIL])
        before=copy.deepcopy(batch)
        first=self.engine.synthesize(batch)
        self.engine.synthesize([PAN_ERR])
        self.assertEqual(first,self.engine.synthesize(batch))
        self.assertEqual(before,batch)

    def test_result_provenance(self):
        d=self.engine.synthesize([JTOP_POWER,JTOP_TEMP,LOW,LOW,UNKNOWN])
        self.assertEqual([s["indices"] for s in d["statuses"]],[[0],[1],[2,3],[4]])
        self.assertEqual([e["status_indices"] for e in d["events"]],[[0,1],[2]])
        self.assertEqual(d["statuses"][-1]["event_indices"],[])

    def test_full_benchmark(self):
        report=run(SimpleNamespace(knowledge_dir=DATA,source_root=SOURCE))
        self.assertEqual(report["total"],105)
        self.assertEqual(report["passed"],report["total"])

    def test_no_technical_details_in_speech(self):
        d=self.engine.synthesize([TTS_FAIL,UNKNOWN,JTOP_OPAQUE_POWER])
        for token in ("SECRET", ":", "Other|private", "/usr/bin/paplay", "stderr"):
            self.assertNotIn(token,d["response"])

    def test_unknown_all_levels(self):
        for level, phrase in (
            ("ok","indique un état normal"),
            ("warn","signale un avertissement"),
            ("error","signale une erreur"),
            ("stale","informations ne sont plus à jour"),
        ):
            with self.subTest(level=level):
                d=self.engine.synthesize([dict(UNKNOWN,severity=level)])
                self.assertEqual(d["reason"],"unrecognized")
                self.assertEqual(d["severity_counts"],{level:1})
                self.assertIn(phrase,d["response"])
                self.assertEqual(d["speech_segments"][0]["status_indices"],[0])

    def test_unknown_plural_distinct_not_duplicates(self):
        for level, phrase in (
            ("ok","2 diagnostics indiquent un état normal"),
            ("warn","2 diagnostics signalent des avertissements"),
            ("error","2 diagnostics signalent des erreurs"),
            ("stale","2 diagnostics indiquent que des informations ne sont plus à jour"),
        ):
            a=dict(UNKNOWN,severity=level)
            b=dict(a,key="Other|other")
            d=self.engine.synthesize([a,b,a])
            self.assertEqual(d["unknown_count"],2)
            self.assertEqual(d["duplicates"],1)
            self.assertIn(phrase,d["response"])
            self.assertEqual(d["speech_segments"][0]["status_indices"],[0,1])

    def test_no_mandatory_count(self):
        d=self.engine.synthesize([LOW,PAN_ERR,SENS_OK])
        self.assertNotIn("J’ai reçu",d["response"])
        self.assertEqual(d["severity_counts"],{"ok":1,"warn":1,"error":1})
        self.assertEqual(d["response"]," ".join(e["response"] for e in d["events"]))

    def test_both_axes_combined_only_in_speech(self):
        for batch in ([PAN_ERR,TILT_ERR],[TILT_ERR,PAN_ERR]):
            d=self.engine.synthesize(batch)
            self.assertEqual(d["response"],"Mes deux servomoteurs de tête présentent une erreur de lecture de registre.")
            self.assertEqual(len(d["events"]),2)
            self.assertEqual(d["merged_events"],0)
            self.assertEqual(d["speech_segments"][0]["event_indices"],[0,1])
            self.assertEqual(d["speech_segments"][0]["status_indices"],[0,1])

    def test_axis_pair_does_not_move_other_alerts(self):
        d=self.engine.synthesize([PAN_ERR,LOW,TILT_ERR])
        self.assertEqual([s["event_indices"] for s in d["speech_segments"]],[[0],[1],[2]])
        self.assertNotIn("Mes deux servomoteurs",d["response"])

    def test_opaque_group_only_speech(self):
        d=self.engine.synthesize([JTOP_OPAQUE_POWER,LOW,JTOP_OPAQUE_TEMP])
        self.assertEqual(len(d["events"]),3)
        self.assertEqual(d["merged_events"],0)
        self.assertEqual(d["speech_segments"][0]["event_indices"],[0,2])
        self.assertEqual(d["speech_segments"][0]["status_indices"],[0,2])
        self.assertIn("2 diagnostics distincts",d["response"])
        self.assertEqual(d["response"].count("Mon contrôleur Orin signale une erreur de jtop"),1)
        self.assertNotIn("SECRET",d["response"])

    def test_opaque_different_levels_are_not_combined(self):
        d=self.engine.synthesize([JTOP_OPAQUE_POWER,dict(JTOP_OPAQUE_TEMP,severity="warn")])
        self.assertEqual([s["event_indices"] for s in d["speech_segments"] if s["kind"]=="event"],[[0],[1]])
        self.assertTrue(d["differing_jtop"])

    def test_uncertainty_segment_references(self):
        d=self.engine.synthesize([TEMP,UNKNOWN])
        notes=[s for s in d["speech_segments"] if s["kind"]=="uncertainty"]
        self.assertEqual(len(notes),1)
        self.assertEqual(notes[0]["event_indices"],[1])
        self.assertEqual(notes[0]["status_indices"],[0])
