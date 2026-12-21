import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from qbo_driver.qbo_aiml.dynamic_diagnostics import DynamicDiagnostics
from qbo_driver.qbo_aiml.dynamic_diagnostics_benchmark import cases, run, ORIN, LISTEN, TTS

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "config/knowledge_v2/diagnostics"
SOURCE = ROOT.parent
if not (SOURCE / "qbo_arduqbo/src/controllers/base_controller.cpp").exists():
    SOURCE = SOURCE / "diag_sources"
CORPUS = ROOT / "config/data_pairs"
if not CORPUS.exists():
    CORPUS = ROOT.parent / "corpus"


class DynamicDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.r = DynamicDiagnostics(DATA)

    def test_source_provenance(self):
        self.r.verify_sources(SOURCE)

    def test_threshold_rounding(self):
        for level in ("warn", "error"):
            d = self.r.resolve(ORIN+"Power",level,"High power: 60.0")
            self.assertEqual(d.events[0].possible_levels,(level,))
        self.assertIsNone(self.r.resolve(ORIN+"Power","error","High power: 59.9").response)

    def test_yaml_not_code_default(self):
        self.assertIsNone(self.r.resolve(ORIN+"Temp","warn","High CPU temperature: 62.0").response)

    def test_numeric_type_and_unit(self):
        e = self.r.resolve(ORIN+"Temp",b"\x02","High CPU temperature: 85.2").events[0]
        self.assertEqual((e.value,e.unit),("85.2","°C"))
        self.assertIn("85,2",e.response)
        self.assertNotIn(":",e.response)

    def test_aggregate_max(self):
        msg="High CPU temperature: 85.2; High GPU temperature: 66.0"
        d=self.r.resolve(ORIN+"Temp",2,msg)
        self.assertEqual([x.possible_levels for x in d.events],[("error",),("warn",)])
        self.assertIsNone(self.r.resolve(ORIN+"Temp",1,msg).response)

    def test_preserve_uncertainty_at_boundary(self):
        d=self.r.resolve(ORIN+"Temp",2,"High CPU temperature: 85.2; High GPU temperature: 70.0")
        self.assertEqual(d.events[1].possible_levels,("warn","error"))

    def test_no_partial_results(self):
        d=self.r.resolve(ORIN+"Power",2,"High power: 65.0; unknown")
        self.assertEqual(d.events,())
        self.assertIsNone(d.response)

    def test_duplicate_slot(self):
        d=self.r.resolve(ORIN+"Temp",2,"CPU temperature unavailable; High CPU temperature: 85.0")
        self.assertEqual(d.reason,"invalid_composite")

    def test_jtop_no_snapshot(self):
        d=self.r.resolve(ORIN+"Fan/RAM/CPU",2,"Jtop data expired; High GPU: 98.0")
        self.assertEqual(d.reason,"invalid_composite")

    def test_opaque_jtop_ambiguous(self):
        d=self.r.resolve(ORIN+"System",2,"Jtop: private; System data incomplete")
        self.assertEqual(d.reason,"ambiguous_composite")

    def test_listen_opaque_not_spoken(self):
        d=self.r.resolve(LISTEN,2,"Whisper error: private; High CPU: 99.0")
        self.assertEqual(len(d.events),1)
        self.assertNotIn("private",d.response)
        self.assertNotIn("99",d.response)

    def test_tts_error_and_warning(self):
        for level in (1,2):
            d=self.r.resolve(TTS,level,"Pulse sink unavailable: private_device")
            self.assertEqual(d.events[0].intent_id,"diagnostic.tts.sink")
            self.assertNotIn("private_device",d.response)

    def test_tts_exit_nonzero(self):
        for msg in ("paplay exit 0: error","/usr/bin/other exit 1: error"):
            self.assertIsNone(self.r.resolve(TTS,2,msg).response)
        self.assertEqual(self.r.resolve(TTS,2,"/usr/bin/paplay exit -9: ").events[0].intent_id,"diagnostic.tts.paplay_exit")

    def test_wrong_input(self):
        for msg in (None,42,[],"Whisper error: x\nsecret","Whisper error: "+"x"*2100):
            self.assertEqual(self.r.resolve(LISTEN,2,msg).reason,"invalid_input")

    def test_static_contract(self):
        d=self.r.resolve("Qboard_3|battery_ctrl: Battery Status",1,"Battery Controller: Low battery")
        self.assertEqual(d.reason,"matched_static")
        self.assertEqual(d.events[0].intent_id,"diagnostic.battery.low")

    def test_static_reject_preserved(self):
        self.assertIsNone(self.r.resolve("qbo_dynamixel|qbo_dynamixel: head_pan_joint",1,"High power consumption").response)

    def mutate(self,fn,verify=False):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)
            (folder/"intents.json").write_bytes((DATA/"intents.json").read_bytes())
            doc=json.loads((DATA/"dynamic.json").read_text())
            fn(doc)
            (folder/"dynamic.json").write_text(json.dumps(doc))
            with self.assertRaises(ValueError):
                r=DynamicDiagnostics(folder)
                if verify:r.verify_sources(SOURCE)

    def test_duplicate_pattern(self):
        self.mutate(lambda d:d["routes"][0]["rules"].append(d["routes"][0]["rules"][0]))

    def test_injected_template(self):
        self.mutate(lambda d:d["routes"][0]["rules"][0].update(response="{secret}"))

    def test_profile_drift(self):
        self.mutate(lambda d:d["threshold_profile"].update(temp=[60,70]),verify=True)

    def test_evidence_drift(self):
        self.mutate(lambda d:d["routes"][0]["rules"][0]["evidence"][0].update(literal="not in source"),verify=True)

    def test_full_benchmark(self):
        report=run(SimpleNamespace(knowledge_dir=DATA,data_dir=CORPUS,source_root=SOURCE))
        self.assertEqual(report["passed"],report["total"])
        self.assertEqual(report["static_passed"],707)
        self.assertEqual(report["regression_passed"],630)
        self.assertGreaterEqual(report["total"],329)


if __name__=="__main__":
    unittest.main()
