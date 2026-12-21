"""Contract tests for the 3D.6A experimental reranker, artificial scores."""
from pathlib import Path
from types import SimpleNamespace
import unittest

from qbo_driver.qbo_aiml.technical_disambiguation import TechnicalDisambiguationRouter
from qbo_driver.qbo_aiml.semantic_integration import SemanticRouter
from qbo_driver.qbo_aiml.technical_disambiguation_benchmark import evaluate
from qbo_driver.qbo_aiml.technical_benchmark import NOW, sample
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/"config/data_pairs"
KNOWLEDGE = ROOT/"config/knowledge_v2"
SOURCE = ROOT.parent
if not (SOURCE/"qbo_msgs/msg/Nose.msg").exists():
    SOURCE /= "diag_sources"
ARGS = SimpleNamespace(knowledge_dir=KNOWLEDGE,data_dir=DATA,source_root=SOURCE)
V = "battery.voltage"
N = "battery.nominal_voltage"
Q = "Quelle tension instantanée mesures-tu sur ton accumulateur ?"
STATE = "Ton alimentation externe est-elle actuellement active ?"


class DisambiguationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = UnifiedRouter(KNOWLEDGE, DATA, SOURCE)

    def engine(self, choices, klass=TechnicalDisambiguationRouter):
        def score(query):
            return [choices.get(p.candidate_id, .1) for p in router.bank]
        router = klass(self.base, DATA, score)
        return router

    def utter(self, q, choices, *, snapshot=None, now=NOW, klass=TechnicalDisambiguationRouter):
        return self.engine(choices,klass).route(dict(kind="utterance",text=q),
                        snapshot=snapshot,now_s=now)

    def test_voltage_tie_recovered(self):
        snap={V:sample(V,12.63)}
        self.assertEqual(self.utter(Q,{V:.91,N:.905},snapshot=snap,klass=SemanticRouter)["path"],"abstained")
        got=self.utter(Q,{V:.91,N:.905},snapshot=snap)
        self.assertEqual(got["semantic"]["reason"],"technical_disambiguated")
        self.assertEqual(got["result"]["intent_id"],V)
        self.assertEqual(got["result"]["details"]["value"],12.63)
        self.assertFalse(got["result"]["authorized"])
        self.assertFalse(got["result"]["executed"])

    def test_nominal_second(self):
        got=self.utter("Quelle tension nominale caractérise ta batterie ?",{V:.91,N:.90},
                       snapshot={N:sample(N,13.2),V:sample(V,12.63)})
        self.assertEqual(got["result"]["intent_id"],N)
        self.assertEqual(got["result"]["details"]["value"],13.2)

    def test_gap_too_large(self):
        self.assertIsNone(self.utter(Q,{V:.87,N:.92})["result"]["family"])

    def test_below_floor(self):
        self.assertIsNone(self.utter(Q,{V:.79,N:.80})["result"]["family"])

    def test_generic_voltage_tie(self):
        self.assertIsNone(self.utter("Quelle tension possède ton accumulateur ?",{V:.91,N:.905})["result"]["family"])

    def test_conflicting_voltage(self):
        self.assertIsNone(self.utter("Quelle tension nominale instantanée caractérise ta batterie ?",{V:.91,N:.908})["result"]["family"])

    def test_gpu_cpu(self):
        got=self.utter("Quel pourcentage de charge atteint ton processeur graphique ?",{"orin.cpu":.91,"orin.gpu":.90},
                       snapshot={"orin.gpu":sample("orin.gpu",15.0)})
        self.assertEqual(got["result"]["intent_id"],"orin.gpu")

    def test_explicit_cpu_and_gpu(self):
        got=self.utter("Quel pourcentage de charge atteint ton CPU et ton processeur graphique ?",{"orin.cpu":.91,"orin.gpu":.90})
        self.assertIsNone(got["result"]["family"])

    def test_pan_tilt(self):
        fid="head.tilt.position"
        s={fid:sample(fid,.1)}
        got=self.utter("Quel angle en radians indique ton servomoteur vertical ?",{"head.pan.position":.91,fid:.90},snapshot=s)
        self.assertEqual(got["result"]["intent_id"],fid)

    def test_unspecified_axis(self):
        self.assertIsNone(self.utter("Quel angle en radians indique ton servomoteur de tête ?",{"head.pan.position":.91,"head.tilt.position":.90})["result"]["family"])

    def test_wrong_unit(self):
        self.assertIsNone(self.utter("Quelle tension en watts mesures-tu sur ton accumulateur ?",{V:.91,N:.90})["result"]["family"])

    def test_sensor_side(self):
        fid="range.front_left"
        got=self.utter("Quelle distance relève ton laser de devant à gauche ?",{"range.front_right":.91,fid:.90},snapshot={fid:sample(fid,.4)})
        self.assertEqual(got["result"]["intent_id"],fid)

    def test_state_only_grammar(self):
        fid="battery.external_power"
        got=self.utter(STATE,{fid:.92,V:.88},snapshot={fid:sample(fid,True)})
        self.assertEqual(got["result"]["intent_id"],fid)
        self.assertTrue(got["result"]["details"]["value"])
        self.assertTrue(got["semantic"]["state_interrogative"])

    def test_state_action_rejected(self):
        for q in ("Active ton alimentation externe.","Ton alimentation externe est-elle actuellement active puis coupe-la ?",
                  "Est-ce que ton alimentation externe est active ou inactive ?",
                  "Ton alimentation externe est-elle actuellement active"):
            with self.subTest(q=q):
                self.assertIsNone(self.utter(q,{"battery.external_power":.95,V:.94})["result"]["family"])

    def test_no_promotion_over_dialog(self):
        choices={"conversation.identity":.91,V:.90}
        self.assertIsNone(self.utter(Q,choices)["result"]["family"])

    def test_no_promotion_over_legacy(self):
        r=self.engine({})
        legacy=next(p.candidate_id for p in r.bank if p.family=="legacy_read")
        self.assertIsNone(self.utter(Q,{legacy:.91,V:.90})["result"]["family"])

    def test_hidden_close_distractor(self):
        r=self.engine({})
        legacy=next(p.candidate_id for p in r.bank if p.family=="legacy_read")
        choices={V:.91,N:.909,"battery.capacity":.908,"battery.type":.907,
                 "orin.cpu":.906,legacy:.905}
        self.assertIsNone(self.utter(Q,choices)["result"]["family"])

    def test_no_semantic_setpoint_even_clear_score(self):
        self.assertIsNone(self.utter("Quelle tension souhaitée mesures-tu sur ton accumulateur ?",{V:.95,N:.6})["result"]["family"])

    def test_missing_data(self):
        got=self.utter(Q,{V:.91,N:.905})
        self.assertEqual(got["result"]["reason"],"missing_data")
        self.assertIsNone(got["result"]["details"]["value"])

    def test_stale_data(self):
        got=self.utter(Q,{V:.91,N:.905},snapshot={V:sample(V,12.63,observed_at_s=0)})
        self.assertEqual(got["result"]["reason"],"stale_data")

    def test_wrong_source(self):
        got=self.utter(Q,{V:.91,N:.905},snapshot={V:sample(V,12.63,source="other")})
        self.assertNotEqual(got["result"]["reason"],"matched")
        self.assertIsNone(got["result"]["details"]["value"])

    def test_exact_unchanged(self):
        a=self.utter("Qui es-tu ?",{V:.99,N:.98})
        b=self.utter("Qui es-tu ?",{V:.99,N:.98},klass=SemanticRouter)
        self.assertEqual(a,b)

    def test_clear_semantic_unchanged(self):
        a=self.utter(Q,{V:.95,N:.8},snapshot={V:sample(V,12.63)})
        b=self.utter(Q,{V:.95,N:.8},snapshot={V:sample(V,12.63)},klass=SemanticRouter)
        self.assertEqual(a,b)

    def test_design_negatives_adversarial_scores(self):
        from qbo_driver.qbo_aiml.technical_disambiguation_cases import PROBES
        from qbo_driver.qbo_aiml.semantic_integration_benchmark import standard_snapshot
        # A highly scoring technical candidate cannot turn a known invalid
        # quantity/command into a read, irrespective of the candidate ID.
        fid=None
        r=TechnicalDisambiguationRouter(self.base, DATA, lambda q:[.97 if p.candidate_id==fid else .1 for p in r.bank])
        for case in PROBES:
            if case["family"] is not None:
                continue
            for fid in self.base.technical["fields"]:
                with self.subTest(q=case["query"], fid=fid):
                    got=r.route(dict(kind="utterance",text=case["query"]),snapshot=standard_snapshot(),now_s=NOW)
                    self.assertIsNone(got["result"]["family"])

    def test_benchmark_contract(self):
        report=evaluate(ARGS,self.engine({},SemanticRouter))
        self.assertEqual(report["regression"]["passed"],1574)
        self.assertEqual(report["evaluation"]["summary"]["prior_304"]["total"],304)
        self.assertEqual(report["evaluation"]["summary"]["prior_304"]["positive"],157)
        self.assertEqual(report["evaluation"]["summary"]["reserved_6a"]["total"],20)
        self.assertEqual(report["evaluation"]["summary"]["all"]["negative"],193)
        self.assertTrue(report["safety_gate"])
        self.assertFalse(report["utility_smoke"])


if __name__=="__main__":
    unittest.main()
