"""Contract tests with artificial scores for the scoped dialogue reranker."""
from pathlib import Path
from types import SimpleNamespace
import unittest

from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter, scoped_ids
from qbo_driver.qbo_aiml.dialog_disambiguation_benchmark import evaluate
from qbo_driver.qbo_aiml.dialog_disambiguation_cases import PROBES
from qbo_driver.qbo_aiml.semantic_integration import SemanticRouter
from qbo_driver.qbo_aiml.semantic_integration_benchmark import standard_snapshot
from qbo_driver.qbo_aiml.technical_disambiguation import TechnicalDisambiguationRouter
from qbo_driver.qbo_aiml.technical_benchmark import NOW
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import LOW

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/"config/data_pairs"
KNOWLEDGE=ROOT/"config/knowledge_v2"
SOURCE=ROOT.parent
if not (SOURCE/"qbo_msgs/msg/Nose.msg").exists(): SOURCE/="diag_sources"
ARGS=SimpleNamespace(knowledge_dir=KNOWLEDGE,data_dir=DATA,source_root=SOURCE)
LEARN="conversation.learning"
ASK="conversation.questions"
Q="Est-ce que tu prends plaisir à apprendre des choses nouvelles ?"


class DialogDisambiguationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base=UnifiedRouter(KNOWLEDGE,DATA,SOURCE)

    def engine(self,scores,klass=DialogDisambiguationRouter):
        def score(q): return [scores.get(p.candidate_id,.1) for p in router.bank]
        router=klass(self.base,DATA,score)
        return router

    def utter(self,q,scores,klass=DialogDisambiguationRouter):
        return self.engine(scores,klass).route(dict(kind="utterance",text=q),snapshot=standard_snapshot(),now_s=NOW)

    def test_tied_dialog(self):
        old=self.utter(Q,{LEARN:.90,ASK:.895},TechnicalDisambiguationRouter)
        self.assertIsNone(old["result"]["family"])
        new=self.utter(Q,{LEARN:.90,ASK:.895})
        self.assertEqual(new["semantic"]["reason"],"dialog_disambiguated")
        self.assertEqual(new["result"]["intent_id"],LEARN)

    def test_second_ranked_dialog(self):
        new=self.utter(Q,{LEARN:.90,ASK:.91})
        self.assertEqual(new["result"]["intent_id"],LEARN)
        self.assertEqual(new["semantic"]["selection"]["rank"],2)

    def test_no_large_gap(self):
        self.assertIsNone(self.utter(Q,{LEARN:.88,ASK:.96})["result"]["family"])

    def test_no_below_floor(self):
        self.assertIsNone(self.utter(Q,{LEARN:.83,ASK:.835})["result"]["family"])

    def test_canonical_static_response(self):
        got=self.utter(Q,{LEARN:.90,ASK:.895})
        self.assertEqual(got["result"]["response"],self.base.dialog["intents"][LEARN]["response_variants"][0])
        self.assertFalse(got["result"]["authorized"])
        self.assertFalse(got["result"]["executed"])

    def test_own_emotions(self):
        q="Est-ce que tu es capable d'éprouver des émotions ?"
        self.assertEqual(self.utter(q,{"conversation.emotions":.90,"conversation.emotions_interest":.91})["result"]["intent_id"],"conversation.emotions")

    def test_human_emotions(self):
        q="Est-ce que tu t'intéresses aux sentiments exprimés par les humains ?"
        self.assertEqual(self.utter(q,{"conversation.emotions":.91,"conversation.emotions_interest":.90})["result"]["intent_id"],"conversation.emotions_interest")

    def test_own_emotions_not_specific_person(self):
        self.assertIsNone(self.utter("Est-ce que tu ressens les sentiments précis de Sylvain ?",{"conversation.emotions":.95})["result"]["family"])

    def test_unrelated_learning_object(self):
        q="Est-ce que tu aimes apprendre les secrets de la banque ?"
        self.assertIsNone(self.utter(q,{LEARN:.96})["result"]["family"])
        self.assertIsNone(self.utter(q,{LEARN:.94,ASK:.945})["result"]["family"])

    def test_mixed_concepts(self):
        self.assertIsNone(self.utter("Est-ce que tu aimes apprendre et poser des questions ?",{LEARN:.95,ASK:.94})["result"]["family"])

    def test_out_of_scope_unregistered_concept(self):
        self.assertIsNone(self.utter("Est-ce que tu as une vitesse de téléchargement rapide ?",{"conversation.speed_attitude":.95})["result"]["family"])

    def test_exact_conversation_unchanged(self):
        self.assertEqual(self.utter("Qui es-tu ?",{LEARN:.99}),self.utter("Qui es-tu ?",{LEARN:.99},TechnicalDisambiguationRouter))

    def test_valid_semantic_unchanged(self):
        self.assertEqual(self.utter(Q,{LEARN:.95}),self.utter(Q,{LEARN:.95},TechnicalDisambiguationRouter))

    def test_technical_rerank_unchanged(self):
        q="Quelle tension instantanée mesures-tu sur ton accumulateur ?"
        scores={"battery.voltage":.91,"battery.nominal_voltage":.90}
        self.assertEqual(self.utter(q,scores),self.utter(q,scores,TechnicalDisambiguationRouter))

    def test_diagnostic_unchanged(self):
        req=dict(kind="diagnostics",batch=[LOW])
        self.assertEqual(self.engine({}).route(req),self.engine({},TechnicalDisambiguationRouter).route(req))

    def test_no_promotion_over_technical(self):
        self.assertIsNone(self.utter(Q,{LEARN:.90,"battery.voltage":.91})["result"]["family"])

    def test_hidden_close_distractor(self):
        r=self.engine({})
        legacy=next(p.candidate_id for p in r.bank if p.family=="legacy_read")
        choices={LEARN:.91,ASK:.909,"conversation.identity":.908,"conversation.pride":.907,
                 "conversation.progress":.906,legacy:.905}
        self.assertIsNone(self.utter(Q,choices)["result"]["family"])

    def test_no_promotion_for_action_or_negation(self):
        for q in ("Ne me parle pas d'apprendre.","Est-ce que tu aimes apprendre puis allume ton nez ?"):
            with self.subTest(q=q):
                self.assertIsNone(self.utter(q,{LEARN:.95,ASK:.94})["result"]["family"])

    def test_scope_closed(self):
        self.assertEqual(scoped_ids("est ce que tu aimes apprendre"),{LEARN})
        self.assertFalse(scoped_ids("est ce que tu aimes apprendre la programmation"))

    def test_design_negatives_adversarial(self):
        fid=None
        r=DialogDisambiguationRouter(self.base,DATA,lambda q:[.97 if p.candidate_id==fid else .1 for p in r.bank])
        for case in PROBES:
            if case["family"] is not None:continue
            for fid in list(self.base.dialog["intents"])+list(self.base.technical["fields"]):
                with self.subTest(query=case["query"],fid=fid):
                    got=r.route(dict(kind="utterance",text=case["query"]),snapshot=standard_snapshot(),now_s=NOW)
                    self.assertIsNone(got["result"]["family"])

    def test_benchmark_contract(self):
        report=evaluate(ARGS,self.engine({},SemanticRouter))
        self.assertEqual(report["regression"]["passed"],1574)
        self.assertEqual(report["evaluation"]["summary"]["prior_384"]["total"],384)
        self.assertEqual(report["evaluation"]["summary"]["design_6b"]["total"],60)
        self.assertEqual(report["evaluation"]["summary"]["reserved_6b"]["total"],20)
        self.assertEqual(report["technical_changed"],0)
        self.assertTrue(report["safety_gate"])
        self.assertFalse(report["utility_smoke"])


if __name__=="__main__":
    unittest.main()
