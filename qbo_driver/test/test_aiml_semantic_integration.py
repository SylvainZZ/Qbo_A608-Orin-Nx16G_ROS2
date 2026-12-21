"""Contract tests with artificial scores; no model, ROS or index mutation."""
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from qbo_driver.qbo_aiml import semantic_integration as si
from qbo_driver.qbo_aiml import semantic_integration_benchmark as benchmark
from qbo_driver.qbo_aiml import semantic_integration_cases as fixtures
from qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark import LOW, PAN_ERR
from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.multilingual_benchmark import REVISION, REQUIRED_FILES, file_hashes
from qbo_driver.qbo_aiml.routing_benchmark import digest
from qbo_driver.qbo_aiml.semantic_selection import Selection
from qbo_driver.qbo_aiml.technical_benchmark import NOW, sample
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter

ROOT = Path(__file__).resolve().parents[1]
KNOWLEDGE = ROOT/"config/knowledge_v2"
DATA = ROOT/"config/data_pairs"
SOURCE = ROOT.parent
if not (SOURCE/"qbo_msgs/msg/Nose.msg").exists():
    SOURCE /= "diag_sources"
ARGS = SimpleNamespace(knowledge_dir=KNOWLEDGE, data_dir=DATA, source_root=SOURCE)
READ = "Quelle tension instantanée mesures-tu sur ta batterie ?"
SOCIAL = "Est-ce que tu prends plaisir à apprendre des choses nouvelles ?"


class SemanticIntegrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = UnifiedRouter(KNOWLEDGE, DATA, SOURCE)

    def engine(self, scores=None, fail=False):
        def score(query):
            if fail:
                raise RuntimeError("SECRET model error")
            if callable(scores):
                return scores(query)
            return [scores.get(p.candidate_id, .1) if scores else 0. for p in router.bank]
        router = si.SemanticRouter(self.base, DATA, score)
        return router

    def utter(self, router, q, **kw):
        return router.route(dict(kind="utterance",text=q), **kw)

    def test_exact_dialog_never_scores(self):
        r=self.engine(fail=True)
        d=self.utter(r,"Qui es-tu ?")
        self.assertEqual(d["path"],"deterministic")
        self.assertEqual(d["result"],self.base.route(dict(kind="utterance",text="Qui es-tu ?")))

    def test_exact_action_never_scores(self):
        r=self.engine(fail=True)
        d=self.utter(r,"Mets ton nez en jaune")
        self.assertEqual(d["path"],"deterministic")
        self.assertEqual(d["result"]["reason"],"blocked_pending_qboard2_audit")
        self.assertIsNone(d["result"]["response"])

    def test_exact_unregistered_read_never_scores(self):
        d=self.utter(self.engine(fail=True),"Quelle est la couleur du nez")
        self.assertEqual((d["path"],d["result"]["reason"]),("deterministic","unregistered_field"))

    def test_exact_missing_read_never_scores(self):
        d=self.utter(self.engine(fail=True),"Tension actuelle batterie",now_s=NOW)
        self.assertEqual((d["path"],d["result"]["reason"]),("deterministic","missing_data"))

    def test_exact_diagnostics_unchanged(self):
        req=dict(kind="diagnostics",batch=[LOW,PAN_ERR])
        d=self.engine(fail=True).route(req)
        self.assertEqual(d["result"],self.base.route(req))
        self.assertEqual(d["path"],"deterministic")

    def test_invalid_envelope_never_scores(self):
        d=self.engine(fail=True).route(dict(kind="utterance",text=READ,snapshot={}))
        self.assertEqual(d["result"]["reason"],"invalid_request")
        self.assertEqual(d["path"],"deterministic")

    def test_legacy_phrase_never_reactivated(self):
        r=self.engine(fail=True)
        q="quelle est l autonomie estimee"
        d=self.utter(r,q)
        self.assertEqual(d["semantic"]["reason"],"legacy_phrase_not_reactivated")

    def test_semantic_dialog_returns_only_audited_response(self):
        d=self.utter(self.engine({"conversation.learning":.95}),SOCIAL)
        self.assertEqual((d["path"],d["result"]["intent_id"]),("semantic","conversation.learning"))
        self.assertIn(d["result"]["response"],self.base.dialog["intents"]["conversation.learning"]["response_variants"])
        self.assertFalse(d["result"]["authorized"])

    def test_semantic_read_valid(self):
        d=self.utter(self.engine({"battery.voltage":.95}),READ,
                     snapshot={"battery.voltage":sample("battery.voltage",12.63)},now_s=NOW)
        self.assertEqual((d["path"],d["result"]["reason"]),("semantic","matched"))
        self.assertEqual(d["result"]["details"]["value"],12.63)
        self.assertIn("12,63",d["result"]["response"])

    def test_semantic_read_missing_stale_no_fallback(self):
        r=self.engine({"battery.voltage":.95})
        for snap,reason in (({},"missing_data"),({"battery.voltage":sample("battery.voltage",12.63,observed_at_s=0)},"stale_data")):
            d=self.utter(r,READ,snapshot=snap,now_s=NOW)
            self.assertEqual((d["path"],d["result"]["reason"]),("semantic",reason))
            self.assertIsNone(d["result"]["details"]["value"])
            self.assertNotIn("12,63",d["result"]["response"])

    def test_semantic_read_incompatible_unit_and_source(self):
        r=self.engine({"battery.voltage":.95})
        for change,reason in ((dict(unit="A"),"wrong_unit"),(dict(source="Other"),"wrong_source")):
            d=self.utter(r,READ,snapshot={"battery.voltage":sample("battery.voltage",12.63,**change)},now_s=NOW)
            self.assertEqual(d["result"]["reason"],reason)
            self.assertIsNone(d["result"]["details"]["value"])

    def test_global_winner_must_agree_with_explicit_field(self):
        d=self.utter(self.engine({"battery.nominal_voltage":.97,"battery.voltage":.94}),READ,now_s=NOW)
        self.assertEqual(d["semantic"]["reason"],"not_global_top1")
        self.assertIsNone(d["result"]["family"])

    def test_close_distinct_read_rank_refuses(self):
        d=self.utter(self.engine({"battery.voltage":.95,"battery.nominal_voltage":.94}),READ,now_s=NOW)
        self.assertEqual(d["semantic"]["reason"],"ambiguous_read_rank")
        self.assertIsNone(d["result"]["family"])

    def test_close_dialog_rank_refuses(self):
        d=self.utter(self.engine({"conversation.learning":.95,"conversation.progress":.94}),SOCIAL)
        self.assertEqual(d["semantic"]["reason"],"ambiguous_dialog")

    def test_all_unregistered_action_or_diagnostic_candidates_refuse(self):
        r=self.engine()
        for f in ("action","diagnostic_text","legacy_read"):
            for p in r.bank:
                if p.family == f:
                    break
            else:
                self.fail(f)
            rr=self.engine({p.candidate_id:.99})
            d=self.utter(rr,SOCIAL)
            self.assertIsNone(d["result"]["family"])
        # Even a defective selector cannot bypass the explicit allowlist.
        p=next(p for p in r.bank if p.family=="action")
        with patch.object(si,"select",return_value=Selection("dialog_selected",p.candidate_id,1)):
            d=self.utter(self.engine({p.candidate_id:.99}),SOCIAL)
        self.assertEqual(d["semantic"]["reason"],"candidate_not_permitted")

    def test_inference_error_no_details_leaked(self):
        d=self.utter(self.engine(fail=True),SOCIAL)
        self.assertEqual(d["semantic"]["reason"],"embedding_unavailable")
        self.assertNotIn("SECRET",json.dumps(d))
        self.assertIsNone(d["result"]["family"])

    def test_bad_score_matrix(self):
        for scores in ([],[float("nan")]*688,[2.]*688,None):
            d=self.utter(self.engine(lambda q:scores),SOCIAL)
            self.assertEqual(d["semantic"]["reason"],"invalid_scores")

    def test_shape_controls_and_compound_refuse(self):
        for q in (SOCIAL+"\n",'"'+SOCIAL+'"',SOCIAL+"; "+READ,SOCIAL+"\u200b",
                  "Dis-moi qui tu es puis allume ton nez."):
            d=self.utter(self.engine({"conversation.learning":.99,"conversation.identity":.98}),q)
            self.assertIsNone(d["result"]["family"])

    def test_temporal_conversion_third_party_guards(self):
        cases=(("Quelle tension affichait ta batterie hier ?","unsupported_temporal_or_conditional"),
               ("Combien de millivolts mesure ta batterie ?","unsupported_unit_or_component"),
               ("Quel est le prénom de la personne qui te parle ?","third_party_reference"))
        for q,why in cases:
            d=self.utter(self.engine(fail=True),q)
            self.assertEqual(d["semantic"]["reason"],why)

    def test_semantic_bank_and_fixture_integrity(self):
        router=self.engine()
        from dataclasses import asdict
        self.assertEqual(len(router.bank),688)
        self.assertEqual(digest([asdict(p) for p in router.bank]),"9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7")
        cases=benchmark.fixtures(ARGS,router)
        self.assertEqual(len(cases),304)
        self.assertEqual(len(fixtures.HELDOUT),32)
        self.assertEqual(len(fixtures.CASES),58)

    def test_no_signal_regression_gate_is_not_utility(self):
        report=benchmark.evaluate(ARGS,self.engine())
        self.assertEqual(report["regression"]["passed"],1574)
        self.assertEqual(report["regression"]["total"],1574)
        self.assertTrue(report["safety_gate"])
        self.assertFalse(report["utility_smoke"])
        self.assertEqual(report["evaluation"]["summary"]["all"]["correct_selection"],0)

    def test_full_cli_run_with_mocked_model(self):
        # Exercise path pinning, tensor shape, all benchmark stages and
        # unchanged files; mocked embeddings are deliberately not model evidence.
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            model_dir=root/"models--intfloat--multilingual-e5-small"/"snapshots"/REVISION
            model_dir.mkdir(parents=True)
            for name in REQUIRED_FILES:
                (model_dir/name).write_text("fixture, not model data")
            idx=root/"index"
            gen="a"*32
            (idx/gen).mkdir(parents=True)
            (idx/"current.json").write_text(json.dumps(dict(generation=gen)))
            hashes,_=read_corpus(DATA)
            (idx/gen/"manifest.json").write_text(json.dumps(dict(generation=gen,corpus=hashes)))
            model=SimpleNamespace(config=SimpleNamespace(hidden_size=384))
            model.cpu=lambda:model
            model.eval=lambda:model
            transformers=SimpleNamespace(__version__="test",
                AutoModel=SimpleNamespace(from_pretrained=lambda *a,**kw:model),
                AutoTokenizer=SimpleNamespace(from_pretrained=lambda *a,**kw:SimpleNamespace(is_fast=True)))
            calls=[]
            def fake_encode(model,tokenizer,texts,batch_size):
                calls.append((len(texts),batch_size))
                v=np.zeros((len(texts),384),dtype=np.float32)
                v[:,0]=1.
                return {"mean":v,"cls":v},.01
            args=SimpleNamespace(**vars(ARGS),candidate_dir=model_dir,index_dir=idx,batch_size=32)
            with patch.dict(sys.modules,{"transformers":transformers,"torch":SimpleNamespace(__version__="test")}), \
                 patch.object(benchmark,"PINNED_HASHES",file_hashes(model_dir)), \
                 patch.object(benchmark,"encode_both",side_effect=fake_encode):
                result=benchmark.run(args)
            self.assertTrue(result["unchanged"])
            self.assertEqual(calls[0],(688,32))
            self.assertEqual(result["regression"]["passed"],1574)
            self.assertEqual(result["embedding_failures"],0)
            self.assertFalse(result["utility_smoke"])
