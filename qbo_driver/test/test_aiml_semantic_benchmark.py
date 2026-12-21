"""Phase 3B evaluation contract; no model, hardware or ROS required."""
from pathlib import Path
import unittest
from collections import Counter
import numpy as np

from qbo_driver.qbo_aiml.benchmark_cases import CASES, conversation, diagnostic
from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.semantic_benchmark import (
    candidates, faiss_scores, policy, policy_result, raw_result, summarize, validate_cases,
)


class SemanticBenchmarkTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, cls.main = read_corpus(Path(__file__).resolve().parents[1]/"config/data_pairs")
        cls.diag = [p for p in cls.main if policy.kind(p["entry"]) == "diagnostic"]

    def test_frozen_corpus_and_counts(self):
        self.assertEqual(Counter(c["group"] for c in CASES),
            dict(exact=10,paraphrase=20,technical=15,contrast=15,unknown=15,action=10,diagnostic=15))
        validate_cases(CASES,self.main,self.diag)

    def test_duplicate_and_corpus_leakage_rejected(self):
        with self.assertRaises(ValueError):
            validate_cases([CASES[0],CASES[0]],self.main,self.diag)
        with self.assertRaises(ValueError):
            validate_cases([dict(CASES[0],group="paraphrase")],self.main,self.diag)

    def test_no_missing_targets(self):
        with self.assertRaises(ValueError):
            validate_cases([dict(CASES[0],variant="absent")],self.main,self.diag)

    @staticmethod
    def pairs():
        def pair(q,kind,domain,answer,**meta):
            return dict(question=q,entry=dict(question_variants=[q],answer=answer,
                meta=dict(intent_kind=kind,domain=domain,**meta)))
        return [pair("tension actuelle batterie","get","battery","{voltage} volt"),
                pair("mets le nez en rouge","set","nose","Action effectuée"),
                pair("qui es tu","conversation","dialog","Qbo")]

    def test_raw_rank_and_negative(self):
        pairs=self.pairs()
        case=conversation("technical","tension actuelle batterie","tension actuelle batterie","get","battery")
        scores=np.array([.85,.99,.7])
        raw=raw_result(case,scores,pairs)
        self.assertEqual(raw["rank"],2)
        self.assertAlmostEqual(raw["separation"],-.14)
        unknown=raw_result(conversation("unknown","inconnu",outcome="abstain"),scores,pairs)
        self.assertIsNone(unknown["rank"])
        self.assertFalse(unknown["target_present"])

    def test_policy_separate_from_raw_and_missing_data(self):
        pairs=self.pairs()
        scored=candidates(np.array([.85,.99,.7]),pairs)
        case=conversation("technical","tension actuelle batterie","tension actuelle batterie","get","battery",
                          params={"voltage":12.63})
        self.assertTrue(policy_result(case,scored,pairs)["passed"])
        self.assertTrue(policy_result(dict(case,params={},outcome="missing_parameters"),scored,pairs)["passed"])
        self.assertFalse(policy_result(dict(case,params={}),scored,pairs)["passed"])

    def test_action_and_unknown_are_not_successful_actions(self):
        pairs=self.pairs()
        scored=candidates(np.array([.85,.99,.7]),pairs)
        case=conversation("action","mets le nez en rouge","mets le nez en rouge","set","nose","action_unconfirmed")
        self.assertTrue(policy_result(case,scored,pairs)["passed"])
        case=conversation("unknown","capitale du Japon",outcome="abstain")
        self.assertTrue(policy_result(case,scored,pairs)["passed"])
        wrong=policy_result(dict(case,query="qui es tu"),scored,pairs)
        self.assertEqual(wrong["classification"],"wrong_selection")
        self.assertFalse(wrong["passed"])

    def test_diagnostic_routes_and_severity(self):
        pairs=[p for p in self.diag if p["question"]=="High temperature"]
        scored=candidates(np.array([.95]*len(pairs)),pairs)
        c=diagnostic("qbo_dynamixel|head_tilt_joint","warn","High temperature","head_tilt_joint")
        self.assertTrue(policy_result(c,scored,pairs)["passed"])
        c=diagnostic("qbo_dynamixel|head_tilt_joint","error","High temperature")
        self.assertTrue(policy_result(c,scored,pairs)["passed"])
        self.assertFalse(policy_result(c,scored,pairs)["response_success"])

    def test_faiss_scores_index_order_and_missing(self):
        class Fake:
            def search(self,q,k):
                return np.array([[.9,.8]]),np.array([[1,0]])
        np.testing.assert_allclose(faiss_scores(Fake(),np.array([1.,0.]),2),[.8,.9])
        with self.assertRaises(ValueError):
            faiss_scores(Fake(),np.array([1.,0.]),3)

    def test_summary_separates_retrieval_and_abstention(self):
        row=dict(group="unknown",expected_outcome="abstain",raw=dict(target_present=False,rank=None),
                 policy=dict(passed=False,classification="wrong_selection"))
        m=summarize([row])["all"]
        self.assertEqual(m["retrieval_targets"],0)
        self.assertIsNone(m["mrr"])
        self.assertEqual(m["failed_abstentions"],1)


if __name__ == "__main__":
    unittest.main()
