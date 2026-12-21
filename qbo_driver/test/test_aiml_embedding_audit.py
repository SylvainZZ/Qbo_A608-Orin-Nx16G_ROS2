"""Numerical and evaluation tests without model downloads or ROS."""
import unittest
from pathlib import Path
import numpy as np
from qbo_driver.qbo_aiml.embedding_audit import (
    CASES, unit_vectors, pool_hidden, rank_entries, evaluate, targets_for, summarize,
)
from qbo_driver.qbo_aiml.index_store import read_corpus


class EmbeddingAuditTests(unittest.TestCase):
    def test_masked_mean_and_cls(self):
        hidden = np.array([[[3., 0.], [0., 4.], [99., -99.]]])
        result = pool_hidden(hidden, [[1, 1, 0]])
        np.testing.assert_allclose(result["cls"], [[1., 0.]])
        np.testing.assert_allclose(result["mean"], [[.6, .8]], atol=1e-6)
        np.testing.assert_allclose(np.linalg.norm(result["mean"], axis=1), [1.])

    def test_padding_does_not_change_mean(self):
        solo = pool_hidden([[[1., 2.], [4., 1.]]], [[1, 1]])
        padded = pool_hidden([[[1., 2.], [4., 1.], [float("nan"), 99.]]], [[1, 1, 0]])
        np.testing.assert_allclose(solo["mean"], padded["mean"])
        np.testing.assert_allclose(solo["cls"], padded["cls"])

    def test_reject_invalid_vectors_and_masks(self):
        for vectors in ([[0.,0.]], [[float("nan"),1.]], [1.,2.]):
            with self.assertRaises(ValueError):
                unit_vectors(vectors)
        for mask in ([[0,0]], [[0,1]], [[1]]):
            with self.assertRaises(ValueError):
                pool_hidden([[[1.,2.],[3.,4.]]], mask)

    @staticmethod
    def pairs():
        a = dict(question_variants=["known","alternate"], answer="a",
                 meta=dict(intent_kind="get",domain="battery"))
        b = dict(question_variants=["wrong"],answer="b",
                 meta=dict(intent_kind="set",domain="nose"))
        return [dict(question="known",entry=a),dict(question="alternate",entry=a),
                dict(question="wrong",entry=b)]

    def test_distinct_entry_ranking(self):
        rows = rank_entries([.8,.95,.9],self.pairs())
        self.assertEqual(len(rows),2)
        self.assertEqual(rows[0]["variant"],"alternate")
        self.assertAlmostEqual(rows[0]["score"],.95)

    def test_signed_gap_and_negative_without_fake_rank(self):
        known = ("a","query","paraphrase","known","get","battery")
        row = evaluate(known,[.80,.81,.95],self.pairs())
        self.assertEqual(row["rank"],2)
        self.assertAlmostEqual(row["separation"],-.14)
        unknown = ("b","unknown","negative",None,None,None)
        negative = evaluate(unknown,[.80,.81,.95],self.pairs())
        self.assertIsNone(negative["rank"])
        self.assertIsNone(negative["separation"])
        report = summarize([row,negative])
        self.assertEqual(report["paraphrase"]["top5"],1)
        self.assertEqual(report["paraphrase"]["mrr"],.5)
        self.assertNotIn("top1",report["negative"])

    def test_missing_target_fails_explicitly(self):
        with self.assertRaises(ValueError):
            targets_for(("a","query","exact","absent","get","battery"),self.pairs())

    def test_ground_truth_exists_in_real_corpus(self):
        _,pairs=read_corpus(Path(__file__).resolve().parents[1]/"config/data_pairs")
        diag=[p for p in pairs if p["entry"]["meta"]["intent_kind"]=="diagnostic"]
        self.assertEqual(len(CASES),20)
        self.assertEqual(len({case[0] for case in CASES}),20)
        for case in CASES:
            with self.subTest(case=case[0]):
                self.assertEqual(bool(targets_for(case,diag if case[2].startswith("diagnostic") else pairs)),
                                 case[3] is not None)


if __name__ == "__main__":
    unittest.main()
