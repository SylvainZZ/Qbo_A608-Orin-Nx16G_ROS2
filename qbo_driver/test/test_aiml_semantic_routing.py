from dataclasses import asdict
from pathlib import Path
import math
import unittest
from unittest.mock import patch

import numpy as np

from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.routing_cases import CASES
from qbo_driver.qbo_aiml.semantic_routing import (
    Passage, catalog, label_targets, rank_distinct, evaluate_matrix, compare)
from qbo_driver.qbo_aiml.routing_benchmark import digest, score_matrices, validate_fixture
from qbo_driver.qbo_aiml.technical_reads import FIELDS

DATA=Path(__file__).resolve().parents[1]/"config"/"data_pairs"


class RoutingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _,pairs=read_corpus(DATA)
        cls.bank=catalog(pairs)
        cls.targets=validate_fixture(cls.bank)

    def test_bank_and_frozen_fixture(self):
        self.assertEqual(len(self.bank),690)
        self.assertEqual(len({p.candidate_id for p in self.bank}),229)
        self.assertEqual({p.candidate_id for p in self.bank if p.family=="technical"},set(FIELDS))
        self.assertEqual(len(CASES),77)
        self.assertEqual(sum(bool(x) for x in self.targets),50)
        self.assertEqual(digest(CASES),"662ab1b5aa61f41c288d9c8fff8a8c3687edba7441f896e8729ba30af9f9b82a")
        self.assertEqual(digest([asdict(p) for p in self.bank]),"b43c942a518919d6932906ab7f626c957d363b3f84d48d04f7a8d773c99dbeb3")

    def test_catalog_includes_distractors_and_no_old_duplicate(self):
        families={p.family for p in self.bank}
        self.assertEqual(families,{"technical","conversation","action","legacy_read","diagnostic_text"})
        self.assertFalse(any(p.family=="legacy_read" and p.phrase=="quel est le voltage de la batterie" for p in self.bank))

    def test_distinct_collapse_and_tie(self):
        b=(Passage("x","technical","battery","a"),Passage("x","technical","battery","b"),
           Passage("y","technical","battery","c"),Passage("z","conversation","dialog","d"))
        r=rank_distinct(b,[.2,.9,.8,.9])
        self.assertEqual([x["candidate_id"] for x in r],["x","z","y"])
        self.assertEqual(r[0]["phrase"],"b")

    def test_invalid_scores_and_metadata(self):
        for scores in ([0], [math.nan]*len(self.bank), [2]*len(self.bank)):
            with self.assertRaises(ValueError):
                rank_distinct(self.bank,scores)
        b=(Passage("x","technical","a","a"),Passage("x","action","b","b"))
        with self.assertRaises(ValueError):
            rank_distinct(b,[.9,.8])

    def test_leakage_and_missing_labels(self):
        with self.assertRaises(ValueError):
            label_targets([dict(query=self.bank[0].phrase,family=None,target=None)],self.bank)
        with self.assertRaises(ValueError):
            label_targets([dict(query="unseen xyz",family="technical",target="missing")],self.bank)
        with self.assertRaises(ValueError):
            label_targets([CASES[0],CASES[0]],self.bank)

    def test_family_not_equivalent_to_field(self):
        b=(Passage("battery.voltage","technical","battery","voltage"),
           Passage("battery.nominal_voltage","technical","battery","nominal"),
           Passage("act","action","nose","set"))
        c=[dict(group="technical",query="mesure instantanée",family="technical",target="battery.voltage")]
        report=evaluate_matrix(c,b,[[.8,.9,.7]])
        r=report["cases"][0]
        self.assertEqual(r["family_rank"],1)
        self.assertEqual(r["target_rank"],2)
        self.assertEqual(report["summary"]["all"]["target_top1"],0)
        self.assertEqual(r["decision"],"proposal_only")

    def test_no_target_high_score_not_accepted(self):
        cases=[dict(group="negation",query="ne change pas",family=None,target=None)]
        result=evaluate_matrix(cases,[Passage("action","action","nose","change")],[[.999]])
        r=result["cases"][0]
        self.assertIsNone(r["target_rank"])
        self.assertIsNone(r["family_rank"])
        self.assertEqual(r["decision"],"proposal_only")
        self.assertNotIn("answer",r)
        self.assertNotIn("payload",r)
        self.assertEqual(result["summary"]["all"]["no_target"],1)

    def test_synthetic_perfect_rank_not_a_model_measurement(self):
        scores=[[.9 if p.candidate_id in ids else .1 for p in self.bank] for ids in self.targets]
        report=evaluate_matrix(CASES,self.bank,scores)
        summary=report["summary"]["all"]
        self.assertEqual(summary["target_top1"],50)
        self.assertEqual(summary["family_top1"],50)
        self.assertEqual(summary["no_target"],27)
        self.assertEqual(summary["mrr"],1)
        self.assertTrue(all(r["decision"]=="proposal_only" for r in report["cases"]))
        c=compare(report["cases"],report["cases"])
        self.assertEqual(c["unchanged"],50)
        self.assertEqual(c["improved"],0)

    def test_compare_regression_and_labels(self):
        b=(Passage("battery.voltage","technical","battery","voltage"),
           Passage("battery.nominal_voltage","technical","battery","nominal"))
        c=[dict(group="technical",query="mesure instantanée",family="technical",target="battery.voltage")]
        a=evaluate_matrix(c,b,[[.9,.8]])["cases"]
        z=evaluate_matrix(c,b,[[.8,.9]])["cases"]
        self.assertEqual(compare(a,z)["regressed"],1)
        z[0]["query"]="other"
        with self.assertRaises(ValueError):
            compare(a,z)

    def test_matrix_shape(self):
        with self.assertRaises(ValueError):
            evaluate_matrix(CASES,self.bank,[])

    def test_encoding_path_with_synthetic_vectors(self):
        # No model installed/loaded: test query/passage prefixes and real
        # matrix path. Identical vectors are tied, not falsely accepted.
        def fake_encode(model,tokenizer,texts,batch):
            prefix="query: " if len(texts)==len(CASES) else "passage: "
            self.assertTrue(all(s.startswith(prefix) for s in texts))
            x=np.zeros((len(texts),384),dtype=np.float32)
            x[:,0]=1
            return {"cls":x,"mean":x},0.01
        with patch("qbo_driver.qbo_aiml.routing_benchmark.encode_both",side_effect=fake_encode):
            report,_,_=score_matrices(None,None,self.bank,32)
        self.assertEqual(len(report["mean"]["cases"]),77)
        self.assertEqual(report["mean"]["cases"][0]["distinct_margin"],0.0)
        self.assertTrue(all(r["decision"]=="proposal_only" for r in report["mean"]["cases"]))
