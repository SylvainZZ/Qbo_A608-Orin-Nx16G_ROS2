"""Offline harness tests: no model download, ROS or native FAISS needed."""
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np

from qbo_driver.qbo_aiml import multilingual_benchmark as m
from qbo_driver.qbo_aiml.index_store import read_corpus


def row(i, rank, passed, group="technical"):
    return dict(id=str(i),group=group,query=f"Question {i}",target="known" if rank else None,
                expected_outcome="matched" if rank else "abstain",
                raw=dict(rank=rank,target_present=rank is not None,top_score=.85),
                policy=dict(passed=passed,outcome="matched" if passed else "no_lexical_support"))


class MultilingualBenchmarkTests(unittest.TestCase):
    def test_paired_rank_and_policy_transitions(self):
        a=[row(1,2,False),row(2,1,True),row(3,3,True),row(4,None,True,"unknown")]
        b=[row(1,1,True),row(2,4,False),row(3,3,True),row(4,None,True,"unknown")]
        r=m.compare_rows(a,b)
        s=m.paired_summary(r)["all"]
        self.assertEqual(s["targets"],3)
        self.assertEqual(s["rank_improved"],1)
        self.assertEqual(s["rank_regressed"],1)
        self.assertEqual(s["top1_gained"],1)
        self.assertEqual(s["top1_lost"],1)
        self.assertEqual(s["policy_gained"],1)
        self.assertEqual(s["policy_lost"],1)
        self.assertEqual(r[-1]["rank_change"],"not_applicable")

    def test_case_mismatch_fails(self):
        a=row(1,2,False)
        for b in (dict(a,id="2"),dict(a,target="other"),dict(a,expected_outcome="abstain")):
            with self.assertRaises(ValueError):
                m.compare_rows([a],[b])
        with self.assertRaises(ValueError):
            m.compare_rows([a],[])

    def test_negative_scores_descriptive_only(self):
        s=m.score_summary([row(1,2,False),row(2,None,True,"unknown")])
        self.assertEqual(s["all"]["target"]["count"],1)
        self.assertEqual(s["all"]["no_target"]["median"],.85)
        self.assertNotIn("target",s["unknown"])

    def test_snapshot_requires_pinned_local_files(self):
        with tempfile.TemporaryDirectory() as d:
            location=Path(d)/"models--intfloat--multilingual-e5-small"/"snapshots"/m.REVISION
            location.mkdir(parents=True)
            with self.assertRaises(ValueError):
                m.snapshot_path(location)
            for name in m.REQUIRED_FILES:
                (location/name).write_text(name,encoding="utf-8")
            self.assertEqual(m.snapshot_path(location),location)
            h=m.file_hashes(location)
            (location/"config.json").write_text("different",encoding="utf-8")
            self.assertNotEqual(h,m.file_hashes(location))
            with self.assertRaises(ValueError):
                m.snapshot_path(location.parent/"main")

    def test_synthetic_candidate_all_100_rows(self):
        class Flat:
            def __init__(self,dim):
                self.dim=dim
            def add(self,matrix):
                self.matrix=matrix
            def search(self,q,k):
                scores=q@self.matrix.T
                ids=np.argsort(-scores,axis=1)[:,:k]
                return np.take_along_axis(scores,ids,axis=1),ids
        def encode(model,tokenizer,texts,batch):
            output=np.tile(np.array([[1.,0.]],dtype=np.float32),(len(texts),1))
            return {"mean":output,"cls":output},0.
        _,main=read_corpus(Path(__file__).resolve().parents[1]/"config/data_pairs")
        diag=[p for p in main if p["entry"]["meta"]["intent_kind"]=="diagnostic"]
        bundle=SimpleNamespace(pairs={"index":main,"diag":diag})
        model=SimpleNamespace(config=SimpleNamespace(hidden_size=2))
        with patch.object(m,"encode_both",side_effect=encode):
            result=m.evaluate_candidate(bundle,model,None,32,SimpleNamespace(IndexFlatIP=Flat))
        self.assertEqual(len(result["cases"]),100)
        self.assertEqual(result["summary"]["all"]["retrieval_targets"],69)
        self.assertEqual(result["summary"]["all"]["expected_abstentions"],31)
        self.assertEqual(result["cases"][0]["id"],"B001")
        self.assertEqual(result["cases"][-1]["id"],"B100")
        self.assertEqual(result["cases"][99]["raw"]["rank"],None)


if __name__=="__main__":
    unittest.main()
