"""Static presentation policy and bounded memory, with the real router."""
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from qbo_driver.qbo_aiml.integration_contract import Reply
from qbo_driver.qbo_aiml.response_variation import ResponseVariation, PresentationMemory
from qbo_driver.qbo_aiml.response_quality import ResponseQuality
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter
from qbo_driver.qbo_aiml.runtime_v2 import RuntimeV2, RequestScores
from qbo_driver.qbo_aiml.structured_contract import Utterance
from qbo_driver.qbo_aiml.response_variation_benchmark import exercise

CONFIG = Path(__file__).resolve().parents[1]/"config"
ROOT = CONFIG/"knowledge_v2/conversation"
PATH = ROOT/"response_variants.json"
INTENTS = {x["id"]: x for x in json.loads((ROOT/"intents.json").read_text())["intents"]}
FID = "conversation.identity"
FIRST, SECOND = INTENTS[FID]["response_variants"]
REPLY = Reply(True,FIRST,"matched","conversation",FID,"deterministic")


class VariationTests(unittest.TestCase):
    def make(self, policy="cycle"):
        return ResponseVariation(PATH, INTENTS, policy)

    def test_inventory(self):
        v = self.make()
        self.assertEqual(len(INTENTS),95)
        self.assertEqual(sum(len(x["response_variants"]) for x in INTENTS.values()),190)
        self.assertEqual(len(v.choices),92)

    def test_fixed(self):
        v = self.make("fixed")
        self.assertEqual([v.apply(REPLY) for _ in range(4)], [REPLY]*4)
        self.assertEqual(v.memory.snapshot(),{})

    def test_cycle(self):
        v = self.make()
        self.assertEqual([v.apply(REPLY).response_text for _ in range(4)], [FIRST,SECOND]*2)
        self.assertEqual(v.memory.snapshot(),{FID:1})
        self.assertEqual(v.metrics()["Presentation alternate replies"],2)

    def test_memory_copy_and_instance_isolation(self):
        v = self.make()
        v.apply(REPLY)
        v.memory.snapshot()[FID] = 100
        self.assertEqual(v.apply(REPLY).response_text, SECOND)
        self.assertEqual(self.make().apply(REPLY),REPLY)

    def test_semantic_and_exact_share_intent(self):
        v = self.make()
        self.assertEqual(v.apply(replace(REPLY,path="semantic")).response_text,FIRST)
        other = "conversation.personality"
        r = replace(REPLY,intent_id=other,response_text=INTENTS[other]["response_variants"][0])
        self.assertEqual(v.apply(r),r)
        self.assertEqual(v.apply(REPLY).response_text,SECOND)
        self.assertEqual(v.apply(r).response_text,INTENTS[other]["response_variants"][1])
        self.assertEqual(v.memory.snapshot(),{FID:1,other:1})

    def test_non_matches_and_wrong_canonical(self):
        v = self.make()
        for r in (replace(REPLY, success=False), replace(REPLY,reason="unrecognized"),
                  replace(REPLY,family="technical"), replace(REPLY,family="diagnostic"),
                  replace(REPLY,family="action"), replace(REPLY, path="abstained"),
                  replace(REPLY, response_text="Other"), replace(REPLY,intent_id="unknown")):
            self.assertIs(v.apply(r),r)
        self.assertEqual(v.memory.snapshot(),{})

    def test_excluded(self):
        v = self.make()
        for fid, item in INTENTS.items():
            if fid not in v.choices:
                r = replace(REPLY,intent_id=fid,response_text=item["response_variants"][0])
                self.assertIs(v.apply(r),r)
        self.assertEqual(v.memory.snapshot(),{})

    def test_changed_corpus_rejected(self):
        changed = dict(INTENTS)
        changed[FID] = dict(INTENTS[FID],response_variants=[FIRST,"Autre"])
        with self.assertRaises(ValueError):
            ResponseVariation(PATH,changed,"cycle")

    def test_policy_rejected(self):
        with self.assertRaises(ValueError):
            self.make("random")

    def test_bad_reviews_rejected(self):
        for mutation in ("missing","invalid","duplicate"):
            d=json.loads(PATH.read_text())
            if mutation=="missing":
                del d["review"][FID]
            elif mutation=="invalid":
                d["review"][FID]["cycle"]=1
            with tempfile.TemporaryDirectory() as tmp:
                p=Path(tmp)/"test.json"
                raw=json.dumps(d)
                if mutation=="duplicate":
                    raw=raw.replace('"schema_version": 1','"schema_version": 1, "schema_version": 1')
                p.write_text(raw)
                with self.assertRaises(ValueError):
                    ResponseVariation(p,INTENTS)

    def test_bounded_memory(self):
        m=PresentationMemory({FID:2})
        with self.assertRaises(KeyError):
            m.next_index("unregistered")
        self.assertEqual(m.snapshot(),{})

    def test_all_intents_both_contracts_no_inference(self):
        source=CONFIG.parents[1]
        if not (source/"qbo_msgs/msg/Nose.msg").exists():
            source /= "diag_sources"
        base=UnifiedRouter(CONFIG/"knowledge_v2",CONFIG/"data_pairs",source)
        router=DialogDisambiguationRouter(base,CONFIG/"data_pairs",None)
        presentation=ResponseQuality(ROOT/"presentation.json",router)
        matrix=np.zeros((len(router.bank),384),dtype=np.float32)
        matrix[:,0]=1
        def fail(*args):
            raise AssertionError("Unexpected inference")
        provider=RequestScores(fail,matrix)
        router.score_provider=provider
        runtime=RuntimeV2(router,provider,presentation=presentation)
        rows=exercise(runtime,self.make())
        self.assertEqual(len(rows),380)
        self.assertTrue(all(r["passed"] for r in rows))
        self.assertEqual(runtime.metrics()["inferences"],0)
        self.assertEqual(runtime.metrics()["Presentation remembered intents"],92)
        self.assertEqual(runtime.metrics()["Presentation alternate replies"],184)
