"""Final qualification gates, without ROS, model download or access to hardware."""
import json
from pathlib import Path
import unittest
from qbo_driver.qbo_aiml.finalization_benchmark import NEW_CYCLE, compare_cycles
from qbo_driver.qbo_aiml.runtime_ros_probe import CASES, EXPECTED, PRIMARY, ALTERNATE, validate_rows
from qbo_driver.qbo_aiml.response_variation import ResponseVariation

ROOT=Path(__file__).resolve().parents[1]/"config/knowledge_v2/conversation"


class FinalizationTests(unittest.TestCase):
    def setUp(self):
        intents={x["id"]:x for x in json.loads((ROOT/"intents.json").read_text())["intents"]}
        self.v=ResponseVariation(ROOT/"response_variants.json",intents,"cycle")

    def test_promoted_and_remaining_inventory(self):
        self.assertEqual(len(NEW_CYCLE),16)
        self.assertTrue(NEW_CYCLE <= set(self.v.choices))
        self.assertEqual(len(self.v.choices),92)
        self.assertTrue(all(":" not in word for pair in self.v.choices.values() for word in pair))

    def test_only_reviewed_alternate_can_change(self):
        fid="conversation.joke"
        a,b=self.v.choices[fid]
        prior=dict(case=fid+"/2",group="fixed_excluded",actual={"response_text":a,"success":True},inferences=0,passed=True)
        candidate=dict(prior,group="cycle",actual={"response_text":b,"success":True})
        self.assertTrue(compare_cycles([candidate],{"cases":[prior]},self.v)[0]["passed"])
        for bad in (dict(candidate,inferences=1),dict(candidate,actual={"response_text":b,"success":False}),
                    dict(candidate,actual={"response_text":a,"success":True})):
            self.assertFalse(compare_cycles([bad],{"cases":[prior]},self.v)[0]["passed"])

    def test_probe_rejects_fixed_when_cycle_expected(self):
        rows=[]
        for label,*_ in CASES:
            ok,answer=(True,PRIMARY) if label in ("identity","paraphrase") else EXPECTED[label]
            rows.append(dict(case=label,success=ok,response=answer))
        self.assertTrue(validate_rows(rows,"fixed",1))
        self.assertFalse(validate_rows(rows,"cycle",1))
        rows[1]["response"]=ALTERNATE
        self.assertTrue(validate_rows(rows,"cycle",1))
        self.assertFalse(validate_rows(rows,"fixed",1))
        self.assertFalse(validate_rows(rows[:-1],"cycle",1))
