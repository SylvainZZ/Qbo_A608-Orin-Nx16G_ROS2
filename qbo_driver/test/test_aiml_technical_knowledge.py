import json
import os
import sys
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from qbo_driver.qbo_aiml import technical_knowledge_benchmark as benchmark
from qbo_driver.qbo_aiml import technical_knowledge as tk
from qbo_driver.qbo_aiml import technical_reads as tr
from qbo_driver.qbo_aiml.technical_knowledge_benchmark import contract_cases, prepare, CASES
from qbo_driver.qbo_aiml.technical_benchmark import sample, NOW

ROOT = Path(__file__).resolve().parents[1] / "config"
TECH = ROOT / "knowledge_v2" / "technical_reads"
DATA = ROOT / "data_pairs"


class TechnicalKnowledgeTests(unittest.TestCase):
    def setUp(self):
        self.knowledge = tk.load_knowledge(TECH, DATA)

    def test_complete_migration(self):
        s=self.knowledge["summary"]
        self.assertEqual((s["fields"],s["legacy_entries"],s["source_variants"],s["mapped_variants"],s["excluded_variants"]), (28,25,108,36,72))
        self.assertEqual(s["new_questions"],20)

    def test_all_contract_cases(self):
        report=contract_cases(self.knowledge)
        self.assertTrue(report["passed"], [r for r in report["cases"] if not r["passed"]])
        self.assertEqual(report["total"],408)

    def test_baseline_preserved(self):
        self.assertEqual(set(self.knowledge["fields"]),set(tr.FIELDS))
        for fid,field in tr.FIELDS.items():
            self.assertEqual(self.knowledge["fields"][fid].phrases[:len(field.phrases)],field.phrases)
        self.assertEqual(tr.resolve_intent("type de batterie"),None)

    def test_unavailable_not_rendered(self):
        r=tk.answer_question("type de batterie",{},NOW,self.knowledge)
        self.assertEqual(r.reason,"missing_data")
        self.assertIsNone(r.answer)

    def test_negative_and_zero(self):
        for fid,v in (("base.x",-0.2),("orin.gpu",0.0),("battery.external_power",False)):
            r=tr.read_field(fid,{fid:sample(fid,v)},NOW,fields=self.knowledge["fields"])
            self.assertEqual(r.reason,"matched")
            self.assertIs(type(r.value),type(v))

    def test_no_unknown_text_type(self):
        r=tr.read_field("battery.type",{"battery.type":sample("battery.type","new chemistry")},NOW,fields=self.knowledge["fields"])
        self.assertEqual(r.reason,"invalid_value")

    def test_catalog_and_fixtures(self):
        args=SimpleNamespace(data_dir=DATA,knowledge_dir=ROOT/"knowledge_v2"/"conversation",technical_dir=TECH)
        _,k,b,c,qs,labels=prepare(args)
        self.assertEqual(len(qs),174)
        self.assertEqual(len(CASES),40)
        self.assertEqual(len(qs),len(labels))
        self.assertEqual(benchmark.kb.digest((*qs,*CASES[:28])),
                         "9c8d4f304e69c511393a42083590314e045a4680a904dd7275e0dda8b1293aa5")
        self.assertEqual([p for p in b if p.family not in ("technical","legacy_read")],
                         [p for p in c if p.family not in ("technical","legacy_read")])
        self.assertEqual({p.candidate_id for p in c if p.family=="technical"},set(tr.FIELDS))
        self.assertTrue(all(any(p.phrase==r["phrase"] and p.family=="legacy_read" for p in c) for r in k["excluded"]))

    def test_complete_benchmark_with_fake_embeddings(self):
        # Exercise the actual run() path, including tuple/list fixture merging,
        # both banks, report serialization and unchanged index verification.
        # Only model loading and embedding inference are substituted.
        from qbo_driver.qbo_aiml.multilingual_benchmark import REVISION, REQUIRED_FILES
        from qbo_driver.qbo_aiml.index_store import read_corpus
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/"index"
            generation="a"*32
            (root/generation).mkdir(parents=True)
            hashes,_=read_corpus(DATA)
            pointer=root/"current.json"
            manifest=root/generation/"manifest.json"
            pointer.write_text(json.dumps({"generation":generation}))
            manifest.write_text(json.dumps({"generation":generation,"corpus":hashes}))
            model_dir=Path(tmp)/"models--intfloat--multilingual-e5-small"/"snapshots"/REVISION
            model_dir.mkdir(parents=True)
            for name in REQUIRED_FILES:
                (model_dir/name).write_text("test fixture, not model weights")
            args=SimpleNamespace(data_dir=DATA,knowledge_dir=ROOT/"knowledge_v2"/"conversation",
                                 technical_dir=TECH,index_dir=root,candidate_dir=model_dir,batch_size=32)
            model=SimpleNamespace(config=SimpleNamespace(hidden_size=384))
            model.cpu=lambda: model
            model.eval=lambda: model
            transformers=SimpleNamespace(__version__="test",
                AutoModel=SimpleNamespace(from_pretrained=lambda *a,**kw:model),
                AutoTokenizer=SimpleNamespace(from_pretrained=lambda *a,**kw:SimpleNamespace(is_fast=True)))
            calls=[]
            def fake_encode(model,tokenizer,texts,batch_size):
                calls.append(list(texts))
                return {"mean":np.zeros((len(texts),384),dtype=np.float32)},0.0
            before=pointer.read_bytes(),manifest.read_bytes()
            with patch.dict(sys.modules,{"transformers":transformers,"torch":SimpleNamespace(__version__="test")}), \
                 patch.dict(os.environ,{}),patch.object(benchmark.kb,"encode_both",side_effect=fake_encode):
                report=benchmark.run(args)
            self.assertEqual(len(calls),2)
            self.assertEqual(len(calls[1]),214)
            self.assertEqual(calls[1][-40:],["query: "+c["query"] for c in CASES])
            self.assertEqual((report["regression_count"],report["heldout_count"]),(174,40))
            self.assertEqual(report["contract"]["total"],408)
            self.assertTrue(report["contract"]["passed"])
            for bank in ("baseline","candidate"):
                self.assertEqual(report[bank]["summary"]["all"]["cases"],214)
                self.assertEqual(len(report[bank]["cases"]),214)
                self.assertEqual([r["target_ids"] for r in report[bank]["cases"][-40:]],
                                 [[c["target"]] if c["target"] is not None else [] for c in CASES])
            self.assertEqual(len(report["comparison"]["cases"]),214)
            self.assertTrue(report["pointer_and_manifest_unchanged"])
            self.assertEqual((pointer.read_bytes(),manifest.read_bytes()),before)
            json.dumps(report,ensure_ascii=False,allow_nan=False)

    def alter(self,filename,modify):
        with tempfile.TemporaryDirectory() as tmp:
            folder=Path(tmp)
            for p in TECH.glob("*.json"): shutil.copy(p,folder/p.name)
            p=folder/filename
            content=json.loads(p.read_text())
            modify(content)
            p.write_text(json.dumps(content))
            with self.assertRaises(ValueError): tk.load_knowledge(folder,DATA)

    def test_unit_drift_rejected(self):
        self.alter("intents.json",lambda d:d["intents"][0].update(unit="A"))

    def test_wrong_source_rejected(self):
        self.alter("intents.json",lambda d:d["intents"][0].update(source="wrong"))

    def test_static_drift_rejected(self):
        self.alter("intents.json",lambda d:d["intents"][0].update(static=True))

    def test_type_drift_rejected(self):
        self.alter("intents.json",lambda d:d["intents"][0].update(minimum=False))

    def test_untracked_alias_rejected(self):
        self.alter("intents.json",lambda d:d["intents"][0]["phrases"].append("voltage surprise"))

    def test_quarantine_rejected_if_activated(self):
        self.alter("intents.json",lambda d:d["intents"][0]["phrases"].append("code status batterie"))

    def test_missing_ledger_entry_rejected(self):
        self.alter("migration.json",lambda d:d["sources"]["qa_battery_ch.json"]["entries"].pop("1"))

    def test_source_hash_rejected(self):
        self.alter("migration.json",lambda d:d["sources"]["qa_battery_ch.json"].update(sha256="0"*64))

    def test_new_get_row_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            dest=Path(tmp)
            for p in DATA.glob("qa_*.json"): shutil.copy(p,dest/p.name)
            row=json.loads((dest/"qa_battery_ch.json").read_text())[0]
            (dest/"qa_new.json").write_text(json.dumps([row]))
            with self.assertRaises(ValueError):tk.load_knowledge(TECH,dest)
