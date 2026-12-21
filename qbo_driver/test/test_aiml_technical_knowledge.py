import json
from pathlib import Path
import shutil
import tempfile
from types import SimpleNamespace
import unittest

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
        self.assertEqual(len(CASES),28)
        self.assertEqual(len(qs),len(labels))
        self.assertEqual([p for p in b if p.family not in ("technical","legacy_read")],
                         [p for p in c if p.family not in ("technical","legacy_read")])
        self.assertEqual({p.candidate_id for p in c if p.family=="technical"},set(tr.FIELDS))
        self.assertTrue(all(any(p.phrase==r["phrase"] and p.family=="legacy_read" for p in c) for r in k["excluded"]))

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
