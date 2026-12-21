from copy import deepcopy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.knowledge_benchmark import (
    validate_heldout, project_columns, evaluate, compare, knowledge_hashes, digest, NEW_CASES)
from qbo_driver.qbo_aiml.knowledge_v2 import load_knowledge, replace_dialog, canonical_targets
from qbo_driver.qbo_aiml.routing_cases import CASES as DESIGN
from qbo_driver.qbo_aiml.selection_cases import CASES as VALIDATION
from qbo_driver.qbo_aiml.semantic_routing import catalog, label_targets, Passage

ROOT=Path(__file__).resolve().parents[1]
DATA=ROOT/"config"/"data_pairs"
KNOWLEDGE=ROOT/"config"/"knowledge_v2"/"conversation"

class KnowledgeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.knowledge=load_knowledge(KNOWLEDGE,DATA)
        cls.legacy=catalog(read_corpus(DATA)[1])
        cls.new=replace_dialog(cls.legacy,cls.knowledge)

    def test_complete_source_accounting(self):
        s=self.knowledge["summary"]
        self.assertEqual((s["legacy_entries"],s["intents"],s["source_variants"]),(116,95,348))
        self.assertEqual((s["mapped_variants"],s["excluded_variants"],s["unique_questions"]),(339,9,320))
        self.assertEqual(s["source_variants"],s["unique_questions"]+s["merged_duplicate_variants"]+s["excluded_variants"])
        self.assertEqual(s["response_variants"],190)

    def test_canonical_identity_and_distinctions(self):
        owner=self.knowledge["owner"]
        def f(q):
            return owner[normalize(q)]
        self.assertEqual(f("Qui es-tu ?"),f("C'est quoi ton nom ?"))
        self.assertNotEqual(f("Tu aimes les animaux ?"),f("Tu observes les animaux ?"))
        self.assertNotEqual(f("Tu comprends les émotions ?"),f("Tu as des émotions ?"))
        self.assertNotEqual(f("Tu as une tête ?"),f("Comment tu vois le monde ?"))
        self.assertNotEqual(f("Tu aimes la musique ?"),f("Tu sais chanter ?"))
        self.assertNotEqual(f("Tu es fiable ?"),f("Tu peux garder un secret ?"))

    def test_conversation_groups(self):
        o=self.knowledge["owner"]
        self.assertEqual(o[normalize("tu apprends encore")],o[normalize("Tu aimes apprendre ?")])
        self.assertEqual(o[normalize("Tu réfléchis parfois ?")],o[normalize("Tu es réfléchi ?")])
        self.assertEqual(o[normalize("Tu veux jouer ?")],o[normalize("On fait un jeu ?")])

    def test_quarantined_commands_are_not_indexed(self):
        self.assertEqual(len([v for v in self.knowledge["excluded"] if v["target"]=="!physical_or_audio_action"]),2)
        for q in ("chante une chanson","montre une danse","Essaye de deviner."):
            self.assertNotIn(normalize(q),self.knowledge["owner"])

    def test_static_contract_and_no_runtime_claim(self):
        for fid,v in self.knowledge["intents"].items():
            self.assertEqual(v["response_contract"],"static_dialog_only")
            self.assertEqual(len(v["response_variants"]),2)
        self.assertTrue(all("confidentialité" in a or "secret" in a for a in self.knowledge["intents"]["conversation.privacy"]["response_variants"]))

    def test_preserve_non_dialog_exactly(self):
        def non_dialog(b):
            return [p for p in b if not (p.family=="conversation" and p.domain=="dialog")]
        self.assertEqual(non_dialog(self.legacy),non_dialog(self.new))
        self.assertEqual((len(self.legacy),len(self.new),len({p.candidate_id for p in self.new})),(690,662,208))

    def test_same_passage_scores(self):
        indexes=project_columns(self.legacy,self.new)
        for p,i in zip(self.new,indexes):
            self.assertEqual(p.phrase,self.legacy[i].phrase)
        with self.assertRaises(ValueError):
            project_columns(self.legacy,[Passage("conversation.x","conversation","dialog","new text not found")])

    def test_prior_labels_are_preserved_or_explicitly_mapped(self):
        cases=DESIGN+VALIDATION
        old=label_targets(cases,self.legacy)
        new=canonical_targets(cases,self.knowledge,old)
        ids={p.candidate_id for p in self.new}
        self.assertEqual(len(new),138)
        for c,a,b in zip(cases,old,new):
            self.assertTrue(b<=ids)
            if c["family"]=="conversation":
                self.assertEqual(b,{self.knowledge["owner"][normalize(c["target"])]})
            else:
                self.assertEqual(a,b)

    def test_new_fixture_frozen_and_disjoint(self):
        targets=validate_heldout(self.legacy,self.new,self.knowledge)
        self.assertEqual(len(targets),36)
        self.assertEqual(sum(bool(x) for x in targets),20)
        self.assertEqual(digest(NEW_CASES),"45599968647efdb36c0179130a52da4f20308c20e10a4ef938513c55335134c9")

    def test_invalid_migration_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for f in ("intents.json","migration.json"):
                (root/f).write_bytes((KNOWLEDGE/f).read_bytes())
            manifest=json.loads((root/"migration.json").read_text())
            manifest["sources"]["qa_conversation1.json"]["variant_targets"][0][0]="conversation.nonexistent"
            (root/"migration.json").write_text(json.dumps(manifest))
            with self.assertRaises(ValueError):
                load_knowledge(root,DATA)

    def test_duplicate_and_unknown_phrase_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            (root/"migration.json").write_bytes((KNOWLEDGE/"migration.json").read_bytes())
            source=json.loads((KNOWLEDGE/"intents.json").read_text())
            for q in ("Qui es-tu ?", "New unknown query"):
                altered=deepcopy(source)
                altered["intents"][1]["question_variants"].append(q)
                (root/"intents.json").write_text(json.dumps(altered))
                with self.assertRaises(ValueError):
                    load_knowledge(root,DATA)

    def test_source_hash_guard(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            for f in DATA.glob("qa_conversation*.json"):
                (root/f.name).write_bytes(f.read_bytes())
            p=root/"qa_conversation1.json"
            p.write_bytes(p.read_bytes()+b" ")
            with self.assertRaises(ValueError):
                load_knowledge(KNOWLEDGE,root)

    def test_pair_outcome_reports_id_and_rank(self):
        b=(Passage("conversation.learning","conversation","dialog","Tu aimes apprendre ?"),
           Passage("conversation.other","conversation","dialog","Tu es patient ?"))
        c=[dict(query="Tu découvres de nouvelles connaissances ?",group="conversation",family="conversation",target="conversation.learning")]
        good=evaluate(c,b,np.array([[.91,.80]]),[{"conversation.learning"}])
        ambiguous=evaluate(c,b,np.array([[.91,.90]]),[{"conversation.learning"}])
        self.assertEqual(good["cases"][0]["outcome"],"correct_selection")
        self.assertEqual(compare(ambiguous,good)["counts"],{"abstained_positive -> correct_selection":1})
        self.assertNotIn("answer",good["cases"][0]["selection"])

    def test_read_only(self):
        original=read_corpus(DATA)[0]
        migrated=knowledge_hashes(KNOWLEDGE)
        load_knowledge(KNOWLEDGE,DATA)
        self.assertEqual(read_corpus(DATA)[0],original)
        self.assertEqual(knowledge_hashes(KNOWLEDGE),migrated)

if __name__=="__main__":
    unittest.main()
