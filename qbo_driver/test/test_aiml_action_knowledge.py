import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from qbo_driver.qbo_aiml.action_knowledge import ActionKnowledge, ActionProposal, SET_COLOR, TEST_LEDS
from qbo_driver.qbo_aiml.action_knowledge_benchmark import run, POSITIVE, NEGATIVE

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "config/knowledge_v2/actions"
CORPUS = ROOT / "config/data_pairs"
SOURCE = ROOT.parent
if not (SOURCE / "qbo_msgs/msg/Nose.msg").exists():
    SOURCE /= "diag_sources"


class ActionKnowledgeTests(unittest.TestCase):
    def setUp(self):
        self.r = ActionKnowledge(DATA)

    def test_source_provenance(self):
        self.r.verify_sources(SOURCE)

    def test_migration_complete(self):
        ledger = self.r.verify_migration(CORPUS)
        self.assertEqual(len(ledger), 77)
        self.assertEqual(sum(bool(x["target"]) for x in ledger), 40)

    def test_positive(self):
        for phrase, target, color in POSITIVE:
            with self.subTest(phrase=phrase):
                self.assertEqual(self.r.resolve(phrase), ActionProposal(target,color))

    def test_negative(self):
        for phrase in NEGATIVE:
            with self.subTest(phrase=phrase):
                self.assertIsNone(self.r.resolve(phrase))

    def test_color_enum(self):
        for phrase,color in zip(("rouge","bleu","violet","vert","jaune","magenta","blanc"),
                                ("red","blue","violet","green","yellow","magenta","white")):
            self.assertEqual(self.r.resolve("mets ton nez en "+phrase).color,color)

    def test_off_not_color_template(self):
        self.assertIsNone(self.r.resolve("mets ton nez en éteint"))
        self.assertEqual(self.r.resolve("éteins le nez").color,"off")

    def test_proposal_not_execution(self):
        for phrase in ("mets le nez en jaune","teste la led du nez"):
            d=self.r.resolve(phrase).as_dict()
            self.assertFalse(d["authorized"])
            self.assertFalse(d["executed"])
            self.assertIsNone(d["response"])
            self.assertEqual(d["status"],"blocked_pending_qboard2_audit")
            self.assertEqual(set(d),{"action_id","arguments","status","authorized","executed","response"})

    def test_case_accents(self):
        self.assertEqual(self.r.resolve("  ÉTEINS  LE NEZ ! "),ActionProposal(SET_COLOR,"off"))

    def test_no_context_override(self):
        with self.assertRaises(TypeError):
            self.r.resolve("mets le nez en jaune", authorized=True)

    def test_conflicting_phrases(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=json.loads((DATA/"intents.json").read_text())
            d["test_leds"].append("mets le nez en jaune")
            (Path(tmp)/"intents.json").write_text(json.dumps(d))
            with self.assertRaises(ValueError): ActionKnowledge(tmp)

    def test_unknown_color_registry(self):
        with tempfile.TemporaryDirectory() as tmp:
            d=json.loads((DATA/"intents.json").read_text())
            d["set_color"]["fixed"].append(dict(phrase="mets le nez en orange",color="orange"))
            (Path(tmp)/"intents.json").write_text(json.dumps(d))
            with self.assertRaises(ValueError): ActionKnowledge(tmp)

    def test_source_drift(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in self.r.sources:
                p=Path(tmp)/name;p.parent.mkdir(parents=True,exist_ok=True)
                p.write_text((SOURCE/name).read_text()+"\nchanged\n")
            with self.assertRaises(ValueError): self.r.verify_sources(tmp)

    def test_missing_ledger_entry(self):
        with tempfile.TemporaryDirectory() as tmp:
            for name in ("intents.json","migration.json"):
                d=json.loads((DATA/name).read_text())
                if name=="migration.json":d["variants"].pop()
                (Path(tmp)/name).write_text(json.dumps(d))
            with self.assertRaises(ValueError): ActionKnowledge(tmp).verify_migration(CORPUS)

    def test_full_benchmark(self):
        report=run(SimpleNamespace(knowledge_dir=DATA,data_dir=CORPUS,source_root=SOURCE))
        self.assertEqual(report["total"],report["passed"])
        self.assertEqual(report["total"],835)
        self.assertTrue(report["coverage_ok"])
        self.assertEqual(report["covered_phrases"],105)
        self.assertEqual(report["missing_phrases"],[])
        self.assertEqual(report["unexpected_phrases"],[])
