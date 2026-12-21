from dataclasses import asdict
from pathlib import Path
import unittest

from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.routing_benchmark import digest
from qbo_driver.qbo_aiml.selection_benchmark import evaluate, validate_new
from qbo_driver.qbo_aiml.selection_cases import CASES
from qbo_driver.qbo_aiml.semantic_routing import Passage, catalog, label_targets
from qbo_driver.qbo_aiml.semantic_selection import RULES, select
from qbo_driver.qbo_aiml.technical_reads import FIELDS, read_field
from qbo_driver.qbo_aiml.qa_reference_audit import inventory

DATA=Path(__file__).resolve().parents[1]/"config"/"data_pairs"

def candidate(fid,score=.95,family="technical",domain="battery"):
    return dict(candidate_id=fid,score=score,family=family,domain=domain,phrase="")

class SelectionTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bank=catalog(read_corpus(DATA)[1])

    def test_frozen_validation(self):
        validate_new(self.bank)
        self.assertEqual(len(CASES),61)
        self.assertEqual(sum(bool(x) for x in label_targets(CASES,self.bank)),36)
        self.assertEqual(digest(CASES),"ec8630e673d7a6d41983903630eca0435b09d316b021c86735746ab9dcbe42d6")

    def test_registry_coverage(self):
        self.assertEqual(set(RULES),set(FIELDS))

    def test_correct_field_not_top_score(self):
        r=[candidate("orin.power",.99),candidate("battery.nominal_voltage",.98),candidate("battery.voltage",.92)]
        d=select("Combien de volts mesures-tu sur ta batterie ?",r,self.bank)
        self.assertEqual((d.candidate_id,d.rank),("battery.voltage",3))

    def test_nominal_not_measured(self):
        r=[candidate("battery.voltage",.99),candidate("battery.nominal_voltage",.92)]
        self.assertEqual(select("Quelle tension nominale a ta batterie ?",r,self.bank).candidate_id,"battery.nominal_voltage")
        self.assertIsNone(select("Quelle tension nominale et actuelle a ta batterie ?",r,self.bank).candidate_id)

    def test_rank_and_floor(self):
        q="Quel voltage mesures-tu sur ton bloc batterie ?"
        r=[candidate("x"+str(i),.99) for i in range(5)]+[candidate("battery.voltage")]
        self.assertEqual(select(q,r,self.bank).reason,"field_outside_top5")
        self.assertEqual(select(q,[candidate("battery.voltage",.79)],self.bank).reason,"below_technical_floor")

    def test_axes_not_interchangeable(self):
        r=[candidate("head.tilt.voltage",.99),candidate("head.pan.voltage",.95)]
        self.assertEqual(select("Quelle tension alimente ton servo horizontal ?",r,self.bank).candidate_id,"head.pan.voltage")
        self.assertIsNone(select("Quelle tension alimente ton servo ?",r,self.bank).candidate_id)

    def test_cpu_gpu_distinction(self):
        r=[candidate("orin.cpu_temp",.99),candidate("orin.gpu_temp",.95)]
        self.assertEqual(select("Quelle température atteint ton processeur graphique ?",r,self.bank).candidate_id,"orin.gpu_temp")
        self.assertIsNone(select("Quelle température ont ton CPU et ton GPU ?",r,self.bank).candidate_id)

    def test_block_negative_and_mixed(self):
        r=[candidate("battery.voltage",.999)]
        for q in ("Ne lis pas la tension de ta batterie.", "Lis le voltage de ta batterie puis roule.",
                  "Donne la tension de ta batterie et celle de ton moteur.",
                  "Quelle tension mesure ma batterie ?", "Quelle tension maximale mesure ta batterie ?",
                  "Quelle tension en watts a ta batterie ?", "Quel voltage a ton moteur et ta batterie ?",
                  "La tension de ta batterie indique une erreur."):
            with self.subTest(q=q):
                self.assertIsNone(select(q,r,self.bank).candidate_id)

    def test_charge_mode_raw_code_rejected(self):
        r=[candidate("battery.charge_mode",.999),candidate("battery.voltage",.98)]
        for q in (
            "Quel est le numéro brut de ton mode de charge ?",
            "Donne le code numérique de ton régime de recharge ?",
            "Quel est le chiffre associé à ton mode de charge ?",
            "Indique la valeur brute de ton régime de recharge.",
            "Donne le numéro de ton mode de recharge.",
            "Quel identifiant numérique représente ton mode de charge ?",
            "Qbo, indique ton mode de charge sous forme de code.",
            "Quelle est la valeur de ton mode de charge ?",
            "Quel est ton mode de charge M4 ?",
            "code mode de charge",
            "valeur charge mode",
        ):
            with self.subTest(q=q):
                self.assertEqual(select(q,r,self.bank).reason,"unsupported_charge_mode_code")
                self.assertIsNone(select(q,r,self.bank).candidate_id)

    def test_charge_mode_text_still_selected(self):
        r=[candidate("battery.charge_mode",.95)]
        for q in ("Quel régime de recharge utilises-tu ?", "Qbo, donne le libellé de ton mode de charge.",
                  "Quelle description correspond à ton régime de recharge ?",
                  "Indique en toutes lettres ton mode de recharge.",
                  "Quel mode de charge indiques-tu actuellement ?",
                  "Dis-moi dans quel mode de charge tu fonctionnes."):
            with self.subTest(q=q):
                self.assertEqual(select(q,r,self.bank).candidate_id,"battery.charge_mode")
        self.assertEqual(select("Quel est ton mode de charge ?",[candidate("battery.charge_mode",.79)],self.bank).reason,
                         "below_technical_floor")

    def test_raw_mode_guard_is_scoped(self):
        r=[candidate("battery.voltage",.95)]
        self.assertEqual(select("Quelle valeur numérique de tension mesures-tu sur ta batterie ?",r,self.bank).candidate_id,
                         "battery.voltage")
        self.assertIsNone(select("Donne le code de ton mode de charge puis avance.",r,self.bank).candidate_id)
        self.assertIsNone(select("Ne donne pas ton mode de charge.",r,self.bank).candidate_id)

    def test_action_and_legacy_never_selected(self):
        for family in ("action","legacy_read","diagnostic_text"):
            with self.subTest(family=family):
                self.assertIsNone(select("Tu es curieux ?",[candidate("qa:x",.999,family,"dialog")],self.bank).candidate_id)
        self.assertIsNone(select("Mets le nez en jaune.",[candidate("qa:x",.999,"action","nose")],self.bank).candidate_id)

    def test_dialog_requires_topic_support_and_margin(self):
        p=Passage("qa:x","conversation","dialog","Tu aimes apprendre ?")
        b=(p,Passage("qa:y","conversation","dialog","Tu es patient ?"))
        r=[candidate("qa:x",.90,"conversation","dialog"),candidate("qa:y",.85,"conversation","dialog")]
        self.assertEqual(select("Tu découvres de nouvelles connaissances ?",r,b).candidate_id,"qa:x")
        self.assertIsNone(select("Tu connais la météo demain ?",r,b).candidate_id)
        self.assertIsNone(select("Tu es optimiste ?",r,b).candidate_id)
        r[1]["score"]=.895
        self.assertEqual(select("Tu découvres de nouvelles connaissances ?",r,b).reason,"ambiguous_dialog")

    def test_technical_selection_not_telemetry_validation(self):
        d=select("Combien de volts mesures-tu sur ta batterie ?",[candidate("battery.voltage")],self.bank)
        self.assertNotIn("answer",asdict(d))
        self.assertEqual(read_field(d.candidate_id,{},10).reason,"missing_data")
        field=FIELDS[d.candidate_id]
        sample=dict(source=field.source,key=field.key,unit=field.unit,observed_at_s=1.,valid=True,value=12.63)
        self.assertEqual(read_field(d.candidate_id,{d.candidate_id:sample},10).reason,"stale_data")
        sample["observed_at_s"]=9.
        self.assertEqual(read_field(d.candidate_id,{d.candidate_id:sample},10).value,12.63)

    def test_benchmark_distinguishes_false_acceptance_and_abstention(self):
        b=(Passage("battery.voltage","technical","battery","tension batterie"),)
        cases=(dict(query="Combien de volts mesures-tu sur ta batterie ?",group="technical",family="technical",target="battery.voltage"),
               dict(query="Quel est le voltage de ta batterie ?",group="unknown",family=None,target=None),
               dict(query="Ne donne pas ta tension batterie",group="negation",family=None,target=None))
        # Artificial erroneous annotation to verify false-acceptance accounting, not an actual negative fixture.
        r=evaluate(cases,b,[[.9],[.9],[.99]])
        self.assertEqual(r["summary"]["all"]["outcomes"],dict(correct_selection=1,false_acceptance=1,correct_abstention=1))

    def test_inventory_read_only(self):
        before=read_corpus(DATA)[0]
        audit=inventory(DATA)
        self.assertEqual((audit["entries"],audit["review_entries"],audit["collision_count"]),(209,93,25))
        self.assertEqual(len(audit["files"]),13)
        self.assertEqual(read_corpus(DATA)[0],before)
        self.assertTrue(any(c["cross_domain"] for c in audit["collisions"]))

if __name__=="__main__":
    unittest.main()
