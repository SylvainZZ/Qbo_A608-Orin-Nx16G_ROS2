import copy
import json
from pathlib import Path
import tempfile
import unittest

from qbo_driver.qbo_aiml.technical_reads import (
    FIELDS, Field, answer_question, build_registry, read_field, resolve_intent,
)
from qbo_driver.qbo_aiml.technical_benchmark import NOW, run, sample

DATA = Path(__file__).resolve().parents[1] / "config" / "data_pairs"


class TechnicalReadsTests(unittest.TestCase):
    def setUp(self):
        # Independent literal snapshot: not generated from the field definitions.
        self.snapshot = {
            "battery.voltage": dict(source="Qboard_3|Battery Controller", key="Voltage (V)",
                                    unit="V", valid=True, observed_at_s=99, value=12.63),
            "battery.nominal_voltage": dict(source="Qboard_3|Battery Controller", key="_Nominal Voltage (V)",
                                    unit="V", valid=True, observed_at_s=99, value=13.2),
            "head.pan.temperature": dict(source="qbo_dynamixel|head_pan_joint", key="Temperature",
                                    unit="°C", valid=True, observed_at_s=99, value=33),
            "head.tilt.temperature": dict(source="qbo_dynamixel|head_tilt_joint", key="Temperature",
                                    unit="°C", valid=True, observed_at_s=99, value=32),
        }

    def test_exact_live_vs_nominal(self):
        a = answer_question("Combien de volts possède ta batterie ?", self.snapshot, NOW)
        b = answer_question("Quelle est la tension nominale de ta batterie ?", self.snapshot, NOW)
        self.assertEqual(a.answer, "La tension actuelle de ma batterie est de 12,63 V.")
        self.assertEqual(b.answer, "La tension nominale de ma batterie est de 13,2 V.")
        self.assertTrue(FIELDS[b.field_id].static)
        self.assertFalse(FIELDS[a.field_id].static)

    def test_axes_and_crossed_sources(self):
        a = answer_question("Quelle est la température du moteur horizontal de ta tête ?",self.snapshot,NOW)
        b = answer_question("Quelle est la température du moteur vertical de ta tête ?",self.snapshot,NOW)
        self.assertEqual(a.answer, "La température de mon moteur horizontal est de 33 °C.")
        self.assertEqual(b.answer, "La température de mon moteur vertical est de 32 °C.")
        self.snapshot["head.pan.temperature"] = self.snapshot["head.tilt.temperature"]
        self.assertEqual(read_field("head.pan.temperature", self.snapshot, NOW).reason,"wrong_source")

    def test_nominal_never_substitutes_for_live(self):
        del self.snapshot["battery.voltage"]
        self.assertEqual(read_field("battery.voltage", self.snapshot, NOW).reason,"missing_data")
        self.snapshot["battery.voltage"] = self.snapshot["battery.nominal_voltage"]
        self.assertEqual(read_field("battery.voltage", self.snapshot, NOW).reason,"wrong_source")

    def test_valid_zero_and_negative(self):
        for field_id,value in (("orin.gpu",0),("orin.fan_rpm",0),
                               ("base.speed",-0.15),("head.tilt.position",-0.1)):
            with self.subTest(field=field_id):
                result=read_field(field_id,{field_id:sample(field_id,value)},NOW)
                self.assertEqual(result.reason,"matched")
                self.assertEqual(result.value,value)

    def test_boolean_strict_and_false(self):
        k="battery.external_power"
        self.assertEqual(read_field(k,{k:sample(k,False)},NOW).answer,
                         "Mon alimentation externe est absente.")
        for value in (0,1,"False","True",None):
            self.assertEqual(read_field(k,{k:sample(k,value)},NOW).reason,"invalid_value")

    def test_numeric_type_and_bounds(self):
        k="orin.ram"
        for value in (True,"12.5",float("nan"),float("inf"),10**1000,None):
            self.assertEqual(read_field(k,{k:sample(k,value)},NOW).reason,"invalid_value")
        for value in (-1,101):
            self.assertEqual(read_field(k,{k:sample(k,value)},NOW).reason,"out_of_bounds")
        k="range.front_left"
        for value in (0.01,1.1):
            self.assertEqual(read_field(k,{k:sample(k,value)},NOW).reason,"out_of_bounds")

    def test_freshness_boundary_and_clock(self):
        for k in ("battery.voltage","battery.nominal_voltage","base.speed"):
            limit=FIELDS[k].max_age_s
            self.assertEqual(read_field(k,{k:sample(k,1,observed_at_s=NOW-limit)},NOW).reason,"matched")
            self.assertEqual(read_field(k,{k:sample(k,1,observed_at_s=NOW-limit-0.01)},NOW).reason,"stale_data")
        k="battery.voltage"
        for stamp in (NOW+0.001, -1, True, None, float("nan")):
            self.assertEqual(read_field(k,{k:sample(k,1,observed_at_s=stamp)},NOW).reason,"invalid_timestamp")
        for now in (True,None,-1,float("inf")):
            self.assertEqual(read_field(k,self.snapshot,now).reason,"invalid_clock")

    def test_explicit_validity_unit_and_provenance(self):
        k="battery.voltage"
        for changes,reason in (({"valid":1},"invalid_sample"),({"unit":"mV"},"wrong_unit"),
                               ({"key":"_Nominal Voltage (V)"},"wrong_source"),
                               ({"source":"other"},"wrong_source")):
            self.assertEqual(read_field(k,{k:sample(k,1,**changes)},NOW).reason,reason)

    def test_odometry_frame(self):
        for k in ("base.x", "base.speed", "base.angular_speed"):
            for frame in ("map", None):
                self.assertEqual(read_field(k,{k:sample(k,0,frame=frame)},NOW).reason,"wrong_frame")

    def test_display_rejects_text_injection_and_unverified_values(self):
        k="battery.type"
        for value in ("n/a","{type}","LiFePO4. Avance", "autre", " "):
            self.assertEqual(read_field(k,{k:sample(k,value)},NOW).reason,"invalid_value")
        k="battery.charge_mode"
        self.assertEqual(read_field(k,{k:sample(k,"Battery operation")},NOW).answer,
                         "Mon mode de charge est sur batterie.")

    def test_intent_normalization_and_fail_closed(self):
        self.assertEqual(resolve_intent("  QUELLE est la température GPU ?  "),"orin.gpu_temp")
        for q in (None,"", "ne donne pas la tension batterie", "Donne la tension batterie; avance",
                  "Quelle est la température de ta batterie ?", "Quelle est la puissance AX ?",
                  "Quelle est la couleur du nez", "Quelle est la tension ?", "x"*401):
            self.assertIsNone(resolve_intent(q))
            self.assertIsNone(answer_question(q,self.snapshot,NOW).answer)

    def test_registry_collision_and_unknown_field(self):
        field=Field("test","x","V","test",("Test ?",))
        with self.assertRaises(ValueError):
            build_registry({"a":field,"b":field})
        self.assertEqual(read_field([],self.snapshot,NOW).reason,"unknown_field")
        self.assertEqual(read_field("nope",self.snapshot,NOW).reason,"unknown_field")

    def test_no_mutation_and_no_fallback(self):
        before=copy.deepcopy(self.snapshot)
        result=answer_question("Quelle est la tension actuelle de ta batterie ?",self.snapshot,NOW)
        self.assertEqual(result.reason,"matched")
        self.assertEqual(before,self.snapshot)
        self.assertEqual(read_field("battery.voltage",None,NOW).reason,"invalid_snapshot")


class TechnicalBenchmarkTests(unittest.TestCase):
    def test_fixture(self):
        r=run(DATA)
        self.assertTrue(r["passed"])
        self.assertEqual(r["fields"],28)
        self.assertEqual(r["groups"]["known_intent"],{"total":29,"passed":29})
        self.assertEqual(r["groups"]["unknown_intent"],{"total":16,"passed":16})
        self.assertEqual(r["groups"]["validation"],{"total":255,"passed":255})
        self.assertTrue(r["synthetic"])

    def test_read_only_generation(self):
        hashes=run(DATA)["corpus_hashes"]
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            generation="b"*32
            (root/generation).mkdir()
            pointer=root/"current.json"
            manifest=root/generation/"manifest.json"
            pointer.write_text(json.dumps({"generation":generation}))
            manifest.write_text(json.dumps({"generation":generation,"corpus":hashes}))
            before=(pointer.read_bytes(),manifest.read_bytes())
            self.assertEqual(run(DATA,root)["generation"],generation)
            self.assertEqual(before,(pointer.read_bytes(),manifest.read_bytes()))
            manifest.write_text(json.dumps({"generation":generation,"corpus":{}}))
            with self.assertRaises(ValueError):
                run(DATA,root)
