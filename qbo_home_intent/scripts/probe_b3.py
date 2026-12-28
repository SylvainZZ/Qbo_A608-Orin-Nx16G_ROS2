#!/usr/bin/env python3
"""B3 offline reference/grammar probe. No ROS graph, network or HA access.

Default uses installed ROS interfaces. --stub-ros runs pure Python doubles.
--private-check audits local private resources with sanitized output only.
"""
from pathlib import Path
import sys
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "qbo_home_intent"))
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.reference import ReferenceError, load_actions, load_mapping
from qbo_home_intent.normalizer import normalize

if "--private-check" in sys.argv:
    if sys.argv[1:] != ["--private-check"]:
        sys.exit("Use --private-check alone")
    report = check_references()
    for name, result in report.items():
        print(f"{name}: {result}")
    count = sum(value == "PASS" for value in report.values())
    print(f"B3 PRIVATE {'PASS' if count == len(report) else 'FAIL'}: {count}/{len(report)}")
    sys.exit(0 if count == len(report) else 1)

# Reuse B1's message doubles when requested, not its tests.
from probe_b1 import (STUB, Time, HomeIntent, HomeParameter, IntentResult,
                      ParseHomeCommand, ExecuteHomeIntent, HomeIntentNode, HomeExecutor,
                      SlotExtractor, HomeResolver, IntentValidator,
                      ResponseBuilder, DialogueContextManager)

EXAMPLES = ROOT / "qbo_home_intent" / "config"


class B3Tests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.paths = {
            "config/actions.yaml": EXAMPLES / "actions.example.yaml",
            "config/areas.yaml": self.fixture("areas", {"areas": {
                "alpha": {"aliases": ["pièce alpha", "pièce 2"]},
                "beta": {"aliases": ["pièce bêta"]},
            }}),
            "config/aliases.yaml": self.fixture("aliases", {
                "devices": {
                    "luminaire": {"device_class": "light", "aliases": ["lampe"]},
                    "spot": {"device_class": "light", "entity_id": "light.example_a", "aliases": ["spot"]},
                    "autre": {"device_class": "light", "entity_id": "light.example_b", "aliases": ["seconde lampe"]},
                    "volet": {"device_class": "cover", "entity_id": "cover.example", "aliases": ["volet"]},
                    "thermostat": {"device_class": "climate", "entity_id": "climate.example", "aliases": ["thermostat"]},
                    "selecteur": {"device_class": "select", "entity_id": "select.example", "aliases": ["sélecteur"]},
                    "interrupteur": {"device_class": "switch", "entity_id": "switch.example", "aliases": ["interrupteur"]},
                },
                "sensors": {"thermo": {"entity_id": "sensor.temp", "aliases": ["thermomètre"]},
                            "puis": {"entity_id": "sensor.power", "aliases": ["wattmètre"]},
                            "energie": {"entity_id": "sensor.energy", "aliases": ["compteur"]}},
            }),
            "knowledge/home_objects.yaml": self.fixture("objects", {"objects": [
                {"entity_id": entity, "device_class": kind, "area": area, "label": label}
                for entity, kind, area, label in [
                    ("light.example_a", "light", "alpha", "Spot principal"),
                    ("light.example_b", "light", "beta", "Lampe secondaire"),
                    ("cover.example", "cover", "alpha", "Volet exemple"),
                    ("climate.example", "climate", "alpha", "Thermostat exemple"),
                    ("select.example", "select", "alpha", "Sélecteur exemple"),
                    ("switch.example", "switch", "alpha", "Interrupteur exemple"),
                    ("sensor.temp", "temperature", "alpha", "Thermomètre exemple"),
                    ("sensor.power", "power", "alpha", "Wattmètre exemple"),
                    ("sensor.energy", "energy", "alpha", "Compteur exemple"),
                ]]}),
            "knowledge/virtual_objects.yaml": self.fixture("virtual", {"virtual_objects": []}),
            "config/capabilities.yaml": EXAMPLES / "capabilities.example.yaml",
            "config/safety.yaml": self.fixture("safety", {
                "risk_levels": {0: {"requires_confirmation": False}, 2: {"requires_confirmation": True},
                                3: {"requires_confirmation": False}},
                "rules": [
                    {"domain": "cover", "risk_level": 0},
                    {"domain": "cover", "action": "set_position", "risk_level": 2,
                     "condition": {"parameter": "position", "operator": ">", "value": 80}},
                    {"domain": "cover", "risk_level": 3},
                ]}),
        }
        resolver = HomeResolver(self.paths["knowledge/home_objects.yaml"], self.paths["knowledge/virtual_objects.yaml"])
        self.validator = IntentValidator(self.paths["config/capabilities.yaml"], self.paths["config/safety.yaml"])
        self.executor = object.__new__(HomeExecutor)
        self.executor._execute_read = Mock(return_value=(True, "Mesure fictive.", "MOCK"))
        self.node = SimpleNamespace(
            _extractor=SlotExtractor(self.paths["config/actions.yaml"], self.paths["config/areas.yaml"],
                                     self.paths["config/aliases.yaml"], objects=resolver.objects),
            _resolver=resolver, _validator=self.validator, _response=ResponseBuilder(),
            _context=DialogueContextManager(), _executor=Mock(wraps=self.executor),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
            get_logger=lambda: Mock(),
        )
        for name in ("_parse", "_resolve", "_build_status_result", "_refusal", "_execute",
                     "_handle_parse", "_handle_resolve", "_handle_execute"):
            setattr(self.node, name, MethodType(getattr(HomeIntentNode, name), self.node))

    def fixture(self, name, data):
        path = self.root / (name + ".yaml")
        path.write_text(yaml.safe_dump(data, allow_unicode=True), encoding="utf-8")
        return path

    def parse(self, phrase, execute=False):
        result = self.node._handle_parse(ParseHomeCommand.Request(
            text=phrase, session_id="b3", resolve=True, execute=execute), ParseHomeCommand.Response())
        self.assertFalse(result.error_message)
        return result

    def resolved(self, phrase, action, entity, params=None):
        response = self.parse(phrase)
        intent = response.intent
        self.assertEqual(intent.status, HomeIntent.STATUS_RESOLVED, (phrase, intent.reason_code))
        self.assertEqual(intent.action, action)
        self.assertEqual(intent.target.entity_id, entity)
        self.assertEqual({p.name: (p.value, p.unit) for p in intent.parameters}, params or {})
        self.assertFalse(response.result.success)
        self.node._executor.execute.assert_not_called()
        return intent

    def refused(self, phrase, reason=None):
        response = self.parse(phrase, execute=True)
        self.assertFalse(response.success, phrase)
        self.assertIn(response.intent.status, (HomeIntent.STATUS_REJECTED, HomeIntent.STATUS_NEEDS_CLARIFICATION))
        if reason:
            self.assertEqual(response.intent.reason_code, reason, phrase)
        self.assertFalse(response.result.affected_entities)
        self.node._executor.execute.assert_not_called()
        self.executor._execute_read.assert_not_called()

    def test_normalization(self):
        self.assertEqual(normalize("Règle l’équipement à −2,5 °C !"), "regle le equipement a -2.5 °c")

    def test_decimal_temperature(self):
        self.resolved("Règle la température thermostat à 21,5 °C", "set_temperature",
                      "climate.example", {"temperature": ("21.5", "°C")})

    def test_shared_verb_light(self):
        self.resolved("mets à 40% spot", "set_brightness", "light.example_a",
                      {"brightness_pct": ("40", "%")})

    def test_shared_verb_cover(self):
        self.resolved("mets à 40 pour cent volet",
                      "set_position", "cover.example", {"position": ("40", "%")})

    def test_shared_verb_ambiguous(self):
        self.refused("mets à 40 % pièce alpha", "ACTION_AMBIGUOUS")

    def test_shared_stop_cover(self):
        self.resolved("arrête volet", "stop", "cover.example")

    def test_shared_stop_switch(self):
        self.resolved("arrête interrupteur", "turn_off", "switch.example")

    def test_cancel(self):
        self.refused("annule allume spot", "CANCELLED")

    def test_query_state_question(self):
        self.resolved("est-ce que le spot est allumé ?", "read_state", "light.example_a")

    def test_control_question_conflict(self):
        self.refused("est-ce que allume spot", "QUERY_CONTROL_CONFLICT")
        self.refused("allume spot ?", "QUERY_CONTROL_CONFLICT")

    def test_negated_command(self):
        self.refused("n’allume pas le spot", "NEGATED_OR_EXCLUDED")

    def test_multiple_actions(self):
        self.refused("allume et éteins le spot", "MULTIPLE_ACTIONS")
        self.refused("allume le spot et ferme le volet", "TARGET_AMBIGUOUS")

    def test_multiple_targets(self):
        self.refused("allume spot seconde lampe", "TARGET_AMBIGUOUS")

    def test_multiple_areas(self):
        self.refused("allume lampe pièce alpha pièce bêta", "AREA_AMBIGUOUS")

    def test_conditional_or_future(self):
        for phrase in ("allume spot demain", "allume spot si besoin", "allume tous les spots"):
            self.refused(phrase, "COMPOUND_OR_CONDITIONAL")

    def test_no_target(self):
        self.refused("allume", "TARGET_MISSING")

    def test_area_not_a_device(self):
        self.refused("allume pièce alpha", "TARGET_TYPE_MISSING")

    def test_no_substring_match(self):
        self.refused("allume spotter", "UNRECOGNIZED_WORDS")

    def test_unknown_modifier_not_ignored(self):
        self.refused("allume spot extérieur", "UNRECOGNIZED_WORDS")

    def test_alias_shared_across_areas(self):
        self.node._extractor._device_map["balise"] = {
            ("light.example_a", "light"), ("light.example_b", "light")}
        self.refused("allume balise", "TARGET_AMBIGUOUS")
        self.resolved("allume balise pièce bêta", "turn_on", "light.example_b")

    def test_generic_alias_not_narrowed_by_object_alias(self):
        self.node._extractor._device_map["lampe"].add(("light.example_a", "light"))
        self.resolved("allume lampe pièce bêta", "turn_on", "light.example_b")

    def test_exact_area_class(self):
        self.resolved("allume la lampe pièce bêta", "turn_on", "light.example_b")

    def test_area_and_entity_conflict(self):
        self.refused("allume spot pièce bêta", "TARGET_NOT_FOUND_OR_CONFLICT")

    def test_inventory_label(self):
        self.resolved("allume spot principal", "turn_on", "light.example_a")

    def test_explicit_entity(self):
        self.resolved("allume light.example_a", "turn_on", "light.example_a")

    def test_unknown_name_does_not_fallback(self):
        self.assertEqual(self.node._resolver.resolve(area="alpha", name="inconnu"), [])

    def test_numeric_area_alias(self):
        self.resolved("mets à 40 % volet pièce 2", "set_position", "cover.example",
                      {"position": ("40", "%")})

    def test_temperature_query(self):
        self.resolved("quelle température pièce alpha", "read_temperature", "sensor.temp")

    def test_power_query(self):
        self.resolved("quelle puissance wattmètre", "read_power", "sensor.power")

    def test_energy_query(self):
        self.resolved("quelle énergie compteur", "read_energy", "sensor.energy")

    def test_quantity_conflict(self):
        self.refused("quelle puissance thermomètre", "CAPABILITY_REJECTED")

    def test_missing_value(self):
        self.refused("mets à spot", "VALUE_MISSING_OR_MULTIPLE")

    def test_multiple_values(self):
        self.refused("mets à 40 60 spot", "VALUE_MISSING_OR_MULTIPLE")

    def test_wrong_unit(self):
        self.refused("mets à 40 °C spot", "UNIT_MISMATCH")
        self.refused("chauffe à 20 % thermostat", "UNIT_MISMATCH")
        self.refused("mets à 40 watts spot", "UNRECOGNIZED_WORDS")

    def test_temperature_bounds(self):
        self.refused("chauffe à -4 °C thermostat", "CAPABILITY_VALUE_REJECTED")
        self.refused("chauffe à 31 °C thermostat", "CAPABILITY_VALUE_REJECTED")

    def test_percent_bounds(self):
        self.refused("mets à 101 % spot", "INVALID_PARAMETERS")
        self.refused("mets à -1 % volet", "INVALID_PARAMETERS")

    def test_strict_option_canonical(self):
        self.resolved("passe en mode éco sélecteur", "select_option", "select.example",
                      {"option": ("Eco", "")})
        self.resolved("passe en mode hors gel sélecteur", "select_option", "select.example",
                      {"option": ("Hors gel", "")})

    def test_unknown_option(self):
        self.refused("passe en mode inconnu sélecteur", "CAPABILITY_VALUE_REJECTED")

    def test_exact_color(self):
        self.resolved("passe en blue spot", "set_color", "light.example_a", {"color_name": ("blue", "")})
        self.refused("passe en inconnu spot", "CAPABILITY_VALUE_REJECTED")

    def test_dimmer_must_be_declared(self):
        self.validator._capabilities["light"]["supports_dimmer"] = False
        self.refused("mets à 40 % spot", "CAPABILITY_VALUE_REJECTED")

    def test_temperature_bounds_required(self):
        del self.validator._capabilities["climate"]["temperature_range"]
        self.refused("chauffe à 20 °C thermostat", "CAPABILITY_VALUE_REJECTED")

    def test_strongest_risk_wins(self):
        intent = self.resolved("mets à 81 % volet", "set_position", "cover.example",
                               {"position": ("81", "%")})
        self.assertTrue(intent.confirmation_required)
        self.assertEqual(intent.risk_level, 2)
        other = self.resolved("mets à 80 % volet", "set_position", "cover.example",
                              {"position": ("80", "%")})
        self.assertFalse(other.confirmation_required)

    def test_forged_unit_refused(self):
        intent = self.resolved("mets à 40 % spot", "set_brightness", "light.example_a",
                               {"brightness_pct": ("40", "%")})
        intent.parameters[0].unit = "°C"
        result = self.node._handle_execute(ExecuteHomeIntent.Request(intent=intent, dry_run=True),
                                           ExecuteHomeIntent.Response())
        self.assertEqual(result.result.error_code, "INTENT_MISMATCH")
        self.node._executor.execute.assert_not_called()

    def test_qualified_control_still_read_only(self):
        response = self.parse("mets à 40 % spot", execute=True)
        self.assertEqual(response.result.error_code, "READ_ONLY")
        self.node._executor.execute.assert_not_called()

    def test_valid_read_simulated_backend(self):
        response = self.parse("quelle température pièce alpha", execute=True)
        self.assertTrue(response.result.success)
        self.executor._execute_read.assert_called_once()

    def test_yes_is_not_authorization(self):
        self.parse("mets à 81 % volet")
        self.refused("oui", "ACTION_UNKNOWN")

    def test_duplicate_yaml_key(self):
        path = self.root / "bad.yaml"
        path.write_text("query:\n  fictif: 1\n  fictif: 2\n", encoding="utf-8")
        with self.assertRaisesRegex(ReferenceError, r"^YAML_DUPLICATE_KEY line=3$"):
            load_mapping(path)

    def test_yaml_merge_refused(self):
        path = self.root / "bad.yaml"
        path.write_text("a: &a {b: 1}\nc: {<<: *a}\n", encoding="utf-8")
        with self.assertRaisesRegex(ReferenceError, "YAML_MERGE_UNSUPPORTED"):
            load_mapping(path)

    def test_wrong_action_family(self):
        path = self.fixture("bad", {"control": {}, "query": {"turn_on": {"verbs": ["allume"]}}})
        with self.assertRaisesRegex(ReferenceError, "ACTION_WRONG_FAMILY_OR_UNKNOWN"):
            load_actions(path)

    def test_action_family_collision(self):
        path = self.fixture("bad", {"control": {"turn_on": {"verbs": ["exemple"]}},
                                    "query": {"read_state": {"verbs": ["exemple"]}}})
        with self.assertRaisesRegex(ReferenceError, "ACTION_FAMILY_COLLISION"):
            load_actions(path)

    def test_duplicate_inventory_entity(self):
        duplicate = self.fixture("duplicate", {"virtual_objects": list(self.node._resolver.objects)})
        with self.assertRaisesRegex(ReferenceError, "OBJECT_ENTITY_DUPLICATE"):
            HomeResolver(self.paths["knowledge/home_objects.yaml"], duplicate)

    def test_bad_risk_condition(self):
        path = self.fixture("bad", {"risk_levels": {0: {"requires_confirmation": False}},
            "rules": [{"risk_level": 0, "condition": {"parameter": "position", "operator": "?", "value": 80}}]})
        with self.assertRaisesRegex(ReferenceError, "RISK_CONDITION_INVALID"):
            IntentValidator(self.paths["config/capabilities.yaml"], path)

    def test_all_public_templates(self):
        def example(relative):
            path = Path(relative)
            return ROOT / "qbo_home_intent" / path.parent / (path.stem + ".example.yaml")
        report = check_references(example)
        self.assertTrue(all(v == "PASS" for v in report.values()), report)

    def test_missing_default_risk(self):
        path = self.fixture("bad", {"risk_levels": {2: {"requires_confirmation": True}}, "rules": []})
        with self.assertRaisesRegex(ReferenceError, "RISK_DEFAULT_MISSING"):
            IntentValidator(self.paths["config/capabilities.yaml"], path)

    def test_public_examples_and_cross_references(self):
        result = check_references(self.paths.__getitem__)
        self.assertTrue(all(v == "PASS" for v in result.values()), result)

    def test_private_check_sanitized(self):
        path = self.root / "bad.yaml"
        path.write_text("private_marker_fixture: 0\nprivate_marker_fixture: 1\n", encoding="utf-8")
        self.paths["config/actions.yaml"] = path
        result = check_references(self.paths.__getitem__)
        self.assertEqual(result["actions.yaml"], "FAIL YAML_DUPLICATE_KEY line=2")
        self.assertNotIn("private_marker_fixture", str(result))
        self.assertEqual(result["cross references"], "FAIL PREREQUISITE")


if __name__ == "__main__":
    print("B3 — offline probe | " + ("STUB ROS (Python only)" if STUB else "installed ROS interfaces"))
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(B3Tests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    print(f"B3 {'PASS' if result.wasSuccessful() else 'FAIL'}: "
          f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
    sys.exit(0 if result.wasSuccessful() and result.testsRun else 1)
