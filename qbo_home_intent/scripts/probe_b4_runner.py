#!/usr/bin/env python3
"""Offline scenario-runner, legacy apostrophe and clean ROS shutdown regression tests."""
from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
from pathlib import Path
import sys
import tempfile
from types import ModuleType
import unittest
from unittest.mock import Mock, patch

import yaml

from probe_b1 import STUB, HomeIntent, IntentResult, ParseHomeCommand
from probe_b3 import B3Tests
from probe_b4_light import B4Tests
from qbo_home_intent import runner_tests as runner
from qbo_home_intent.normalizer import normalize
from qbo_home_intent.slot_extractor import SlotExtractor
from qbo_home_intent.reference import ReferenceError
from qbo_home_intent.response_builder import format_read_response
from qbo_ha_interfaces.msg import EntityState
from qbo_ha_interfaces.srv import GetEntityState

if STUB:
    module = ModuleType("rclpy.executors")
    module.MultiThreadedExecutor = Mock
    module.ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})
    sys.modules["rclpy.executors"] = module
from qbo_home_intent import main as home_main


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "scenario.yaml"
        self.b4 = B4Tests()
        self.b4.setUp()
        self.addCleanup(self.b4.doCleanups)
        self.fixture = self.b4.fixture
        self.expected = {
            "intent_type": "query", "status": "resolved", "action": "read_state",
            "device_class": "light", "entity_id": "light.exemple", "parameters": {},
        }
        self.read = {"success": True, "codes": ["HA_LIGHT_ON", "HA_LIGHT_OFF"]}

    def write(self, cases):
        self.path.write_text(yaml.safe_dump({"tests": cases}), encoding="utf-8")
        return runner._load_cases(self.path)

    def case(self, with_read=True):
        case = {"text": "etat lampe", "expected": self.expected.copy()}
        if with_read:
            case["read"] = self.read.copy()
        return case

    def execute_cases(self, cases, live=False, parse=None, read=None, details=False):
        parse = parse if parse is not None else self.fixture.parse("etat lampe")
        output = StringIO()
        with patch.object(runner, "_call_parse", return_value=parse), \
                patch.object(runner, "_call", return_value=read) as call, redirect_stdout(output):
            result = runner._run_cases(Mock(), Mock(), Mock() if live else None,
                                       cases, 1, details)
        return result, call, output.getvalue()

    def test_legacy_elision_normalization(self):
        self.assertEqual(normalize("Quel est l'état"), normalize("Quel est l etat"))
        self.assertEqual(normalize("combien d’énergie"), normalize("combien d energie"))
        self.assertEqual(normalize("light.l etat"), "light.l etat")
        self.assertEqual(normalize("sensor.d energie"), "sensor.d energie")

    def test_natural_question_with_legacy_dictionary(self):
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        actions = fixture.fixture("legacy_actions", {"control": {"turn_on": {"verbs": ["allume"]}},
                                                     "query": {"read_state": {"verbs": ["quel est l etat"]}}})
        fixture.node._extractor = SlotExtractor(
            actions, fixture.paths["config/areas.yaml"], fixture.paths["config/aliases.yaml"],
            objects=fixture.node._resolver.objects)
        fixture.resolved("Quel est l'état de la lampe de la pièce alpha", "read_state", "light.example_a")

    def test_legacy_yaml_parse_only_even_with_read(self):
        result, call, output = self.execute_cases(self.write([self.case()]))
        self.assertEqual(result, (1, 0, 0, True))
        call.assert_not_called()
        self.assertNotIn("etat lampe", output)
        self.assertNotIn("light.exemple", output)

    def test_declared_read_on_off(self):
        for state in ("on", "off"):
            with self.subTest(state=state):
                self.b4.set_state(state)
                parsed = self.fixture.parse("etat lampe")
                reply = self.fixture.execute(parsed.intent)
                result, call, output = self.execute_cases(self.write([self.case()]),
                                                           live=True, parse=parsed, read=reply)
                self.assertEqual(result, (1, 1, 1, True))
                call.assert_called_once()
                request = call.call_args.args[2]
                self.assertFalse(request.dry_run)
                self.assertEqual(request.intent.target.entity_id, "light.exemple")
                self.assertNotIn("light.exemple", output)

    def test_legacy_query_reads_without_new_marker(self):
        case = self.case(False)
        del case["expected"]["action"]
        del case["expected"]["status"]
        del case["expected"]["device_class"]
        parsed = self.fixture.parse("etat lampe")
        reply = self.fixture.execute(parsed.intent)
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 1, 1, True))
        call.assert_called_once()
        self.assertFalse(call.call_args.args[2].dry_run)

    def test_wrong_expected_target_blocks_read(self):
        case = self.case()
        case["expected"]["entity_id"] = "light.other"
        result, call, output = self.execute_cases(self.write([case]), live=True)
        self.assertEqual(result, (0, 0, 0, True))
        call.assert_not_called()
        self.assertIn("FAIL entity_id", output)
        self.assertNotIn("light.other", output)

    def test_control_cannot_declare_read(self):
        case = self.case()
        case["expected"].update(intent_type="control", action="turn_on")
        with self.assertRaisesRegex(ReferenceError, "READ_TARGET_EXPECTATION_REQUIRED"):
            self.write([case])

    def test_forged_control_result_blocks_read(self):
        control = self.fixture.parse("allume lampe")
        result, call, _ = self.execute_cases(self.write([self.case()]), live=True, parse=control)
        self.assertEqual(result, (0, 0, 0, True))
        call.assert_not_called()

    def test_read_without_expected_entity_refused(self):
        case = self.case()
        del case["expected"]["entity_id"]
        with self.assertRaisesRegex(ReferenceError, "READ_TARGET_EXPECTATION_REQUIRED"):
            self.write([case])

    def test_bad_expected_schema(self):
        for bad in ({}, {"parameters": {}}, {"status": "typo"}, {"extra": "private"}):
            with self.subTest(bad=bad), self.assertRaises(ReferenceError):
                self.write([{"text": "test", "expected": bad}])

    def test_duplicate_yaml_rejected(self):
        self.path.write_text("tests: []\ntests: []\n", encoding="utf-8")
        with self.assertRaisesRegex(ReferenceError, "YAML_DUPLICATE_KEY"):
            runner._load_cases(self.path)

    def test_extra_parameters_detected(self):
        self.assertEqual(runner._compare({"parameters": {}}, {"parameters": {"x": "1"}}),
                         [("parameters", {}, {"x": "1"})])

    def test_read_failure_expected(self):
        parsed = self.fixture.parse("etat lampe")
        self.b4.set_state("unknown")
        reply = self.fixture.execute(parsed.intent)
        case = self.case()
        case["read"] = {"success": False, "codes": ["STATE_UNKNOWN"]}
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 1, 1, True))
        call.assert_called_once()

    def test_read_failure_unexpected(self):
        parsed = self.fixture.parse("etat lampe")
        self.b4.set_state("unavailable")
        reply = self.fixture.execute(parsed.intent)
        result, _, output = self.execute_cases(self.write([self.case()]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (0, 1, 0, True))
        self.assertIn("STATE_UNAVAILABLE", output)

    def test_wrong_read_result_target_refused(self):
        parsed = self.fixture.parse("etat lampe")
        reply = self.fixture.execute(parsed.intent)
        reply.result.intent.target.entity_id = "light.exemple_b"
        result, _, output = self.execute_cases(self.write([self.case()]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (0, 1, 0, True))
        self.assertIn("READ_RESULT_CONTRACT", output)

    def test_read_no_reply_aborts_no_retry(self):
        result, call, _ = self.execute_cases(self.write([self.case(), self.case()]), live=True)
        self.assertEqual(result, (0, 1, 0, False))
        call.assert_called_once()

    def test_invalid_suite_before_ros_init(self):
        self.path.write_text("tests: []", encoding="utf-8")
        with patch.object(runner.rclpy, "init", create=True) as init, redirect_stdout(StringIO()):
            with self.assertRaises(SystemExit) as exc:
                runner.main([str(self.path)])
        self.assertEqual(exc.exception.code, 1)
        init.assert_not_called()

    def test_legacy_control_uses_dry_run_only(self):
        case = {"text": "allume lampe", "expected": {"intent_type": "control",
                "action": "turn_on", "device_class": "light"}}
        parsed = self.fixture.parse("allume lampe")
        reply = self.fixture.execute(parsed.intent, dry_run=True)
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 0, 0, True))
        call.assert_called_once()
        self.assertTrue(call.call_args.args[2].dry_run)
        self.b4.cli.call_async.assert_not_called()

    def test_legacy_warning_checked_even_without_session(self):
        parsed = self.fixture.node._handle_parse(
            ParseHomeCommand.Request(
                text="allume seconde", session_id="", resolve=True, execute=False),
            ParseHomeCommand.Response())
        case = {"text": "allume seconde", "expected": {"intent_type": "control",
                "action": "turn_on", "risk_level": 2, "confirmation_required": True,
                "warning": "Confirmer la simulation fictive ?"}}
        reply = self.fixture.execute(parsed.intent, dry_run=True)
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 0, 0, True))
        call.assert_called_once()
        self.assertTrue(call.call_args.args[2].dry_run)
        self.b4.cli.call_async.assert_not_called()

    def test_legacy_position_slot(self):
        normalized = runner._normalize_expected({"action": "set_position", "parameters": {"value": 30}})
        self.assertEqual(normalized["parameters"], {"position": 30})
        self.assertFalse(runner._compare(normalized, {"action": "set_position", "parameters": {"position": "30"}}))

    def test_legacy_sensor_category(self):
        self.assertFalse(runner._compare({"device_class": "sensor"}, {"device_class": "temperature"}))
        self.assertTrue(runner._compare({"device_class": "temperature"}, {"device_class": "sensor"}))

    def test_ambiguous_request_verifies_refusal(self):
        phrase = "etat lampe seconde"
        case = {"text": phrase, "expected": {"status": "needs_clarification"}}
        parsed = self.fixture.parse(phrase)
        reply = self.fixture.execute(parsed.intent, dry_run=True)
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 0, 0, True))
        self.assertTrue(call.call_args.args[2].dry_run)
        self.b4.cli.call_async.assert_not_called()

    def test_positive_unresolved_does_not_pass(self):
        parsed = self.fixture.parse("allume lampe seconde")
        case = {"text": "allume lampe seconde", "expected": {"intent_type": "control"}}
        result, call, _ = self.execute_cases(self.write([case]), live=True, parse=parsed)
        self.assertEqual(result, (0, 0, 0, True))
        call.assert_not_called()

    def test_one_mixed_batch_runs_reads_simulation_confirmation_and_ambiguity(self):
        cases = self.write([
            self.case(False),
            {"text": "allume lampe", "expected": {"intent_type": "control", "action": "turn_on"}},
            {"text": "allume seconde", "expected": {"intent_type": "control",
                "confirmation_required": True, "warning": "Confirmer la simulation fictive ?"}},
            {"text": "etat lampe seconde", "expected": {"status": "needs_clarification"}},
        ])
        requests = []
        def execute(node, cli, request, timeout):
            requests.append(request)
            return self.fixture.execute(request.intent, request.dry_run)
        with patch.object(runner, "_call_parse", side_effect=lambda n,c,t: self.fixture.parse(t)), \
                patch.object(runner, "_call", side_effect=execute), redirect_stdout(StringIO()):
            result = runner._run_cases(Mock(), Mock(), Mock(), cases, 1)
        self.assertEqual(result, (4, 1, 1, True))
        self.assertEqual([r.dry_run for r in requests], [False, True, True, True])
        self.assertEqual(requests[0].intent.intent_type, HomeIntent.INTENT_QUERY)
        self.b4.cli.call_async.assert_called_once()

    def test_generic_read_formatters(self):
        cases = [
            ("read_temperature", "temperature", "21.5", {"device_class": "temperature", "unit_of_measurement": "°C"},
             "HA_TEMPERATURE_VALUE", "21,5 °C"),
            ("read_power", "power", "210", {"unit_of_measurement": "W"}, "HA_POWER_VALUE", "210 W"),
            ("read_energy", "energy", "3.25", {"unit_of_measurement": "kWh"}, "HA_ENERGY_VALUE", "3,25 kWh"),
            ("read_state", "sensor", "56", {"unit_of_measurement": "%"}, "HA_SENSOR_VALUE", "56 %"),
            ("read_state", "sensor", "7", {}, "HA_SENSOR_VALUE", "7"),
            ("read_state", "binary_sensor", "on", {}, "HA_BINARY_SENSOR_ON", "actif"),
            ("read_state", "switch", "off", {}, "HA_SWITCH_OFF", "désactivé"),
            ("read_state", "cover", "opening", {}, "HA_COVER_OPENING", "ouverture"),
            ("read_state", "climate", "heat", {}, "HA_CLIMATE_HEAT", "chauffage"),
            ("read_state", "select", "Eco", {"options": ["Eco", "Confort"]}, "HA_SELECT_OPTION", "Eco"),
        ]
        import json
        for action, kind, state, attrs, code, snippet in cases:
            with self.subTest(kind=kind, state=state):
                ok, spoken, actual = format_read_response(action, kind, state, json.dumps(attrs))
                self.assertTrue(ok)
                self.assertEqual(actual, code)
                self.assertIn(snippet, spoken)

    def test_malformed_measurements_refused(self):
        for state, attrs, code in (
                ("unknown", '{}', "STATE_UNKNOWN"), ("unavailable", '{}', "STATE_UNAVAILABLE"),
                ("NaN", '{"unit_of_measurement":"°C"}', "STATE_INVALID"),
                ("12.5", '{"unit_of_measurement":"W"}', "UNIT_INVALID"),
                ("12.5", '{"device_class":"power","unit_of_measurement":"°C"}', "DEVICE_CLASS_MISMATCH"),
                ("12.5", '[]', "INVALID_ATTRIBUTES")):
            with self.subTest(state=state, code=code):
                self.assertEqual(format_read_response("read_temperature", "temperature", state, attrs)[::2],
                                 (False, code))

    def test_numeric_query_through_runner_executor(self):
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        del fixture.executor._execute_read
        cli = fixture.executor._state_cli = Mock()
        cli.wait_for_service.return_value = True
        future = cli.call_async.return_value
        future.done.return_value = True
        response = GetEntityState.Response()
        response.success = True
        response.entity_state = EntityState(entity_id="sensor.temp", domain="sensor",
            state="21.5", attributes='{"device_class":"temperature","unit_of_measurement":"°C"}')
        future.result.return_value = response
        # The existing YAML and runner drive the actual parser and executor
        # through fake ROS service replies, no HA network.
        case = {"text": "Quelle est la température pièce alpha", "expected": {
            "intent_type": "query", "action": "read_temperature", "device_class": "sensor",
            "entity_id": "sensor.temp"}}
        parsed = fixture.parse(case["text"])
        from qbo_home_interfaces.srv import ExecuteHomeIntent
        reply = fixture.node._handle_execute(ExecuteHomeIntent.Request(intent=parsed.intent, dry_run=False),
                                              ExecuteHomeIntent.Response())
        result, _, output = self.execute_cases(self.write([case]), live=True, parse=parsed, read=reply)
        self.assertEqual(result, (1, 1, 1, True), output)
        self.assertIn("21,5 °C", reply.result.spoken_response)
        cli.call_async.assert_called_once()

    def test_legacy_question_variants(self):
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        for wording in ("Quelle température fait-il dans la pièce alpha ?",
                        "Combien fait-il pièce alpha ?", "Quelle est la thermomètre ?"):
            with self.subTest(wording=wording):
                fixture.resolved(wording, "read_temperature", "sensor.temp")
        fixture.resolved("Est-ce que la pièce alpha est allumée ?", "read_state", "light.example_a")

    def _area_label_parser(self, explicit=False):
        from qbo_home_intent.case_diagnostics import CaseDiagnostics
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        path = fixture.paths["knowledge/home_objects.yaml"]
        data = yaml.safe_load(path.read_text())
        for obj in data["objects"]:
            if obj["entity_id"] == "light.example_a":
                obj["label"] = "Pièce alpha"
                if explicit:
                    obj["aliases"] = ["alpha"]
            if obj["entity_id"] == "light.example_b":
                obj["area"] = "alpha"
        path.write_text(yaml.safe_dump(data))
        return CaseDiagnostics(fixture.paths.__getitem__, fixture.root).parser

    def test_area_display_label_never_steals_temperature_or_cover(self):
        parser = self._area_label_parser()
        for text, action, entity in (("Quelle température pièce alpha", "read_temperature", "sensor.temp"),
                                      ("ferme volet pièce alpha", "close", "cover.example")):
            with self.subTest(action=action):
                intent = parser.parse(text).intent
                self.assertEqual(intent.status, HomeIntent.STATUS_RESOLVED)
                self.assertEqual(intent.action, action)
                self.assertEqual(intent.target.entity_id, entity)

    def test_area_display_label_never_chooses_one_of_two_lights(self):
        parser = self._area_label_parser()
        intent = parser.parse("allume pièce alpha").intent
        self.assertEqual(intent.reason_code, "TARGET_TYPE_MISSING")
        self.assertFalse(intent.target.entity_id)
        intent = parser.parse("Est-ce que la pièce alpha est allumée ?").intent
        self.assertEqual(intent.reason_code, "TARGET_AMBIGUOUS")
        self.assertFalse(intent.target.entity_id)
        self.assertEqual(intent.intent_type, HomeIntent.INTENT_QUERY)

    def test_explicit_alias_overlapping_area_requires_independent_target(self):
        parser = self._area_label_parser(explicit=True)
        for text in ("allume alpha", "allume pièce alpha"):
            intent = parser.parse(text).intent
            self.assertEqual(intent.reason_code, "TARGET_AMBIGUOUS")
            self.assertFalse(intent.target.entity_id)
        # A distinct alias or generic class outside the area span still works.
        intent = parser.parse("ferme volet pièce alpha").intent
        self.assertEqual(intent.status, HomeIntent.STATUS_RESOLVED)
        self.assertEqual(intent.target.entity_id, "cover.example")
        intent = parser.parse("allume spot pièce alpha").intent
        self.assertEqual(intent.status, HomeIntent.STATUS_RESOLVED)
        self.assertEqual(intent.target.entity_id, "light.example_a")

    def test_runner_cli_default_never_creates_execute_client(self):
        self.write([self.case()])
        parsed = self.fixture.parse("etat lampe")
        with patch.object(runner.rclpy, "init", create=True), \
                patch.object(runner.rclpy, "try_shutdown", create=True) as shutdown, \
                patch.object(runner, "Node") as node, \
                patch.object(runner, "_call_parse", return_value=parsed), \
                patch.object(runner, "_call") as call, redirect_stdout(StringIO()):
            with self.assertRaises(SystemExit) as exc:
                runner.main([str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        self.assertEqual(node.return_value.create_client.call_count, 1)
        self.assertEqual(node.return_value.create_client.call_args.args[1], "/home_intent/parse")
        call.assert_not_called()
        shutdown.assert_called_once()

    def test_runner_cli_read_only_creates_two_clients(self):
        self.write([self.case()])
        parsed = self.fixture.parse("etat lampe")
        reply = self.fixture.execute(parsed.intent)
        with patch.object(runner.rclpy, "init", create=True), \
                patch.object(runner.rclpy, "try_shutdown", create=True) as shutdown, \
                patch.object(runner, "Node") as node, \
                patch.object(runner, "_call_parse", return_value=parsed), \
                patch.object(runner, "_call", return_value=reply) as call, redirect_stdout(StringIO()):
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--read-only", str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        self.assertEqual([c.args[1] for c in node.return_value.create_client.call_args_list],
                         ["/home_intent/parse", "/home_intent/execute"])
        call.assert_called_once()
        shutdown.assert_called_once()

    def _diagnostic_fixture(self):
        from qbo_home_intent.case_diagnostics import CaseDiagnostics
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        # One unassigned sensor (as after a read-only inventory migration).
        data = yaml.safe_load(fixture.paths["knowledge/home_objects.yaml"].read_text())
        for obj in data["objects"]:
            if obj["entity_id"] == "sensor.temp":
                obj["area"] = ""
        fixture.paths["knowledge/home_objects.yaml"].write_text(yaml.safe_dump(data))
        archive = fixture.root / "migration_backups" / "example" / "archived_aliases.yaml"
        archive.parent.mkdir(parents=True)
        archive.write_text(yaml.safe_dump({"devices": {}, "sensors": {
            "archived_demo": {"aliases": ["ancien capteur fictif"], "entity_id": "sensor.archived_demo"}
        }}), encoding="utf-8")
        return fixture, CaseDiagnostics

    def test_diagnostic_reports_wrong_zone_and_unassigned_object(self):
        fixture, diagnostics = self._diagnostic_fixture()
        diag = diagnostics(fixture.paths.__getitem__, fixture.root)
        expected = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.temp"})
        ok, reason, lines = diag.evaluate("Quelle température pièce alpha", expected)
        self.assertFalse(ok)
        self.assertEqual(reason, "TARGET_NOT_FOUND_OR_CONFLICT")
        output = " ".join(lines)
        self.assertIn("phase=RESOLVE", output)
        self.assertIn("object_zone=UNASSIGNED", output)
        self.assertIn("parsed_zone_match=NONE", output)
        self.assertIn("class=1/0", output)
        self.assertNotIn("sensor.temp", output)
        self.assertNotIn("pièce alpha", output)

    def test_diagnostic_detects_wrong_entity_and_archived_alias(self):
        fixture, diagnostics = self._diagnostic_fixture()
        diag = diagnostics(fixture.paths.__getitem__, fixture.root)
        wrong = runner._normalize_expected({"intent_type": "query", "entity_id": "light.example_b"})
        ok, _, lines = diag.evaluate("quel état spot", wrong)
        self.assertFalse(ok)
        output = " ".join(lines)
        self.assertIn("phase=EXPECTATION", output)
        self.assertIn("phrase_active=OTHER", output)
        self.assertIn("resolved_id=DIFFERENT", output)
        self.assertNotIn("light.example_b", output)
        archived = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.archived_demo"})
        ok, reason, lines = diag.evaluate("quel état ancien capteur fictif", archived)
        self.assertFalse(ok)
        output = " ".join(lines)
        self.assertIn("expected_id=ABSENT", output)
        self.assertIn("archive=YES", output)
        self.assertIn("phrase_archived=MATCH", output)
        self.assertNotIn("ancien capteur fictif", output)
        self.assertNotIn("sensor.archived_demo", output)

    def test_diagnostic_domain_filter_independent_count(self):
        fixture, diagnostics = self._diagnostic_fixture()
        diag = diagnostics(fixture.paths.__getitem__, fixture.root)
        expected = runner._normalize_expected({"intent_type": "control",
            "action": "open", "entity_id": "switch.example"})
        ok, reason, lines = diag.evaluate("ouvre interrupteur", expected)
        self.assertFalse(ok)
        self.assertEqual(reason, "TARGET_NOT_FOUND_OR_CONFLICT")
        output = " ".join(lines)
        self.assertIn("id=1/1", output)
        self.assertIn("domain(cover)=1/0", output)
        self.assertIn("expected_domain=switch", output)
        self.assertNotIn("switch.example", output)

    def test_diagnostic_actual_handler_contract_and_no_writes(self):
        fixture, diagnostics = self._diagnostic_fixture()
        reference_bytes = {str(path): path.read_bytes() for path in fixture.paths.values()}
        diag = diagnostics(fixture.paths.__getitem__, fixture.root)
        cases = [
            ("quel état spot", runner._normalize_expected({"intent_type": "query",
                "entity_id": "light.example_a"}), None),
            ("allume lampe", runner._normalize_expected({"intent_type": "control",
                "status": "needs_clarification", "missing_slot": "area"}), None),
            ("quel état spot", runner._normalize_expected({"intent_type": "query",
                "entity_id": "light.example_b"}), None),
        ]
        lines = []
        # The production handler is used statelessly. No ROS init, node,
        # executor or service client construction is possible.
        self.assertTrue(diag.run([cases], emit=lines.append))
        self.assertFalse(hasattr(diag.parser, "_executor"))
        self.assertIn("analyzed=3/3 matched=2 gaps=1; HA_READS=0", lines[-2])
        for path, data in reference_bytes.items():
            self.assertEqual(Path(path).read_bytes(), data)
        shared = "\n".join(lines)
        for private in ("spot", "allume lampe", "light.example_a", "light.example_b", str(fixture.root)):
            self.assertNotIn(private, shared)

    def test_diagnostic_cli_returns_before_ros_init(self):
        self.write([self.case(False)])
        with patch("qbo_home_intent.case_diagnostics.CaseDiagnostics") as diagnostic, \
                patch.object(runner.rclpy, "init", create=True) as init, \
                patch.object(runner, "Node") as node, redirect_stdout(StringIO()):
            diagnostic.return_value.run.return_value = True
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--diagnose", str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        init.assert_not_called()
        node.assert_not_called()
        diagnostic.return_value.run.assert_called_once()

    def test_diagnostic_mode_cannot_combine_execution_or_private_details(self):
        for other in ("--read-only", "--local-details", "--live"):
            with self.subTest(other=other), redirect_stderr(StringIO()), \
                    patch.object(runner.rclpy, "init", create=True) as init:
                with self.assertRaises(SystemExit) as exc:
                    runner.main(["--diagnose", other])
                self.assertEqual(exc.exception.code, 2)
                init.assert_not_called()

    def test_diagnostic_incomplete_report_is_not_complete(self):
        fixture, diagnostics = self._diagnostic_fixture()
        diag = diagnostics(fixture.paths.__getitem__, fixture.root)
        lines = []
        with patch.object(diag, "evaluate", side_effect=ValueError("private message")):
            self.assertFalse(diag.run([[("private", {}, None)]], emit=lines.append))
        self.assertIn("INCOMPLETE: analyzed=0/1", lines[-1])
        self.assertNotIn("private message", " ".join(lines))

    def _plan_fixture(self, extra_rows=(), stamp=None):
        from datetime import datetime, timezone
        from probe_b3_alias_inventory import example_snapshot
        from qbo_home_intent.reference_plan import ReferencePlan
        fixture, _ = self._diagnostic_fixture()
        rows = [
            {"entity_id": "sensor.temp", "friendly_name": "Mesure fictive",
             "state": "20", "attributes": {"device_class": "temperature", "unit_of_measurement": "°C"}},
            {"entity_id": "sensor.new_temp", "friendly_name": "Nouveau fictif",
             "state": "19", "attributes": {"device_class": "temperature", "unit_of_measurement": "°C"}},
            {"entity_id": "sensor.wrong_class", "friendly_name": "Autre mesure",
             "state": "20", "attributes": {"device_class": "power", "unit_of_measurement": "W"}},
            {"entity_id": "sensor.archived_demo", "friendly_name": "Archive fictive",
             "state": "19", "attributes": {"device_class": "temperature", "unit_of_measurement": "°C"}},
            {"entity_id": "light.example_a", "friendly_name": "Spot fictif",
             "state": "on", "attributes": {}},
        ] + list(extra_rows)
        path = fixture.root / "snapshot.json"
        path.write_text(example_snapshot(rows, stamp or datetime.now(timezone.utc).isoformat()), encoding="utf-8")
        fixture.paths["knowledge/ha_entities.json"] = path
        return fixture, ReferencePlan(fixture.paths.__getitem__, fixture.root)

    def test_reference_plan_exact_and_generic_separate_and_anonymous(self):
        fixture, plan = self._plan_fixture()
        expected = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.temp"})
        generic = runner._normalize_expected({"intent_type": "query", "action": "read_temperature",
                                               "device_class": "sensor", "area": "alpha"})
        cases = [("Quelle température pièce alpha", expected, None),
                 ("Quelle température pièce alpha", generic, None),
                 ("Quelle température pièce alpha", generic, None)]
        before = {p: p.read_bytes() for p in fixture.paths.values()}
        files = set(fixture.root.rglob("*"))
        lines = []
        self.assertTrue(plan.run([cases], emit=lines.append))
        shared = "\n".join(lines)
        self.assertIn("target=EXACT review=1 scanned=1", shared)
        self.assertIn("cases=S01/T002,S01/T003 class=temperature", shared)
        self.assertIn("target=OPERATOR_CHOICE review=2", shared)
        self.assertIn("ARCHIVED=1", shared)
        self.assertIn("SNAPSHOT_CLASS_OR_UNIT_REVIEW=1", shared)
        self.assertIn("targeted=3 groups=2 deferred_gaps=0", shared)
        self.assertNotIn("sensor.temp", shared)
        self.assertNotIn("alpha", shared)
        self.assertNotIn("Mesure fictive", shared)
        self.assertEqual(set(fixture.root.rglob("*")), files)
        self.assertTrue(all(p.read_bytes() == raw for p, raw in before.items()))
        local = []
        self.assertTrue(plan.run([cases], local_details=True, emit=local.append))
        self.assertIn("sensor.temp", " ".join(local))
        self.assertIn("sensor.new_temp", " ".join(local))
        self.assertIn("LOCAL G01/C001", " ".join(local))
        self.assertEqual(lines[-1], local[-1])
        self.assertNotIn("sensor.archived_demo", " ".join(local))

    def test_reference_plan_refuses_zone_conflict(self):
        _, plan = self._plan_fixture()
        cases = [("allume spot pièce bêta", runner._normalize_expected({
            "intent_type": "control", "action": "turn_on", "area": "beta",
            "device_class": "light", "entity_id": "light.example_a"}), None)]
        lines = []
        self.assertTrue(plan.run([cases], emit=lines.append))
        self.assertIn("target=EXACT review=0", " ".join(lines))
        self.assertIn("ZONE_CONFLICT=1", " ".join(lines))

    def test_reference_plan_does_not_change_grammar_or_sensitive_switch(self):
        _, plan = self._plan_fixture()
        cases = [("ouvre interrupteur", runner._normalize_expected({
            "intent_type": "control", "action": "turn_on", "entity_id": "switch.example",
            "confirmation_required": True}), None),
            ("allume lampe", runner._normalize_expected({
                "intent_type": "control", "status": "resolved", "device_class": "light"}), None),
            ("quel état ancien capteur fictif", runner._normalize_expected({
                "intent_type": "query", "entity_id": "sensor.archived_demo"}), None)]
        lines = []
        self.assertTrue(plan.run([cases], emit=lines.append))
        self.assertIn("targeted=0 groups=0 deferred_gaps=3", lines[-2])

    def test_reference_plan_excludes_sensitive_cover_and_confirmation(self):
        _, plan = self._plan_fixture(extra_rows=[
            {"entity_id": "cover.gate_demo", "state": "closed", "attributes": {"device_class": "gate"}},
            {"entity_id": "cover.unverified_demo", "friendly_name": "Volet fictif",
             "state": "closed", "attributes": {}},
        ])
        for target, code in (("cover.gate_demo", "SENSITIVE_COVER"),
                             ("cover.unverified_demo", "COVER_TYPE_REVIEW")):
            row = plan.snapshot.entities[target]
            self.assertEqual(plan._candidate(target, row, "cover", "beta", "close", {}), code)
        row = plan.snapshot.entities["cover.unverified_demo"]
        self.assertEqual(plan._candidate("cover.unverified_demo", row, "cover", "beta",
                                         "set_position", {"position": "90"}), "CONFIRMATION_REVIEW")

    def test_reference_plan_rejects_stale_snapshot_before_parsing(self):
        _, plan = self._plan_fixture(stamp="2000-01-01T00:00:00+00:00")
        lines = []
        with patch.object(plan.diag, "evaluate") as evaluate:
            self.assertFalse(plan.run([[]], emit=lines.append))
            evaluate.assert_not_called()
        self.assertIn("SNAPSHOT_NOT_RECENT", lines[-1])

    def test_reference_plan_cli_never_initializes_ros(self):
        self.write([self.case(False)])
        with patch("qbo_home_intent.reference_plan.ReferencePlan") as plan, \
                patch.object(runner.rclpy, "init", create=True) as init, \
                patch.object(runner, "Node") as node, redirect_stdout(StringIO()):
            plan.return_value.run.return_value = True
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--reference-plan", str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        init.assert_not_called()
        node.assert_not_called()
        plan.return_value.run.assert_called_once()

    def test_reference_plan_selects_recent_alternative_not_old_default(self):
        from qbo_home_intent.reference_plan import ReferencePlan
        fixture, _ = self._plan_fixture(stamp="2000-01-01T00:00:00+00:00")
        from datetime import datetime, timezone
        from probe_b3_alias_inventory import example_snapshot
        fresh = fixture.root / "current.json"
        fresh.write_text(example_snapshot([], datetime.now(timezone.utc).isoformat()), encoding="utf-8")
        fixture.paths["knowledge/current.json"] = fresh
        lines = []
        plan = ReferencePlan(fixture.paths.__getitem__, fixture.root, snapshot="current.json")
        self.assertTrue(plan.run([[]], emit=lines.append))
        self.assertIn("HA SNAPSHOT: source=SELECTED", " ".join(lines))
        self.assertNotIn("current.json", " ".join(lines))
        self.assertFalse(ReferencePlan(fixture.paths.__getitem__, fixture.root).run([[]], emit=lambda _: None))
        with self.assertRaisesRegex(ValueError, "SNAPSHOT_NAME_INVALID"):
            ReferencePlan(fixture.paths.__getitem__, fixture.root, snapshot="../current.json")
        self.write([self.case(False)])
        with patch("qbo_home_intent.reference_plan.ReferencePlan") as mocked, redirect_stdout(StringIO()):
            mocked.return_value.run.return_value = True
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--reference-plan", "--snapshot", "current.json", str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        mocked.assert_called_once_with(snapshot="current.json")

    def test_reference_plan_snapshot_argument_rejects_paths_and_other_modes(self):
        for args in (["--reference-plan", "--snapshot", "../current.json"],
                     ["--reference-plan", "--snapshot", "/tmp/current.json"],
                     ["--reference-plan", "--snapshot", "current.yaml"],
                     ["--read-only", "--snapshot", "current.json"],
                     ["--reference-plan", "--snapshot", ""]):
            with self.subTest(args=args), redirect_stderr(StringIO()), \
                    patch.object(runner.rclpy, "init", create=True) as init:
                with self.assertRaises(SystemExit) as exc:
                    runner.main(args)
                self.assertEqual(exc.exception.code, 2)
                init.assert_not_called()

    def test_reference_plan_cannot_combine_execution_modes(self):
        for other in ("--read-only", "--diagnose", "--live", "--ros-args"):
            with self.subTest(other=other), redirect_stderr(StringIO()), \
                    patch.object(runner.rclpy, "init", create=True) as init:
                with self.assertRaises(SystemExit) as exc:
                    runner.main(["--reference-plan", other])
                self.assertEqual(exc.exception.code, 2)
                init.assert_not_called()

    def test_selected_reference_proposal_preserves_source_and_detects_ambiguity(self):
        from migrate_reference_plan import propose
        fixture, plan = self._plan_fixture()
        source_path = fixture.paths["knowledge/home_objects.yaml"]
        source = source_path.read_text() + "\n# original comment\n"
        source_path.write_text(source)
        expected = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.temp"})
        generic = runner._normalize_expected({"intent_type": "query", "action": "read_temperature",
                                               "device_class": "sensor", "area": "alpha"})
        cases = [("Quelle température pièce alpha", expected, None),
                 ("Quelle température pièce alpha", generic, None)]
        groups, _, _, _, _ = plan.collect([cases])
        self.assertEqual(len(groups), 2)
        # Exact G01, plus new distinct sensor from G02. Multiple candidates
        # are retained, never silently defaulted to one.
        second = next(f"G02/C{i:03d}" for i, (target, _) in
                      enumerate(list(groups)[1][3], 1) if target == "sensor.new_temp")
        proposal = propose(plan, [cases], source, ["G01/C001", second], fixture.root)
        self.assertEqual(len(proposal.selections), 2)
        self.assertEqual({row[1] for row in proposal.selections}, {"ASSIGN_AREA", "ADD_OBJECT"})
        self.assertIn("# original comment", proposal.source)
        self.assertEqual(source_path.read_text(), source)
        objects = yaml.safe_load(proposal.source)["objects"]
        new = {o["entity_id"]: o for o in objects}
        self.assertEqual(new["sensor.temp"]["area"], "alpha")
        self.assertEqual(new["sensor.new_temp"]["area"], "alpha")
        self.assertEqual(new["sensor.new_temp"]["aliases"], [])
        self.assertEqual(proposal.after, set())

    def test_selected_reference_proposal_rejects_repeated_or_blocked_handle(self):
        from migrate_reference_plan import propose, MigrationError
        fixture, plan = self._plan_fixture()
        source = fixture.paths["knowledge/home_objects.yaml"].read_text()
        expected = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.temp"})
        generic = runner._normalize_expected({"intent_type": "query", "action": "read_temperature",
                                               "device_class": "sensor", "area": "alpha"})
        suites = [[("Quelle température pièce alpha", expected, None),
                   ("Quelle température pièce alpha", generic, None)]]
        groups, _, _, _, _ = plan.collect(suites)
        rows = list(groups)[1][3]
        same = next(f"G02/C{i:03d}" for i, (target, _) in enumerate(rows, 1)
                    if target == "sensor.temp")
        archived = next(f"G02/C{i:03d}" for i, (target, _) in enumerate(rows, 1)
                        if target == "sensor.archived_demo")
        for handles, code in ((["G01/C001", "G01/C001"], "SELECTION_INVALID"),
                              (["G01/C001", same], "SELECTION_TARGET_DUPLICATE_OR_ZONE_CONFLICT"),
                              ([archived], "SELECTION_NOT_REVIEWABLE"),
                              (["G99/C999"], "SELECTION_NOT_IN_REVIEW")):
            with self.subTest(code=code), self.assertRaisesRegex(MigrationError, code):
                propose(plan, suites, source, handles, fixture.root)
        with self.assertRaisesRegex(MigrationError, "REVIEW_ID_MISMATCH"):
            propose(plan, suites, source, ["G01/C001"], fixture.root, expect_review="wrong")

    def test_selected_reference_proposal_keeps_two_generic_climates_unassigned(self):
        from migrate_reference_plan import propose
        from qbo_home_intent.reference_plan import ReferencePlan
        fixture, _ = self._plan_fixture(extra_rows=[
            {"entity_id": "climate.new_a", "friendly_name": "Chauffage exemple A",
             "state": "heat", "attributes": {}},
            {"entity_id": "climate.new_b", "friendly_name": "Chauffage exemple B",
             "state": "heat", "attributes": {}},
        ])
        p = fixture.paths["knowledge/home_objects.yaml"]
        data = yaml.safe_load(p.read_text())
        data["objects"] = [obj for obj in data["objects"] if obj["entity_id"] != "climate.example"]
        p.write_text(yaml.safe_dump(data))
        aliases = fixture.paths["config/aliases.yaml"]
        data = yaml.safe_load(aliases.read_text())
        del data["devices"]["thermostat"]["entity_id"]
        aliases.write_text(yaml.safe_dump(data))
        plan = ReferencePlan(fixture.paths.__getitem__, fixture.root)
        expected = runner._normalize_expected({"intent_type": "control", "action": "set_temperature",
                                               "device_class": "climate"})
        suites = [[("Règle la température thermostat à 21 °C", expected, None)]]
        groups, _, _, _, _ = plan.collect(suites)
        self.assertEqual(len(groups), 1)
        proposal = propose(plan, suites, p.read_text(), ["G01/C001", "G01/C002"], fixture.root)
        self.assertEqual([x[1] for x in proposal.selections], ["ADD_UNASSIGNED", "ADD_UNASSIGNED"])
        self.assertEqual([o["area"] for o in yaml.safe_load(proposal.source)["objects"]
                          if o["device_class"] == "climate"], ["", ""])
        self.assertEqual(proposal.after, set())

    def _migration_fixture(self, extra_rows=()):
        import shutil
        from probe_b3_private_migration import _RESOURCES
        fixture, _ = self._plan_fixture(extra_rows=extra_rows)
        for relative in _RESOURCES:
            destination = fixture.root / relative
            destination.parent.mkdir(exist_ok=True, parents=True)
            shutil.copyfile(fixture.paths[relative], destination)
        shutil.copyfile(fixture.paths["knowledge/ha_entities.json"],
                        fixture.root / "knowledge" / "snapshot.json")
        tests = fixture.root / "tests" / "query.yaml"
        tests.parent.mkdir()
        tests.write_text(yaml.safe_dump({"tests": [{"text": "Quelle température pièce alpha",
            "expected": {"intent_type": "query", "entity_id": "sensor.temp"}}]}))
        # Match the protected private directory on the robot.
        (fixture.root / "migration_backups").chmod(0o700)
        return fixture.root, tests

    def test_selected_reference_dry_run_uses_private_files_without_writing(self):
        from migrate_reference_plan import run
        root, tests = self._migration_fixture()
        before = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines = []
        with patch("migrate_reference_plan.private_test_files", return_value=[tests]), \
                patch.object(runner.rclpy, "init", create=True) as init:
            run(root, "snapshot.json", ["G01/C001"], emit=lines.append)
            init.assert_not_called()
        self.assertIn("PREDICTED B3 PRIVATE: PASS 9/9", lines)
        self.assertIn("APPLY_ELIGIBLE: YES", lines)
        self.assertIn("before=0/1 after=1/1", " ".join(lines))
        self.assertNotIn("sensor.temp", " ".join(lines))
        self.assertNotIn("snapshot.json", " ".join(lines))
        self.assertEqual(before, {p: p.read_bytes() for p in root.rglob("*") if p.is_file()})

    def test_selected_reference_apply_backups_and_only_changes_objects(self):
        from migrate_reference_plan import run, perform_apply
        from probe_b3_private_migration import _RESOURCES
        root, tests = self._migration_fixture()
        originals = {r: (root / r).read_bytes() for r in _RESOURCES}
        active = "knowledge/home_objects.yaml"
        snapshot = (root / "knowledge/snapshot.json").read_bytes()
        test_bytes = tests.read_bytes()
        lines = []
        with patch("migrate_reference_plan.private_test_files", return_value=[tests]), \
                patch.object(runner.rclpy, "init", create=True) as init:
            token = run(root, "snapshot.json", ["G01/C001"], emit=lambda _: None)
            self.assertTrue(perform_apply(root, "snapshot.json", ["G01/C001"], token, emit=lines.append))
            init.assert_not_called()
        backups = list((root / "migration_backups").glob("b4_*"))
        self.assertEqual(len(backups), 1)
        backup = backups[0]
        self.assertEqual(backup.stat().st_mode & 0o777, 0o700)
        for relative, raw in originals.items():
            saved = backup / relative
            self.assertEqual(saved.read_bytes(), raw)
            self.assertEqual(saved.stat().st_mode & 0o777, 0o600)
            if relative != active:
                self.assertEqual((root / relative).read_bytes(), raw)
        self.assertNotEqual((root / active).read_bytes(), originals[active])
        self.assertEqual((root / active).stat().st_mode & 0o777, 0o600)
        self.assertEqual((root / "knowledge/snapshot.json").read_bytes(), snapshot)
        self.assertEqual(tests.read_bytes(), test_bytes)
        self.assertFalse((root / ".b3_migration.lock").exists())
        self.assertIn("B3 PRIVATE PASS: 9/9", lines)
        self.assertIn("B4.4A APPLY PASS", " ".join(lines))
        self.assertNotIn("sensor.temp", " ".join(lines))

    def test_selected_reference_apply_rejects_changed_plan_before_backup(self):
        from migrate_reference_plan import run, perform_apply
        root, tests = self._migration_fixture()
        active = root / "knowledge/home_objects.yaml"
        with patch("migrate_reference_plan.private_test_files", return_value=[tests]):
            token = run(root, "snapshot.json", ["G01/C001"], emit=lambda _: None)
            # Even a harmless change of a source byte invalidates the plan.
            other = root / "config/actions.yaml"
            other.write_bytes(other.read_bytes() + b"\n# changed after preview\n")
            original = active.read_bytes()
            lines = []
            self.assertFalse(perform_apply(root, "snapshot.json", ["G01/C001"], token, emit=lines.append))
        self.assertEqual(active.read_bytes(), original)
        self.assertFalse(list((root / "migration_backups").glob("b4_*")))
        self.assertIn("PROPOSAL_ID_MISMATCH", " ".join(lines))

    def test_selected_reference_apply_lock_and_rollback(self):
        import os
        from migrate_reference_plan import run, perform_apply
        root, tests = self._migration_fixture()
        active = root / "knowledge/home_objects.yaml"
        original = active.read_bytes()
        lock = root / ".b3_migration.lock"
        with patch("migrate_reference_plan.private_test_files", return_value=[tests]):
            token = run(root, "snapshot.json", ["G01/C001"], emit=lambda _: None)
            lock.write_text("external")
            lines = []
            self.assertFalse(perform_apply(root, "snapshot.json", ["G01/C001"], token, emit=lines.append))
            self.assertIn("MIGRATION_LOCK_EXISTS", " ".join(lines))
            self.assertEqual(lock.read_text(), "external")
            lock.unlink()
            def replace_then_fail(staged, destination):
                os.replace(staged, destination)
                raise OSError("private error")
            lines = []
            self.assertFalse(perform_apply(root, "snapshot.json", ["G01/C001"], token,
                                           replace=replace_then_fail, emit=lines.append))
        self.assertIn("ROLLBACK PASS", lines)
        self.assertEqual(active.read_bytes(), original)
        self.assertFalse(lock.exists())
        self.assertEqual(len(list((root / "migration_backups").glob("b4_*"))), 1)
        self.assertNotIn("private error", " ".join(lines))

    def test_selected_reference_apply_rejects_climate_and_unverified_cover(self):
        from migrate_reference_plan import Proposal, apply_blockers
        for kind, effect, code, blocker in (
                ("climate", "ADD_UNASSIGNED", "CHOOSE_ZONE", "CLIMATE_PROFILE_REQUIRED"),
                ("climate", "ADD_OBJECT", "ADD_OBJECT_REVIEW", "CLIMATE_PROFILE_REQUIRED"),
                ("cover", "ADD_OBJECT", "COVER_TYPE_REVIEW", "COVER_TYPE_REVIEW")):
            with self.subTest(kind=kind, code=code):
                proposal = Proposal("", [("G01/C001", effect, kind, "fixture", "", "", code, ())],
                                    "", set(), set(), 0)
                self.assertIn(blocker, apply_blockers(proposal))

    def test_selected_reference_apply_blocks_climate_before_any_backup(self):
        from migrate_reference_plan import run, perform_apply
        root, tests = self._migration_fixture(extra_rows=[
            {"entity_id": "climate.new_demo", "friendly_name": "Chauffage exemple",
             "state": "heat", "attributes": {}},
        ])
        active = root / "knowledge/home_objects.yaml"
        data = yaml.safe_load(active.read_text())
        data["objects"] = [obj for obj in data["objects"] if obj["entity_id"] != "climate.example"]
        active.write_text(yaml.safe_dump(data))
        aliases = root / "config/aliases.yaml"
        data = yaml.safe_load(aliases.read_text())
        del data["devices"]["thermostat"]["entity_id"]
        aliases.write_text(yaml.safe_dump(data))
        tests.write_text(yaml.safe_dump({"tests": [{"text": "Règle la température thermostat à 21 °C",
            "expected": {"intent_type": "control", "action": "set_temperature", "device_class": "climate"}}]}))
        original = active.read_bytes()
        with patch("migrate_reference_plan.private_test_files", return_value=[tests]):
            lines = []
            token = run(root, "snapshot.json", ["G01/C001"], emit=lines.append)
            self.assertIn("CLIMATE_PROFILE_REQUIRED", " ".join(lines))
            lines = []
            self.assertFalse(perform_apply(root, "snapshot.json", ["G01/C001"], token, emit=lines.append))
        self.assertIn("CLIMATE_PROFILE_REQUIRED", " ".join(lines))
        self.assertFalse(list((root / "migration_backups").glob("b4_*")))
        self.assertEqual(active.read_bytes(), original)

    def _alias_review_fixture(self, stamp=None):
        from qbo_home_intent.alias_review import AliasReview
        fixture, _ = self._plan_fixture(extra_rows=[
            {"entity_id": "sensor.battery_demo", "friendly_name": "Ancien capteur fictif charge",
             "state": "52", "attributes": {"device_class": "battery", "unit_of_measurement": "%"}},
            {"entity_id": "sensor.battery_missing", "friendly_name": "Mesure batterie fictive",
             "state": "unavailable", "attributes": {"device_class": "battery", "unit_of_measurement": "%"}},
            {"entity_id": "sensor.unclassified", "friendly_name": "Autre niveau",
             "state": "50", "attributes": {"unit_of_measurement": "%"}},
            {"entity_id": "sensor.humidity_demo", "friendly_name": "Autre humidité",
             "state": "40", "attributes": {"device_class": "humidity", "unit_of_measurement": "%"}},
            {"entity_id": "sensor.power_demo", "friendly_name": "Production fictive",
             "state": "120", "attributes": {"device_class": "power", "unit_of_measurement": "W"}},
            {"entity_id": "sensor.energy_demo", "friendly_name": "Production cumulée fictive",
             "state": "5", "attributes": {"device_class": "energy", "unit_of_measurement": "kWh"}},
            {"entity_id": "sensor.volume_demo", "friendly_name": "Réserve fictive",
             "state": "12", "attributes": {"unit_of_measurement": "L"}},
        ], stamp=stamp)
        review = AliasReview(fixture.paths.__getitem__, fixture.root)
        old = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.archived_demo"})
        control = runner._normalize_expected({"intent_type": "control", "entity_id": "sensor.archived_demo"})
        active = runner._normalize_expected({"intent_type": "query", "entity_id": "sensor.temp"})
        suites = [[("quel état ancien capteur fictif", old, None),
                   ("allume ancien capteur fictif", control, None),
                   ("quelle température thermomètre", active, None)]]
        return fixture, review, suites

    def test_archived_query_review_quantity_explicit_and_private(self):
        fixture, review, suites = self._alias_review_fixture()
        from qbo_home_intent.alias_review import parse_specs
        original = {p: p.read_bytes() for p in fixture.root.rglob("*") if p.is_file()}
        profiles = parse_specs(["S01/T001=battery,power,energy,volume"])
        lines, local = [], []
        self.assertTrue(review.run(suites, profiles, emit=lines.append))
        self.assertTrue(review.run(suites, profiles, local_details=True, emit=local.append))
        report = " ".join(lines)
        self.assertIn("archived_query_cases=1 quantity_declared=1", report)
        self.assertIn("battery: candidates=3 lexical_hint=1 metadata_exact=2 unit_only_review=1 recorded_valid=2",
                      report)
        self.assertIn("power: candidates=2", report)
        self.assertIn("energy: candidates=1", report)
        self.assertIn("volume: candidates=1", report)
        for private in ("sensor.battery_demo", "sensor.archived_demo", "Ancien capteur", str(fixture.root)):
            self.assertNotIn(private, report)
        details = " ".join(local)
        self.assertIn("LOCAL S01/T001/battery/C001", details)
        self.assertIn("sensor.battery_demo", details)
        self.assertNotIn("sensor.humidity_demo", details)
        self.assertIn("RECORDED_NOT_VALID", details)
        self.assertEqual(lines[-1], local[-1])
        self.assertEqual(original, {p: p.read_bytes() for p in fixture.root.rglob("*") if p.is_file()})

    def test_archived_query_review_requires_explicit_measure_and_refuses_unrelated_cases(self):
        _, review, suites = self._alias_review_fixture()
        from qbo_home_intent.alias_review import parse_specs
        lines = []
        self.assertTrue(review.run(suites, emit=lines.append))
        self.assertIn("quantity=NEEDS_OPERATOR", " ".join(lines))
        self.assertNotIn("candidates=", " ".join(lines))
        self.assertFalse(review.run(suites, {"S01/T002": ("battery",)}, emit=lambda _: None))
        for specs in (["S01/T001=unknown"], ["S01/T001=power,power"],
                      ["S01/T001=power", "S01/T001=energy"]):
            with self.subTest(specs=specs), self.assertRaisesRegex(ValueError, "MEASURE_SPEC_INVALID"):
                parse_specs(specs)

    def test_archived_query_review_does_not_use_stale_capture(self):
        _, review, suites = self._alias_review_fixture(stamp="2000-01-01T00:00:00+00:00")
        lines = []
        self.assertFalse(review.run(suites, emit=lines.append))
        self.assertIn("SNAPSHOT_NOT_RECENT", " ".join(lines))

    def test_archived_query_review_cli_no_ros_and_incompatible_arguments(self):
        self.write([self.case(False)])
        with patch("qbo_home_intent.alias_review.AliasReview") as mocked, \
                patch.object(runner.rclpy, "init", create=True) as init, redirect_stdout(StringIO()):
            mocked.return_value.run.return_value = True
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--alias-review", "--snapshot", "fresh.json", "--measure", "S01/T001=power",
                             str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        init.assert_not_called()
        mocked.assert_called_once_with(snapshot="fresh.json")
        for args in (["--alias-review", "--read-only"], ["--alias-review", "--diagnose"],
                     ["--alias-review", "--reference-plan"], ["--alias-review", "--live"],
                     ["--measure", "S01/T001=power"], ["--alias-review", "--ros-args"]):
            with self.subTest(args=args), redirect_stderr(StringIO()), \
                    patch.object(runner.rclpy, "init", create=True) as init:
                with self.assertRaises(SystemExit) as exc:
                    runner.main(args)
                self.assertEqual(exc.exception.code, 2)
                init.assert_not_called()

    def _archived_migration_fixture(self):
        from migrate_archived_queries import AliasReview
        root, tests = self._migration_fixture(extra_rows=[
            {"entity_id": "sensor.charge_a", "friendly_name": "Charge fictive",
             "state": "52", "attributes": {"device_class": "battery", "unit_of_measurement": "%"}},
            {"entity_id": "sensor.charge_b", "friendly_name": "Autre charge",
             "state": "unavailable", "attributes": {"device_class": "battery", "unit_of_measurement": "%"}},
            {"entity_id": "sensor.production_a", "friendly_name": "Production fictive",
             "state": "800", "attributes": {"device_class": "power", "unit_of_measurement": "W"}},
            {"entity_id": "sensor.production_b", "friendly_name": "Autre production",
             "state": "1.5", "attributes": {"device_class": "power", "unit_of_measurement": "kW"}},
            {"entity_id": "sensor.reserve", "friendly_name": "Réserve fictive",
             "state": "12", "attributes": {"unit_of_measurement": "L"}},
        ])
        archive = root / "migration_backups/example/archived_aliases.yaml"
        source = {"devices": {}, "sensors": {}}
        cases = []
        for i, (term, quantity, targets) in enumerate((
                ("charge fictive", "battery", ["sensor.charge_a", "sensor.charge_b"]),
                ("production fictive", "power", ["sensor.production_a", "sensor.production_b"]),
                ("réserve fictive", "volume", ["sensor.reserve"])), 1):
            old = f"sensor.obsolete_{i}"
            source["sensors"][f"obsolete_{i}"] = {"entity_id": old, "aliases": [term]}
            cases.append({"text": (f"Combien y a-t-il de {term}" if quantity == "volume" else f"Quelle est la {term}"),
                          "expected": {"intent_type": "query", "entity_id": old}})
        archive.write_text(yaml.safe_dump(source, allow_unicode=True))
        tests.write_text("# preserve comment\n" + yaml.safe_dump({"tests": cases}, allow_unicode=True))
        review = AliasReview(lambda r: root / r, root, snapshot="snapshot.json")
        handles = []
        for i, (profile, targets) in enumerate((
                ("battery", ["sensor.charge_a", "sensor.charge_b"]),
                ("power", ["sensor.production_a", "sensor.production_b"]),
                ("volume", ["sensor.reserve"])), 1):
            entries = review.candidate_entries(f"sensor.obsolete_{i}", profile)
            handles.extend(f"S01/T{i:03d}/{profile}/C{n:03d}" for n, row in enumerate(entries, 1)
                           if row[0] in targets)
        self.assertEqual(len(handles), 5)
        return root, tests, handles, {"S01/T001": "list", "S01/T002": "sum"}

    def test_archived_migration_dry_run_and_inactive_groups(self):
        from migrate_archived_queries import prepare, run
        root, tests, handles, rules = self._archived_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines = []
        with patch("migrate_archived_queries.private_test_files", return_value=[tests]), \
                patch.object(runner.rclpy, "init", create=True) as init:
            plan = prepare(root, "snapshot.json", handles, rules)
            run(root, "snapshot.json", handles, rules, emit=lines.append)
            init.assert_not_called()
        self.assertEqual(original, {p: p.read_bytes() for p in root.rglob("*") if p.is_file()})
        data = yaml.safe_load(plan.candidate["knowledge/home_objects.yaml"])
        self.assertEqual(len(data["pending_read_groups"]), 2)
        groups = list(data["pending_read_groups"].values())
        self.assertEqual([g["aggregation"] for g in groups], ["list", "sum"])
        self.assertEqual(groups[1]["canonical_unit"], "W")
        self.assertTrue(all(g["status"] == "pending" and g["requires_all_valid"] for g in groups))
        self.assertTrue(all(not o["label_is_alias"] for o in data["objects"]
                            if o["entity_id"] in {"sensor.charge_a", "sensor.charge_b", "sensor.production_a",
                                                 "sensor.production_b", "sensor.reserve"}))
        self.assertEqual(plan.after - plan.before, {"S01/T003"})
        self.assertIn("PREDICTED B3 PRIVATE: PASS 9/9", lines)
        self.assertIn("group_drafts=2 single_aliases=1", " ".join(lines))
        self.assertNotIn("sensor.reserve", " ".join(lines))

    def test_archived_migration_apply_and_preserve_test_contracts(self):
        from migrate_archived_queries import run, perform_apply
        root, tests, handles, rules = self._archived_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines = []
        with patch("migrate_archived_queries.private_test_files", return_value=[tests]), \
                patch.object(runner.rclpy, "init", create=True) as init:
            token = run(root, "snapshot.json", handles, rules, emit=lambda _: None)
            self.assertTrue(perform_apply(root, "snapshot.json", handles, rules, token, emit=lines.append), lines)
            init.assert_not_called()
        backup, = (root / "migration_backups").glob("b4_*")
        for p, raw in original.items():
            saved = backup / p.relative_to(root)
            if saved.exists():
                self.assertEqual(saved.read_bytes(), raw)
                self.assertEqual(saved.stat().st_mode & 0o777, 0o600)
            if p not in (root / "knowledge/home_objects.yaml", root / "config/aliases.yaml", tests):
                self.assertEqual(p.read_bytes(), raw)
        self.assertEqual(tests.read_text().splitlines()[0], "# preserve comment")
        expected = yaml.safe_load(original[tests])
        expected["tests"][2]["expected"]["entity_id"] = "sensor.reserve"
        self.assertEqual(yaml.safe_load(tests.read_text()), expected)
        self.assertIn("B3 PRIVATE PASS: 9/9", lines)
        self.assertIn("B4.4B APPLY PASS", " ".join(lines))

    def test_archived_migration_requires_explicit_group_and_fresh_plan(self):
        from migrate_archived_queries import prepare, perform_apply
        root, tests, handles, rules = self._archived_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        with patch("migrate_archived_queries.private_test_files", return_value=[tests]):
            for selected, invalid, code in (
                    (handles, {}, "GROUP_SELECTION_RULE_REQUIRED"),
                    (handles, {"S01/T001": "sum", "S01/T002": "sum"}, "GROUP_QUANTITY_RULE_INVALID"),
                    (handles + [handles[-1]], rules, "SELECTION_INVALID")):
                with self.subTest(code=code), self.assertRaisesRegex(Exception, code):
                    prepare(root, "snapshot.json", selected, invalid)
            lines = []
            self.assertFalse(perform_apply(root, "snapshot.json", handles, rules, "0"*64, emit=lines.append))
        self.assertIn("PROPOSAL_ID_MISMATCH", " ".join(lines))
        self.assertEqual(original, {p: p.read_bytes() for p in root.rglob("*") if p.is_file()})

    def test_archived_migration_rolls_back_multiple_files(self):
        import os
        from migrate_archived_queries import run, perform_apply
        root, tests, handles, rules = self._archived_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        calls = []
        def replace_then_fail(staged, destination):
            os.replace(staged, destination)
            calls.append(destination)
            if len(calls) == 2:
                raise OSError("private failure")
        lines = []
        with patch("migrate_archived_queries.private_test_files", return_value=[tests]):
            token = run(root, "snapshot.json", handles, rules, emit=lambda _: None)
            self.assertFalse(perform_apply(root, "snapshot.json", handles, rules, token,
                                           replace=replace_then_fail, emit=lines.append))
        self.assertIn("ROLLBACK PASS", lines)
        self.assertEqual(len(calls), 2)
        self.assertTrue(all(p.read_bytes() == raw for p, raw in original.items()))
        self.assertFalse((root / ".b3_migration.lock").exists())
        self.assertNotIn("private failure", " ".join(lines))

    def _grammar_fixture(self):
        fixture = B3Tests()
        fixture.setUp()
        self.addCleanup(fixture.doCleanups)
        return fixture

    def test_control_property_inside_declared_phrase_is_not_sensor_target(self):
        fixture = self._grammar_fixture()
        extractor = fixture.node._extractor
        extractor._device_map["luminosite"] = {("sensor.power", "")}
        fixture.resolved("Règle la luminosité de la pièce alpha à 40 %",
                         "set_brightness", "light.example_a", {"brightness_pct": ("40", "%")})
        # The very same alias is still a valid independent read target.
        fixture.resolved("Quel est l'état luminosité", "read_state", "sensor.power")
        fixture.refused("Règle la luminosité wattmètre pièce alpha à 40 %")
        fixture.refused("Règle la luminosité luminosité pièce alpha à 40 %")

    def test_control_property_never_erases_other_meanings_or_infers_scope(self):
        fixture = self._grammar_fixture()
        extractor = fixture.node._extractor
        extractor._device_map["luminosite"] = {("sensor.power", ""), ("light.example_b", "light")}
        fixture.refused("Règle la luminosité de la pièce alpha à 40 %")
        extractor._device_map["luminosite"] = {("sensor.power", "")}
        fixture.refused("Règle la luminosité à 40 %", "TARGET_MISSING")
        fixture.resolved("Règle la luminosité spot à 40 %", "set_brightness",
                         "light.example_a", {"brightness_pct": ("40", "%")})

    def test_split_position_uses_known_target_and_validated_parameter(self):
        fixture = self._grammar_fixture()
        fixture.resolved("Positionne le volet de la pièce alpha à 30 %",
                         "set_position", "cover.example", {"position": ("30", "%")})
        fixture.resolved("Positionne le volet de la pièce 2 à 30,5 pour cent",
                         "set_position", "cover.example", {"position": ("30.5", "%")})
        intent = fixture.resolved("Positionne le volet pièce alpha à 90 %",
                                  "set_position", "cover.example", {"position": ("90", "%")})
        self.assertTrue(intent.confirmation_required)

    def test_split_position_refuses_wrong_scope_unit_or_compound(self):
        fixture = self._grammar_fixture()
        for text, reason in (
                ("Positionne le volet pièce alpha à 30 degrés", "UNIT_MISMATCH"),
                ("Positionne le volet pièce alpha à 101 %", "INVALID_PARAMETERS"),
                ("Positionne doucement le volet pièce alpha à 30 %", "UNRECOGNIZED_WORDS"),
                ("Positionne le volet pièce alpha à 30 % et 40 %", "VALUE_MISSING_OR_MULTIPLE"),
                ("Positionne le volet pièce alpha à 30 % demain", "COMPOUND_OR_CONDITIONAL"),
                ("Positionne le volet pièce alpha à 30 % ?", "QUERY_CONTROL_CONFLICT"),
                ("Positionne la lampe pièce alpha à 30 %", "ACTION_UNKNOWN"),
                ("Positionne pièce alpha à 30 %", "ACTION_UNKNOWN"),
                ("Positionne volet pièce alpha à 30 % et ferme volet", None)):
            with self.subTest(reason=reason, text=text):
                fixture.refused(text, reason)

    def test_split_variants_require_exact_declared_action(self):
        fixture = self._grammar_fixture()
        extractor = fixture.node._extractor
        del extractor._action_map["positionne a"]
        fixture.refused("Positionne le volet pièce alpha à 30 %", "ACTION_UNKNOWN")
        del extractor._action_map["regle la temperature"]
        fixture.refused("Règle thermostat pièce alpha à 21 degrés", "ACTION_UNKNOWN")

    def test_split_temperature_intent_is_not_permission_or_implied_setpoint(self):
        fixture = self._grammar_fixture()
        fixture.resolved("Règle le thermostat pièce alpha à 21,5 degrés",
                         "set_temperature", "climate.example", {"temperature": ("21.5", "°C")})
        fixture.refused("Règle le thermostat pièce alpha à 21 %", "ACTION_UNKNOWN")
        fixture.refused("Règle le thermostat pièce alpha à 21", "ACTION_UNKNOWN")
        fixture.refused("Règle le thermostat pièce alpha à 31 degrés",
                        "CAPABILITY_VALUE_REJECTED")
        fixture.node._extractor._device_map["chauffage"] = {("", "climate")}
        # One registered climate does not prove which climate the user means.
        result = fixture.parse("Règle le chauffage à 21 degrés")
        self.assertEqual(result.intent.intent_type, HomeIntent.INTENT_CONTROL)
        self.assertEqual(result.intent.action, "set_temperature")
        self.assertEqual(result.intent.reason_code, "TARGET_SCOPE_REQUIRED")
        self.assertFalse(result.intent.target.entity_id)
        fixture.refused("Règle le chauffage à 21 degrés", "TARGET_SCOPE_REQUIRED")

    def test_unspecified_adjustment_requires_action_not_an_invented_temperature(self):
        fixture = self._grammar_fixture()
        fixture.node._extractor._device_map["chauffage"] = {("", "climate")}
        result = fixture.parse("Règle le chauffage")
        intent = result.intent
        self.assertEqual(intent.intent_type, HomeIntent.INTENT_CONTROL)
        self.assertEqual(intent.target.device_class, "climate")
        self.assertEqual(intent.status, HomeIntent.STATUS_NEEDS_CLARIFICATION)
        self.assertEqual(intent.reason_code, "ACTION_UNSPECIFIED")
        self.assertEqual(intent.missing_slot, "action")
        self.assertFalse(intent.action)
        self.assertFalse(intent.parameters)
        self.assertFalse(result.result.success)
        self.assertIn("Quelle action", result.result.spoken_response)
        fixture.refused("Règle le chauffage", "ACTION_UNSPECIFIED")
        fixture.refused("Règle le chauffage automatiquement", "ACTION_UNKNOWN")
        fixture.refused("Règle le chauffage demain", "COMPOUND_OR_CONDITIONAL")

    def test_unscoped_generic_control_refuses_single_inventory_candidate(self):
        fixture = self._grammar_fixture()
        # Generic cover alias, with exactly one cover in the entire inventory.
        fixture.node._extractor._device_map["volet"] = {("", "cover")}
        for text in ("Ferme le volet", "Arrête le volet", "Positionne le volet à 30 %"):
            with self.subTest(text=text):
                result = fixture.parse(text)
                self.assertEqual(result.intent.status, HomeIntent.STATUS_NEEDS_CLARIFICATION)
                self.assertEqual(result.intent.reason_code, "TARGET_SCOPE_REQUIRED")
                self.assertEqual(result.intent.missing_slot, "area")
                self.assertFalse(result.intent.target.entity_id)
                fixture.refused(text, "TARGET_SCOPE_REQUIRED")
        fixture.resolved("Ferme le volet pièce alpha", "close", "cover.example")
        fixture.resolved("Ferme cover.example", "close", "cover.example")
        # No group control or live write is enabled by the new grammar.
        fixture.refused("Ferme tous les volets pièce alpha", "COMPOUND_OR_CONDITIONAL")

    def _opening_fixture(self, mode="step_by_step", use_binding=True, feedback=True, mapped=True):
        from qbo_home_intent.resolver import HomeResolver
        from qbo_home_intent.validator import IntentValidator
        fixture = self._grammar_fixture()
        objects = fixture.paths["knowledge/home_objects.yaml"]
        data = yaml.safe_load(objects.read_text())
        data["objects"].extend([
            {"entity_id": "binary_sensor.closed_example", "device_class": "binary_sensor",
             "label": "Contact fictif", "area": ""},
            {"entity_id": "switch.other_example", "device_class": "switch",
             "label": "Relais fictif B", "area": ""},
        ])
        if use_binding:
            data["opening_bindings"] = [{
                "command_entity_id": "switch.example", "area": "alpha", "command_mode": mode,
                **({"feedback_entity_id": "binary_sensor.closed_example",
                    "feedback_device_class": "opening",
                    "feedback_states": {"on": "not_closed", "off": "closed"} if mapped else {}}
                   if feedback else {}),
            }]
        objects.write_text(yaml.safe_dump(data))
        aliases = fixture.paths["config/aliases.yaml"]
        data = yaml.safe_load(aliases.read_text())
        data["devices"]["opening_a"] = {"entity_id": "switch.example", "aliases": ["ouvrant fictif"]}
        data["devices"]["opening_b"] = {"entity_id": "switch.other_example", "aliases": ["autre ouvrant"]}
        data["sensors"]["contact"] = {"entity_id": "binary_sensor.closed_example", "aliases": ["contact fictif"]}
        aliases.write_text(yaml.safe_dump(data))
        safety = fixture.paths["config/safety.yaml"]
        data = yaml.safe_load(safety.read_text())
        for entity in ("switch.example", "switch.other_example"):
            data["rules"].append({"entity_id": entity, "action": "turn_on", "risk_level": 2,
                                  "warning": "Confirmer l'opération fictive ?"})
        safety.write_text(yaml.safe_dump(data))
        fixture.node._resolver = HomeResolver(objects, fixture.paths["knowledge/virtual_objects.yaml"])
        fixture.node._validator = IntentValidator(fixture.paths["config/capabilities.yaml"], safety)
        fixture.node._extractor = SlotExtractor(fixture.paths["config/actions.yaml"],
            fixture.paths["config/areas.yaml"], aliases, objects=fixture.node._resolver.objects)
        fixture.executor._opening_commands = {b.command_entity_id for b in fixture.node._resolver.opening_bindings}
        fixture.executor._opening_feedback = {b.feedback_entity_id: b for b in fixture.node._resolver.opening_bindings
                                                if b.feedback_entity_id}
        return fixture

    def test_opening_routes_alias_to_exact_feedback_and_rejects_step_pulse(self):
        fixture = self._opening_fixture()
        intent = fixture.resolved("Quel est l'état de l'ouvrant fictif", "read_state",
                                  "binary_sensor.closed_example")
        self.assertEqual(intent.target.device_class, "binary_sensor")
        self.assertEqual(intent.target.area, "alpha")
        fixture.resolved("Quel est l'état contact fictif", "read_state", "binary_sensor.closed_example")
        fixture.refused("Ouvre ouvrant fictif", "OPENING_STEP_BY_STEP")
        fixture.refused("Ferme ouvrant fictif", "OPENING_STEP_BY_STEP")
        fixture.refused("Active ouvrant fictif", "OPENING_STEP_BY_STEP")
        fixture.refused("Ouvre contact fictif", "OPENING_FEEDBACK_READ_ONLY")
        fixture.refused("Quel est l'état switch.example", "OPENING_FEEDBACK_NOT_QUALIFIED")
        fixture.refused("Quel est l'état ouvrant fictif pièce bêta", "TARGET_NOT_FOUND_OR_CONFLICT")

    def test_opening_contact_reads_one_exact_entity_without_inventing_open(self):
        fixture = self._opening_fixture()
        parsed = fixture.parse("Quel est l'état ouvrant fictif")
        del fixture.executor._execute_read
        fixture.executor.read_state = Mock(return_value=(True, "on", '{"device_class":"opening"}'))
        from qbo_home_interfaces.srv import ExecuteHomeIntent
        result = fixture.node._handle_execute(ExecuteHomeIntent.Request(intent=parsed.intent, dry_run=False),
                                              ExecuteHomeIntent.Response())
        self.assertTrue(result.success)
        self.assertEqual(result.result.technical_message, "HA_OPENING_NOT_CLOSED")
        self.assertIn("n'est pas en position fermée", result.result.spoken_response)
        self.assertNotIn("est ouvert", result.result.spoken_response)
        self.assertFalse(result.result.affected_entities)
        fixture.executor.read_state.assert_called_once_with("binary_sensor.closed_example")
        for state, attrs, expected in (
                ("off", '{"device_class":"opening"}', "HA_OPENING_CLOSED"),
                ("unknown", '{}', "STATE_UNKNOWN"), ("unavailable", '{}', "STATE_UNAVAILABLE"),
                ("on", '{"device_class":"motion"}', "DEVICE_CLASS_MISMATCH"),
                ("on", '[]', "INVALID_ATTRIBUTES"), ("invalid", '{}', "STATE_INVALID")):
            with self.subTest(state=state, expected=expected):
                fixture.executor.read_state.return_value = (True, state, attrs)
                ok, _, code = fixture.executor.execute("read_state", "binary_sensor.closed_example",
                                                        "binary_sensor", {})
                self.assertEqual(code, expected)
                self.assertEqual(ok, expected == "HA_OPENING_CLOSED")
        fixture.executor.read_state.reset_mock()
        self.assertFalse(fixture.executor.execute("read_state", "switch.example", "switch", {})[0])
        self.assertFalse(fixture.executor.execute("turn_on", "switch.example", "switch", {}, dry_run=True)[0])
        fixture.executor.read_state.assert_not_called()

    def test_opening_missing_or_unqualified_feedback_never_reads_command(self):
        for feedback, mapped in ((False, False), (True, False)):
            with self.subTest(feedback=feedback):
                fixture = self._opening_fixture(feedback=feedback, mapped=mapped)
                fixture.refused("Quel est l'état ouvrant fictif", "OPENING_FEEDBACK_NOT_QUALIFIED")
                if feedback:
                    fixture.refused("Quel est l'état contact fictif", "OPENING_FEEDBACK_NOT_QUALIFIED")
                fixture.refused("Ouvre ouvrant fictif", "OPENING_STEP_BY_STEP")

    def test_opening_dedicated_hypothetical_command_still_requires_confirmation(self):
        from qbo_home_interfaces.srv import ExecuteHomeIntent
        fixture = self._opening_fixture(mode="dedicated_open")
        result = fixture.parse("Ouvre ouvrant fictif pièce alpha", execute=True)
        self.assertFalse(result.success)
        self.assertEqual(result.intent.action, "turn_on")
        self.assertTrue(result.intent.confirmation_required)
        self.assertEqual(result.intent.target.entity_id, "switch.example")
        self.assertEqual(result.result.status, IntentResult.STATUS_NEEDS_CONFIRMATION)
        result.intent.confirmation_required = False
        for dry_run in (True, False):
            reply = fixture.node._handle_execute(ExecuteHomeIntent.Request(intent=result.intent, dry_run=dry_run),
                                                 ExecuteHomeIntent.Response())
            self.assertFalse(reply.success)
            self.assertEqual(reply.result.status, IntentResult.STATUS_NEEDS_CONFIRMATION)
        fixture.node._executor.execute.assert_not_called()
        fixture.refused("Active ouvrant fictif", "OPENING_COMMAND_UNVERIFIED")
        fixture.refused("Ferme ouvrant fictif", "OPENING_COMMAND_UNVERIFIED")

    def test_opening_bindings_strict_cross_references_and_confirmation(self):
        from qbo_home_intent.reference_check import check_references
        fixture = self._opening_fixture(mode="dedicated_open")
        self.assertTrue(all(v == "PASS" for v in check_references(fixture.paths.__getitem__).values()))
        path = fixture.paths["knowledge/home_objects.yaml"]
        original = path.read_text()
        for change, code in (
                ({"command_entity_id": "light.example_a"}, "OPENING_COMMAND_INVALID"),
                ({"feedback_entity_id": "sensor.temp"}, "OPENING_FEEDBACK_INVALID"),
                ({"feedback_states": {"on": "open", "off": "not_closed"}}, "OPENING_STATE_MAP_INVALID"),
                ({"feedback_states": {"on": "closed", "off": "closed"}}, "OPENING_STATE_MAP_INVALID"),
                ({"area": "beta"}, "OPENING_AREA_CONFLICT"),
                ({"command_mode": "toggle_open"}, "OPENING_MODE_INVALID")):
            with self.subTest(code=code):
                data = yaml.safe_load(original)
                data["opening_bindings"][0].update(change)
                path.write_text(yaml.safe_dump(data))
                self.assertIn(code, check_references(fixture.paths.__getitem__)["cross references"])
        data = yaml.safe_load(original)
        data["opening_bindings"].append(data["opening_bindings"][0].copy())
        path.write_text(yaml.safe_dump(data))
        self.assertIn("OPENING_ENDPOINT_DUPLICATE", check_references(fixture.paths.__getitem__)["cross references"])
        path.write_text(original)
        safety = fixture.paths["config/safety.yaml"]
        data = yaml.safe_load(safety.read_text())
        data["rules"] = [r for r in data["rules"] if r.get("entity_id") != "switch.example"]
        safety.write_text(yaml.safe_dump(data))
        self.assertIn("OPENING_CONFIRMATION_REQUIRED", check_references(fixture.paths.__getitem__)["cross references"])

    def test_opening_review_uses_exact_existing_scenarios_without_guessing_feedback(self):
        from qbo_home_intent.opening_review import OpeningReview
        fixture = self._opening_fixture(use_binding=False)
        cases = [[
            ("Quel est l'état ouvrant fictif", runner._normalize_expected({
                "intent_type": "query", "entity_id": "binary_sensor.closed_example"}), None),
            ("Ouvre ouvrant fictif", runner._normalize_expected({
                "intent_type": "control", "action": "turn_on", "entity_id": "switch.example",
                "confirmation_required": True}), None),
            ("Ouvre autre ouvrant pièce bêta", runner._normalize_expected({
                "intent_type": "control", "action": "turn_on", "entity_id": "switch.other_example",
                "confirmation_required": True}), None),
            ("Quel est l'état autre ouvrant", runner._normalize_expected({
                "intent_type": "query", "entity_id": "sensor.temp"}), None),
        ]]
        review = OpeningReview(fixture.paths.__getitem__, fixture.root)
        before = {p: p.read_bytes() for p in fixture.root.rglob("*") if p.is_file()}
        lines, local = [], []
        with patch.object(runner.rclpy, "init", create=True) as init:
            self.assertTrue(review.run(cases, emit=lines.append))
            self.assertTrue(review.run(cases, local_details=True, emit=local.append))
            init.assert_not_called()
        report = " ".join(lines)
        self.assertIn("groups=2 feedback_candidates=1", report)
        self.assertIn("FEEDBACK_NOT_IDENTIFIED", report)
        self.assertIn("state_mapping=NEEDS_OPERATOR", report)
        self.assertNotIn("switch.example", report)
        self.assertNotIn("binary_sensor.closed_example", report)
        self.assertIn("LOCAL O01/F001", " ".join(local))
        self.assertEqual(lines[-1], local[-1])
        self.assertEqual(before, {p: p.read_bytes() for p in fixture.root.rglob("*") if p.is_file()})

    def test_opening_review_runner_never_initializes_ros(self):
        self.write([self.case(False)])
        with patch("qbo_home_intent.opening_review.OpeningReview") as mocked, \
                patch.object(runner.rclpy, "init", create=True) as init, redirect_stdout(StringIO()):
            mocked.return_value.run.return_value = True
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--opening-review", str(self.path)])
        self.assertEqual(exc.exception.code, 0)
        init.assert_not_called()
        for args in (["--opening-review", "--read-only"], ["--opening-review", "--diagnose"],
                     ["--opening-review", "--reference-plan"], ["--opening-review", "--alias-review"],
                     ["--opening-review", "--snapshot", "fresh.json"], ["--opening-review", "--ros-args"]):
            with self.subTest(args=args), redirect_stderr(StringIO()), \
                    patch.object(runner.rclpy, "init", create=True) as init:
                with self.assertRaises(SystemExit) as exc:
                    runner.main(args)
                self.assertEqual(exc.exception.code, 2)
                init.assert_not_called()

    def _opening_migration_fixture(self):
        import shutil
        from probe_b3_private_migration import _RESOURCES
        from migrate_opening_bindings import parse_bindings
        fixture = self._opening_fixture(use_binding=False)
        root = fixture.root
        for relative in _RESOURCES:
            destination = root / relative
            destination.parent.mkdir(exist_ok=True, parents=True)
            shutil.copyfile(fixture.paths[relative], destination)
        tests = root / "tests" / "opening.yaml"
        tests.parent.mkdir()
        cases = [
            {"text": "Quel est l'état ouvrant fictif", "expected": {
                "intent_type": "query", "entity_id": "binary_sensor.closed_example"}},
            {"text": "Ouvre ouvrant fictif", "expected": {
                "intent_type": "control", "action": "turn_on", "entity_id": "switch.example",
                "risk_level": 2, "confirmation_required": True, "warning": "Confirmer l'opération fictive ?"}},
            {"text": "Ouvre autre ouvrant pièce bêta", "expected": {
                "intent_type": "control", "action": "turn_on", "entity_id": "switch.other_example",
                "risk_level": 2, "confirmation_required": True, "warning": "Confirmer l'opération fictive ?"}},
            {"text": "Quel est l'état spot", "expected": {"intent_type": "query", "entity_id": "light.example_a"}},
        ]
        tests.write_text("# original comment\n" + yaml.safe_dump({"tests": cases}, allow_unicode=True, sort_keys=False))
        choices = parse_bindings(["O01=F001,raw_on_closed", "O02=binary_sensor.other_contact,contact_on_closed"])
        return root, tests, choices

    def test_opening_migration_raw_and_endstop_contracts_with_no_ha(self):
        from migrate_opening_bindings import prepare, run
        root, tests, choices = self._opening_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines = []
        with patch("migrate_opening_bindings.test_paths", return_value=[tests]), \
                patch.object(runner.rclpy, "init", create=True) as init:
            p = prepare(root, choices)
            run(root, choices, emit=lines.append)
            init.assert_not_called()
        data = yaml.safe_load(p.candidate["knowledge/home_objects.yaml"])
        self.assertEqual(len(data["opening_bindings"]), 2)
        self.assertEqual(data["opening_bindings"][0]["feedback_states"],
                         {"on": "indication_closed", "off": "indication_open"})
        self.assertEqual(data["opening_bindings"][1]["feedback_states"],
                         {"on": "closed", "off": "not_closed"})
        self.assertTrue(all(b["command_mode"] == "step_by_step" for b in data["opening_bindings"]))
        self.assertEqual(len(p.before), 1)
        self.assertEqual(len(p.same_contract), 2)
        self.assertEqual(len(p.after), 4)
        self.assertNotIn("binary_sensor.other_contact", " ".join(lines))
        self.assertIn("APPLY_ELIGIBLE: YES", lines)
        self.assertEqual(original, {p: p.read_bytes() for p in root.rglob("*") if p.is_file()})

    def test_opening_migration_apply_and_preserve_historical_questions(self):
        from migrate_opening_bindings import run, perform_apply
        root, tests, choices = self._opening_migration_fixture()
        original = tests.read_bytes()
        lines = []
        with patch("migrate_opening_bindings.test_paths", return_value=[tests]):
            token = run(root, choices, emit=lambda _: None)
            self.assertTrue(perform_apply(root, choices, token, emit=lines.append), lines)
        backup, = (root / "migration_backups").glob("b4_*")
        self.assertEqual((backup / "tests/opening.yaml").read_bytes(), original)
        data = yaml.safe_load(tests.read_text())["tests"]
        old = yaml.safe_load(original)["tests"]
        self.assertEqual([x["text"] for x in data], [x["text"] for x in old])
        self.assertEqual(data[0]["read"]["codes"],
                         ["HA_OPENING_INDICATION_CLOSED", "HA_OPENING_INDICATION_OPEN"])
        for case in data[1:3]:
            self.assertEqual(case["expected"]["action"], "open")
            self.assertEqual(case["expected"]["status"], "rejected")
            self.assertEqual(case["expected"]["reason_code"], "OPENING_STEP_BY_STEP")
            self.assertNotIn("confirmation_required", case["expected"])
        self.assertEqual(data[3], old[3])
        self.assertTrue(tests.read_text().startswith("# original comment"))
        self.assertIn("B3 PRIVATE PASS: 9/9", lines)

    def test_opening_migration_token_and_rollback(self):
        import os
        from migrate_opening_bindings import run, perform_apply
        root, tests, choices = self._opening_migration_fixture()
        original = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
        lines, calls = [], []
        def fail_second(staged, destination):
            os.replace(staged, destination)
            calls.append(destination)
            if len(calls) == 2:
                raise OSError("private failure")
        with patch("migrate_opening_bindings.test_paths", return_value=[tests]):
            token = run(root, choices, emit=lambda _: None)
            self.assertFalse(perform_apply(root, choices, "0"*64, emit=lines.append))
            self.assertIn("PROPOSAL_ID_MISMATCH", " ".join(lines))
            self.assertFalse(perform_apply(root, choices, token, replace=fail_second, emit=lines.append))
        self.assertIn("ROLLBACK PASS", lines)
        self.assertTrue(all(p.read_bytes() == raw for p, raw in original.items()))
        self.assertFalse((root / ".b3_migration.lock").exists())

    def test_instantaneous_opening_indication_does_not_assert_position(self):
        from qbo_home_intent.opening_bindings import OpeningBinding
        from qbo_home_intent.response_builder import format_opening_feedback
        binding = OpeningBinding("switch.example", "", "step_by_step", "binary_sensor.example",
                                 {"on": "indication_closed", "off": "indication_open"}, "")
        for state, code, word in (("on", "HA_OPENING_INDICATION_CLOSED", "fermé"),
                                  ("off", "HA_OPENING_INDICATION_OPEN", "ouvert")):
            ok, spoken, actual = format_opening_feedback(binding, state, "{}")
            self.assertTrue(ok)
            self.assertEqual(actual, code)
            self.assertIn("indique " + word + " à cet instant", spoken)
            self.assertNotIn("l'ouvrant est", spoken)
        self.assertFalse(format_opening_feedback(binding, "unknown", "{}")[0])

    def test_bounded_call_cancels(self):
        cli = Mock()
        future = cli.call_async.return_value
        future.done.return_value = False
        with patch.object(runner.rclpy, "spin_until_future_complete", create=True):
            self.assertIsNone(runner._call(Mock(), cli, Mock(), 1))
        future.cancel.assert_called_once()
        future.result.assert_not_called()

    def test_shutdown_normal_interrupts_cleanup(self):
        for interrupt in (KeyboardInterrupt, home_main.ExternalShutdownException):
            with self.subTest(interrupt=interrupt), \
                    patch.object(home_main.rclpy, "init", create=True), \
                    patch.object(home_main.rclpy, "try_shutdown", create=True) as shutdown, \
                    patch.object(home_main, "HomeIntentNode") as node, \
                    patch.object(home_main, "MultiThreadedExecutor") as executor:
                executor.return_value.spin.side_effect = interrupt
                home_main.main()
                executor.return_value.shutdown.assert_called_once()
                node.return_value.destroy_node.assert_called_once()
                shutdown.assert_called_once()

    def test_unexpected_error_not_suppressed(self):
        with patch.object(home_main.rclpy, "init", create=True), \
                patch.object(home_main.rclpy, "try_shutdown", create=True) as shutdown, \
                patch.object(home_main, "HomeIntentNode") as node, \
                patch.object(home_main, "MultiThreadedExecutor") as executor:
            executor.return_value.spin.side_effect = RuntimeError("unexpected")
            with self.assertRaises(RuntimeError):
                home_main.main()
            executor.return_value.shutdown.assert_called_once()
            node.return_value.destroy_node.assert_called_once()
            shutdown.assert_called_once()

    def test_startup_error_sanitized_and_shutdown(self):
        output = StringIO()
        with patch.object(home_main.rclpy, "init", create=True), \
                patch.object(home_main.rclpy, "try_shutdown", create=True) as shutdown, \
                patch.object(home_main, "HomeIntentNode", side_effect=ValueError("PRIVATE")), redirect_stderr(output):
            with self.assertRaises(SystemExit) as exc:
                home_main.main()
            self.assertEqual(exc.exception.code, 1)
            shutdown.assert_called_once()
            self.assertNotIn("PRIVATE", output.getvalue())


if __name__ == "__main__":
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(RunnerTests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    print(f"B4 RUNNER {'PASS' if result.wasSuccessful() else 'FAIL'}: "
          f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
    raise SystemExit(0 if result.wasSuccessful() else 1)
