#!/usr/bin/env python3
"""B1 offline security probe. No ROS node, sockets, private files or HA calls.

Default uses installed ROS message/service classes. --stub-ros tests Python
logic only on hosts without ROS; it does not qualify ROS serialization.
"""
from __future__ import annotations

import copy
from pathlib import Path
import sys
import tempfile
from types import MethodType, ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml


ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT / "qbo_home_intent"), str(ROOT / "qbo_home_assistant")]


def _install_stubs():
    """Minimal message/service doubles, installed only in this probe process."""
    def message(filename):
        fields, constants = {}, {}
        for raw in filename.read_text().splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            kind, name = line.split()
            if "=" in name:
                key, value = name.split("=")
                constants[key] = int(value)
            elif kind.endswith("[]"):
                fields[name] = []
            elif kind == "string":
                fields[name] = ""
            elif kind == "bool":
                fields[name] = False
            elif kind.startswith("uint") or kind.startswith("float"):
                fields[name] = 0
            elif kind.endswith("/Time"):
                fields[name] = SimpleNamespace(sec=0, nanosec=0)
            else:
                fields[name] = None
        def init(self, **kwargs):
            self.__dict__.update(copy.deepcopy(fields))
            self.__dict__.update(kwargs)
        return type(filename.stem, (), {"__init__": init, **constants})

    def module(name, **attrs):
        result = ModuleType(name)
        result.__dict__.update(attrs)
        sys.modules[name] = result
        return result

    module("rclpy")
    module("rclpy.node", Node=object)
    module("rclpy.callback_groups", ReentrantCallbackGroup=object)
    module("rclpy.qos", QoSProfile=object, DurabilityPolicy=object, ReliabilityPolicy=object)
    module("builtin_interfaces")
    module("builtin_interfaces.msg", Time=lambda: SimpleNamespace(sec=0, nanosec=0))
    for package in ("qbo_home_interfaces", "qbo_ha_interfaces"):
        module(package)
        messages = {p.stem: message(p) for p in (ROOT / package / "msg").glob("*.msg")}
        module(package + ".msg", **messages)
        # The probe never spins or serializes; doubles duck-type service values.
        def service():
            return SimpleNamespace(
                Request=lambda **kw: SimpleNamespace(**kw),
                Response=lambda: SimpleNamespace(success=False, error_message="", result="",
                                                  affected_entities=[]),
            )
        module(package + ".srv", **{p.stem: service() for p in (ROOT / package / "srv").glob("*.srv")})


STUB = "--stub-ros" in sys.argv
if STUB:
    sys.argv.remove("--stub-ros")
    _install_stubs()

from builtin_interfaces.msg import Time
from qbo_home_interfaces.msg import HomeIntent, HomeParameter, IntentResult
from qbo_home_interfaces.srv import ParseHomeCommand, ResolveHomeIntent, ExecuteHomeIntent
from qbo_ha_interfaces.srv import CallHaService
from qbo_home_assistant.ha_bridge_node import HaBridgeNode
from qbo_home_intent.home_intent_node import HomeIntentNode
from qbo_home_intent.executor import HomeExecutor
from qbo_home_intent.execution_policy import family_matches, validate_parameters, validate_target
from qbo_home_intent.classifier import IntentClassifier
from qbo_home_intent.slot_extractor import SlotExtractor
from qbo_home_intent.resolver import HomeResolver
from qbo_home_intent.validator import IntentValidator
from qbo_home_intent.dialogue_context import DialogueContextManager
from qbo_home_intent.response_builder import ResponseBuilder
from qbo_home_intent import runner_tests


class B1Tests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        def fixture(name, data):
            path = root / name
            path.write_text(yaml.safe_dump(data))
            return path
        actions = fixture("actions.yaml", {
            "control": {"turn_on": {"verbs": ["allume"]},
                        "turn_off": {"verbs": ["eteins"]}},
            "query": {"read_state": {"verbs": ["etat"]},
                      "read_temperature": {"verbs": ["quelle temperature"]}},
        })
        areas = fixture("areas.yaml", {"areas": {"piece_exemple": {"aliases": ["piece exemple"]}}})
        aliases = fixture("aliases.yaml", {
            "devices": {
                "lampe": {"aliases": ["lampe"], "device_class": "light", "entity_id": "light.exemple"},
                "lampebis": {"aliases": ["seconde"], "device_class": "light", "entity_id": "light.exemple_b"},
            },
            "sensors": {"thermo": {"aliases": ["thermometre"], "entity_id": "sensor.exemple"}},
        })
        objects = fixture("objects.yaml", {"objects": [
            {"entity_id": "light.exemple", "area": "piece_exemple", "device_class": "light", "label": "Lampe exemple"},
            {"entity_id": "light.exemple_b", "area": "piece_exemple", "device_class": "light", "label": "Seconde exemple"},
            {"entity_id": "sensor.exemple", "area": "piece_exemple", "device_class": "temperature", "label": "Thermometre exemple"},
        ]})
        virtual = fixture("virtual.yaml", {"virtual_objects": []})
        caps = fixture("capabilities.yaml", {"capabilities": {
            "light": {"actions": ["turn_on", "turn_off", "read_state"]},
            "sensor": {"read_only": True, "actions": []},
        }})
        risk = fixture("safety.yaml", {
            "risk_levels": {0: {"requires_confirmation": False}, 2: {"requires_confirmation": True}},
            "rules": [{"entity_id": "light.exemple_b", "action": "turn_on",
                       "risk_level": 2, "warning": "Confirmer la simulation fictive ?"}],
        })
        self.node = SimpleNamespace(
            _classifier=IntentClassifier(actions), _extractor=SlotExtractor(actions, areas, aliases),
            _resolver=HomeResolver(objects, virtual), _validator=IntentValidator(caps, risk),
            _response=ResponseBuilder(), _context=DialogueContextManager(),
            get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
            get_logger=lambda: Mock(),
        )
        self.executor = object.__new__(HomeExecutor)
        self.executor._execute_read = Mock(return_value=(True, "Mesure fictive.", "MOCK"))
        self.node._executor = Mock(wraps=self.executor)
        for name in ("_parse", "_resolve", "_build_status_result", "_refusal", "_execute",
                     "_handle_parse", "_handle_resolve", "_handle_execute"):
            setattr(self.node, name, MethodType(getattr(HomeIntentNode, name), self.node))

    def parse(self, phrase, execute=False, resolve=True):
        return self.node._handle_parse(
            ParseHomeCommand.Request(text=phrase, session_id="probe", resolve=resolve, execute=execute),
            ParseHomeCommand.Response(),
        )

    def execute(self, intent, dry_run=False):
        return self.node._handle_execute(
            ExecuteHomeIntent.Request(intent=intent, dry_run=dry_run), ExecuteHomeIntent.Response()
        )

    def assert_blocked(self, result, code):
        self.assertFalse(result.success)
        self.assertEqual(result.result.error_code, code)
        self.assertFalse(result.result.affected_entities)
        self.node._executor.execute.assert_not_called()
        self.executor._execute_read.assert_not_called()

    def test_constants(self):
        self.assertEqual((HomeIntent.INTENT_CONTROL, HomeIntent.INTENT_QUERY), (1, 2))
        self.assertEqual((IntentResult.STATUS_NOT_EXECUTED, IntentResult.STATUS_SIMULATED), (5, 6))

    def test_parse_without_execution_not_a_successful_action(self):
        response = self.parse("allume lampe")
        self.assertTrue(response.success)
        self.assertFalse(response.result.success)
        self.assertEqual(response.result.status, IntentResult.STATUS_NOT_EXECUTED)
        self.node._executor.execute.assert_not_called()

    def test_parse_execute_low_risk_blocked(self):
        self.assert_blocked(self.parse("allume lampe", execute=True), "READ_ONLY")

    def test_parse_execute_confirmation_blocked(self):
        response = self.parse("allume seconde", execute=True)
        self.assert_blocked(response, "NEEDS_CONFIRMATION")
        self.assertEqual(response.result.status, IntentResult.STATUS_NEEDS_CONFIRMATION)
        self.assertIn("Confirmer", response.result.spoken_response)

    def test_no_confirmation_escape_via_direct_execute(self):
        intent = self.parse("allume seconde").intent
        intent.confirmation_required = False
        intent.risk_level = 0
        self.assert_blocked(self.execute(intent), "NEEDS_CONFIRMATION")

    def test_no_confirmation_escape_via_dry_run(self):
        intent = self.parse("allume seconde").intent
        intent.confirmation_required = False
        self.assert_blocked(self.execute(intent, dry_run=True), "NEEDS_CONFIRMATION")

    def test_direct_execute_low_risk_blocked(self):
        self.assert_blocked(self.execute(self.parse("allume lampe").intent), "READ_ONLY")

    def test_dry_run_for_control_is_local(self):
        result = self.execute(self.parse("allume lampe").intent, dry_run=True)
        self.assertTrue(result.success)
        self.assertEqual(result.result.status, IntentResult.STATUS_SIMULATED)
        self.assertEqual(result.result.error_code, "SIMULATED")
        self.assertFalse(result.result.affected_entities)
        self.executor._execute_read.assert_not_called()

    def test_dry_run_for_read_is_local(self):
        result = self.execute(self.parse("etat lampe").intent, dry_run=True)
        self.assertTrue(result.success)
        self.assertEqual(result.result.status, IntentResult.STATUS_SIMULATED)
        self.executor._execute_read.assert_not_called()

    def test_forged_target_refused(self):
        intent = self.parse("allume lampe").intent
        intent.target.entity_id = "light.exemple_b"
        self.assert_blocked(self.execute(intent, dry_run=True), "INTENT_MISMATCH")

    def test_forged_action_refused(self):
        intent = self.parse("etat lampe").intent
        intent.action = "turn_on"
        intent.intent_type = HomeIntent.INTENT_CONTROL
        self.assert_blocked(self.execute(intent), "INTENT_MISMATCH")

    def test_forged_parameter_refused(self):
        intent = self.parse("allume lampe").intent
        intent.parameters = [HomeParameter(name="value", value="100")]
        self.assert_blocked(self.execute(intent, dry_run=True), "INTENT_MISMATCH")

    def test_unresolved_request_refused(self):
        intent = self.parse("allume lampe", resolve=False).intent
        self.assert_blocked(self.execute(intent, dry_run=True), "INTENT_MISMATCH")

    def test_missing_request_identifier_refused(self):
        intent = self.parse("allume lampe").intent
        intent.request_id = ""
        self.assert_blocked(self.execute(intent, dry_run=True), "INTENT_MISMATCH")

    def test_resolve_rebuilds_slots_from_text(self):
        intent = self.parse("etat lampe", resolve=False).intent
        intent.action = "turn_on"
        intent.intent_type = HomeIntent.INTENT_CONTROL
        resp = self.node._handle_resolve(ResolveHomeIntent.Request(intent=intent, session_id="probe"),
                                         ResolveHomeIntent.Response())
        self.assertTrue(resp.success)
        self.assertEqual(resp.resolved_intent.action, "read_state")
        self.node._executor.execute.assert_not_called()

    def test_question_classified_as_control_action_refused(self):
        self.assert_blocked(self.parse("est ce que allume lampe", execute=True), "REJECTED")

    def test_cancellation_cannot_execute(self):
        self.assert_blocked(self.parse("annule allume lampe", execute=True), "CANCELLED")

    def test_unknown_intent_cannot_execute(self):
        self.assert_blocked(self.parse("bonjour", execute=True), "REJECTED")

    def test_ambiguous_intent_cannot_execute(self):
        self.assert_blocked(self.parse("allume piece exemple", execute=True), "NEEDS_CLARIFICATION")

    def test_valid_read_still_reaches_fake_read(self):
        response = self.parse("etat lampe", execute=True)
        self.assertTrue(response.success)
        self.executor._execute_read.assert_called_once()
        self.assertFalse(response.result.affected_entities)

    def test_readonly_temperature_sensor_is_readable(self):
        response = self.parse("quelle temperature thermometre", execute=True)
        self.assertTrue(response.success)
        self.executor._execute_read.assert_called_once()

    def test_unknown_capability_and_empty_action_refused(self):
        self.assertFalse(self.node._validator.validate_action("inconnu", "turn_on")[0])
        self.assertFalse(self.node._validator.validate_action("light", "")[0])
        self.assertFalse(self.node._validator.validate_action("sensor", "turn_on")[0])
        self.assertTrue(self.node._validator.confirmation_required(99))

    def test_target_domain_and_action_must_match(self):
        self.assertFalse(validate_target("", "light", "turn_on"))
        self.assertFalse(validate_target("switch.exemple", "light", "turn_on"))
        self.assertFalse(validate_target("light.exemple", "light", "open"))
        self.assertFalse(validate_target("light.exemple,light.exemple_b", "light", "turn_on"))
        self.assertFalse(validate_target("light.*", "light", "turn_on"))

    def test_numeric_invalid_parameters_refused(self):
        for params in ({}, {"brightness_pct": "101"}, {"value": "-1"},
                       {"value": "NaN"}, {"value": "Infinity"}, {"value": "1e9"},
                       {"value": "50", "brightness_pct": "50"}):
            with self.subTest(params=params):
                self.assertFalse(validate_parameters("set_brightness", params))
        self.assertTrue(validate_parameters("set_brightness", {"brightness_pct": "50"}))

    def test_duplicate_parameters_and_units_refused_at_boundary(self):
        intent = self.parse("allume lampe").intent
        intent.parameters = [HomeParameter(name="value", value="1"), HomeParameter(name="value", value="2")]
        result = self.node._execute(intent, dry_run=True)
        self.assertEqual(result.error_code, "INVALID_PARAMETERS")
        intent.parameters = [HomeParameter(name="value", value="1", unit="unknown")]
        result = self.node._execute(intent, dry_run=True)
        self.assertEqual(result.error_code, "INVALID_PARAMETERS")

    def test_executor_has_no_write_client(self):
        node = Mock()
        executor = HomeExecutor(node)
        self.assertEqual(node.create_client.call_count, 1)
        self.assertEqual(node.create_client.call_args.args[1], "/ha_bridge/get_entity_state")
        self.assertFalse(hasattr(executor, "_call_cli"))
        result = executor.execute("turn_on", "light.exemple", "light", {})
        self.assertEqual((result[0], result[2]), (False, "READ_ONLY"))
        node.create_client.return_value.call_async.assert_not_called()

    def test_bridge_never_schedules_any_write(self):
        fake = SimpleNamespace(_ha_client=Mock(), _loop=Mock())
        fake._ha_client.call_service.side_effect = AssertionError("Unexpected bridge call")
        for entity, domain, service, payload in (
            ("light.exemple", "light", "turn_on", "{}"),
            ("", "light", "turn_off", "{}"),
            ("", "homeassistant", "restart", "{}"),
            ("light.exemple", "light", "turn_on", "invalid JSON"),
        ):
            with self.subTest(domain=domain, service=service):
                req = CallHaService.Request(entity_id=entity, domain=domain, service=service, service_data=payload)
                resp = HaBridgeNode._srv_call_service(fake, req, CallHaService.Response())
                self.assertFalse(resp.success)
                self.assertTrue(resp.error_message.startswith("READ_ONLY"))
                self.assertEqual(resp.result, "")
        fake._ha_client.call_service.assert_not_called()

    def test_runner_live_disabled_before_ros_init(self):
        with patch.object(sys, "argv", ["runner_tests", "--live"]), patch.object(
            runner_tests.rclpy, "init", create=True
        ) as init, patch("sys.stderr"):
            with self.assertRaises(SystemExit) as exc:
                runner_tests.main()
            self.assertEqual(exc.exception.code, 2)
            init.assert_not_called()


if __name__ == "__main__":
    print("B1 — offline probe | " + ("STUB ROS (Python only)" if STUB else "installed ROS interfaces"))
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(B1Tests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    print(f"B1 {'PASS' if result.wasSuccessful() else 'FAIL'}: "
          f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
    sys.exit(0 if result.wasSuccessful() and result.testsRun else 1)
