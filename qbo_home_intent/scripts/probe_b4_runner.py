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

from probe_b1 import STUB, HomeIntent, IntentResult
from probe_b3 import B3Tests
from probe_b4_light import B4Tests
from qbo_home_intent import runner_tests as runner
from qbo_home_intent.normalizer import normalize
from qbo_home_intent.slot_extractor import SlotExtractor
from qbo_home_intent.reference import ReferenceError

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

    def test_no_read_for_unmarked_case(self):
        result, call, _ = self.execute_cases(self.write([self.case(False)]), live=True)
        self.assertEqual(result, (1, 0, 0, True))
        call.assert_not_called()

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

    def test_read_only_without_declared_read_before_ros(self):
        self.write([self.case(False)])
        with patch.object(runner.rclpy, "init", create=True) as init, redirect_stdout(StringIO()):
            with self.assertRaises(SystemExit) as exc:
                runner.main(["--read-only", str(self.path)])
        self.assertEqual(exc.exception.code, 1)
        init.assert_not_called()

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
