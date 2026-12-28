#!/usr/bin/env python3
"""B4.1: binary light state. Offline by default; explicit single live read."""
import argparse
import unittest
from unittest.mock import Mock, patch

# Reuse the generic fixture and optional ROS doubles, not private knowledge.
from probe_b1 import B1Tests, STUB
from qbo_home_interfaces.msg import HomeIntent, IntentResult
from qbo_home_interfaces.srv import ParseHomeCommand, ExecuteHomeIntent
from qbo_ha_interfaces.msg import EntityState
from qbo_ha_interfaces.srv import GetEntityState
from qbo_home_intent.executor import READ_FAILURE_CODES, light_state_response
from qbo_home_intent.execution_policy import validate_target


def qualifies(intent, expected=None):
    entity_id = intent.target.entity_id
    return (
        bool(intent.request_id)
        and intent.intent_type == HomeIntent.INTENT_QUERY
        and intent.status == HomeIntent.STATUS_RESOLVED
        and intent.action == "read_state"
        and intent.target.device_class == "light"
        and (expected is None or entity_id == expected)
        and validate_target(entity_id, "light", "read_state")
        and not intent.confirmation_required
        and not intent.parameters
    )


class B4Tests(unittest.TestCase):
    def setUp(self):
        self.fixture = B1Tests()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.executor = self.fixture.executor
        del self.executor._execute_read
        self.cli = self.executor._state_cli = Mock()
        self.cli.wait_for_service.return_value = True
        self.future = self.cli.call_async.return_value
        self.future.done.return_value = True
        self.set_state("on")

    def set_state(self, value, entity="light.exemple", domain="light"):
        response = GetEntityState.Response()
        response.success = True
        response.entity_state = EntityState(entity_id=entity, domain=domain, state=value)
        self.future.result.return_value = response

    def query(self):
        parsed = self.fixture.parse("etat lampe")
        self.assertTrue(parsed.success)
        self.assertFalse(parsed.result.success)
        self.assertEqual(parsed.result.status, IntentResult.STATUS_NOT_EXECUTED)
        self.assertTrue(qualifies(parsed.intent, "light.exemple"))
        self.cli.call_async.assert_not_called()
        return self.fixture.execute(parsed.intent)

    def verify(self, response, success, code):
        self.assertEqual(response.success, success)
        self.assertEqual(response.result.success, success)
        self.assertEqual(response.result.status, IntentResult.STATUS_SUCCESS if success
                         else IntentResult.STATUS_FAILED)
        self.assertFalse(response.result.affected_entities)
        self.assertEqual(response.result.error_code, "" if success else code)
        self.assertEqual(response.result.technical_message, code if success else "")
        self.cli.call_async.assert_called_once()
        self.assertEqual(self.cli.call_async.call_args.args[0].entity_id, "light.exemple")

    def test_on(self):
        response = self.query()
        self.verify(response, True, "HA_LIGHT_ON")
        self.assertEqual(response.result.spoken_response, light_state_response("on")[1])

    def test_off(self):
        self.set_state("off")
        response = self.query()
        self.verify(response, True, "HA_LIGHT_OFF")
        self.assertEqual(response.result.spoken_response, light_state_response("off")[1])

    def test_unknown(self):
        self.set_state("unknown")
        response = self.query()
        self.verify(response, False, "STATE_UNKNOWN")
        self.assertNotIn("éteinte", response.result.spoken_response)

    def test_unavailable(self):
        self.set_state("unavailable")
        response = self.query()
        self.verify(response, False, "STATE_UNAVAILABLE")
        self.assertNotIn("éteinte", response.result.spoken_response)

    def test_invalid_states(self):
        for state in ("", "OFF", "1", "on ", "removed", None, []):
            with self.subTest(state=state):
                self.assertEqual(light_state_response(state)[::2], (False, "STATE_INVALID"))
        self.set_state("removed")
        self.verify(self.query(), False, "STATE_INVALID")

    def test_wrong_entity(self):
        self.set_state("on", entity="light.exemple_b")
        self.verify(self.query(), False, "ENTITY_MISMATCH")

    def test_wrong_domain(self):
        self.set_state("on", domain="switch")
        self.verify(self.query(), False, "ENTITY_MISMATCH")

    def test_service_unavailable(self):
        self.cli.wait_for_service.return_value = False
        response = self.query()
        self.assertFalse(response.success)
        self.assertEqual(response.result.error_code, "NOT_CONNECTED")
        self.cli.call_async.assert_not_called()

    def test_disconnected(self):
        reply = GetEntityState.Response()
        reply.error_message = "DISCONNECTED"
        self.future.result.return_value = reply
        self.verify(self.query(), False, "DISCONNECTED")

    def test_session_changed(self):
        reply = GetEntityState.Response()
        reply.error_message = "SESSION_CHANGED"
        self.future.result.return_value = reply
        self.verify(self.query(), False, "SESSION_CHANGED")

    def test_bridge_timeout(self):
        reply = GetEntityState.Response()
        reply.error_message = "REQUEST_TIMEOUT"
        self.future.result.return_value = reply
        self.verify(self.query(), False, "REQUEST_TIMEOUT")

    def test_local_timeout_no_retry(self):
        with patch.object(self.executor, "_TIMEOUT_S", 0):
            self.verify(self.query(), False, "TIMEOUT")
        self.future.cancel.assert_called_once()
        self.future.result.assert_not_called()

    def test_not_found(self):
        reply = GetEntityState.Response()
        reply.error_message = "ENTITY_NOT_FOUND"
        self.future.result.return_value = reply
        self.verify(self.query(), False, "ENTITY_NOT_FOUND")

    def test_raw_error_not_exposed(self):
        reply = GetEntityState.Response()
        reply.error_message = "PRIVATE_PAYLOAD"
        self.future.result.return_value = reply
        response = self.query()
        self.verify(response, False, "READ_FAILED")
        self.assertNotIn("PRIVATE_PAYLOAD", response.result.spoken_response)

    def test_null_reply(self):
        self.future.result.return_value = None
        self.verify(self.query(), False, "INVALID_RESPONSE")

    def test_exception_not_exposed(self):
        self.future.result.side_effect = RuntimeError("PRIVATE_PAYLOAD")
        response = self.query()
        self.verify(response, False, "INTERNAL_ERROR")
        self.assertNotIn("PRIVATE_PAYLOAD", response.result.spoken_response)

    def test_other_read_missing_unit_refused(self):
        self.set_state("22.5", entity="sensor.exemple", domain="sensor")
        ok, _, code = self.executor.execute("read_temperature", "sensor.exemple", "temperature", {})
        self.assertFalse(ok)
        self.assertEqual(code, "UNIT_INVALID")
        self.cli.call_async.assert_called_once()

    def test_dry_run_local(self):
        response = self.fixture.execute(self.fixture.parse("etat lampe").intent, dry_run=True)
        self.assertTrue(response.success)
        self.assertEqual(response.result.status, IntentResult.STATUS_SIMULATED)
        self.cli.call_async.assert_not_called()

    def test_control_still_blocked(self):
        response = self.fixture.execute(self.fixture.parse("allume lampe").intent)
        self.assertFalse(response.success)
        self.assertEqual(response.result.error_code, "READ_ONLY")
        self.cli.call_async.assert_not_called()

    def test_live_preconditions(self):
        light = self.fixture.parse("etat lampe").intent
        self.assertTrue(qualifies(light))
        self.assertTrue(qualifies(light, "light.exemple"))
        self.assertFalse(qualifies(light, "light.exemple_b"))
        self.assertFalse(qualifies(self.fixture.parse("allume lampe").intent))
        self.assertFalse(qualifies(self.fixture.parse("etat lampe seconde").intent))
        light.target.entity_id = "switch.exemple"
        self.assertFalse(qualifies(light))
        light.target.entity_id = ""
        self.assertFalse(qualifies(light))
        light.target.entity_id = "light.exemple"
        light.confirmation_required = True
        self.assertFalse(qualifies(light))
        self.cli.call_async.assert_not_called()


def live_light():
    if STUB:
        print("B4 LIGHT LIVE STOP: ROS_REQUIRED")
        return 1
    import rclpy

    def stop(code):
        print("B4 LIGHT LIVE STOP:", code)
        return 1

    def call(node, cli, request):
        if not cli.wait_for_service(timeout_sec=5.0):
            return None
        future = cli.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20.0)
        if not future.done():
            future.cancel()
            return None
        return future.result()

    node = None
    try:
        # One natural-language question: the target must come from Home Intent.
        # The input is visible locally; never include it in a shared report.
        phrase = input("Question à Qbo : ").strip()
        if not phrase:
            return stop("INVALID_INPUT")
        rclpy.init()
        node = rclpy.create_node("probe_b4_light")
        parser = node.create_client(ParseHomeCommand, "/home_intent/parse")
        executor = node.create_client(ExecuteHomeIntent, "/home_intent/execute")
        parsed = call(node, parser, ParseHomeCommand.Request(
            text=phrase, session_id="", resolve=True, execute=False))
        if parsed is None:
            return stop("PARSE_NO_RESPONSE")
        if (not parsed.success or parsed.result.status != IntentResult.STATUS_NOT_EXECUTED
                or parsed.result.success or parsed.result.affected_entities
                or not qualifies(parsed.intent)):
            if parsed.intent.status == HomeIntent.STATUS_NEEDS_CLARIFICATION:
                return stop("NEEDS_CLARIFICATION")
            return stop("NOT_A_RESOLVED_LIGHT_QUERY")
        expected = parsed.intent.target.entity_id
        print("PARSE PASS: QUERY / read_state / light / unique target / no execution")
        print("Cible résolue (locale, ne pas partager) :", expected)
        # No retry, exactly one execute request using the resolved light.
        reply = call(node, executor, ExecuteHomeIntent.Request(intent=parsed.intent, dry_run=False))
        if reply is None:
            return stop("EXECUTE_NO_RESPONSE")
        result = reply.result
        if not reply.success or not result.success:
            code = result.error_code
            return stop(code if code in READ_FAILURE_CODES else "READ_REFUSED")
        if (result.status != IntentResult.STATUS_SUCCESS or result.error_code
                or result.request_id != parsed.intent.request_id or result.affected_entities
                or not qualifies(result.intent, expected)):
            return stop("RESULT_CONTRACT_MISMATCH")
        code = result.technical_message
        state = {"HA_LIGHT_ON": "on", "HA_LIGHT_OFF": "off"}.get(code)
        if state is None or result.spoken_response != light_state_response(state)[1]:
            return stop("RESULT_CONTRACT_MISMATCH")
        print(result.spoken_response)
        print("B4 LIGHT LIVE PASS:", code)
        return 0
    except (Exception, KeyboardInterrupt):
        return stop("INTERRUPTED_OR_INTERNAL_ERROR")
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--live-light", action="store_true", help="one explicit read on the ROS graph")
    args = parser.parse_args()
    if args.live_light:
        return live_light()
    print("B4.1 — offline light probe |", "ROS doubles" if STUB else "installed ROS interfaces", flush=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(B4Tests)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    print("B4 LIGHT {}: {}/{}".format("PASS" if result.wasSuccessful() else "FAIL",
          result.testsRun - len(result.failures) - len(result.errors), result.testsRun))
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())
