"""D6 readiness/reporting regressions; no ROS, no actual robot."""
import contextlib
import io
import sys
import types
import unittest
from unittest.mock import Mock, patch

from qbo_social import dialogue_contract_check as probe


class ProbeTest(unittest.TestCase):
    def test_partial_and_complete(self):
        for completed, post in ((0, False), (0, True), (11, True), (12, False)):
            self.assertFalse(probe.result_ok([], completed, 12, post))
        self.assertFalse(probe.result_ok(["interrupted"], 12, 12, True))
        self.assertTrue(probe.result_ok([], 12, 12, True))

    def test_diagnostics_distinguish_missing_and_wrong(self):
        key = probe.LISTEN_STATUS
        fields = {"Route verified": "True", "Audio stream": "Active", "Transcript logging": "False"}
        self.assertFalse(probe.gates_ok(probe.diagnostic_checks({}, key, fields, 10)))
        observed = {key: (9, 0, {"Route verified": "True", "Audio stream": "Active"})}
        checks = probe.diagnostic_checks(observed, key, fields, 10)
        self.assertTrue(checks[f"{key} / Route verified"][0])
        self.assertFalse(checks[f"{key} / Transcript logging"][0])
        observed[key][2]["Transcript logging"] = "False"
        self.assertTrue(probe.gates_ok(probe.diagnostic_checks(observed, key, fields, 10)))
        self.assertFalse(probe.gates_ok(probe.diagnostic_checks(observed, key, fields, 13)))
        observed[key] = (9, 2, observed[key][2])
        self.assertFalse(probe.gates_ok(probe.diagnostic_checks(observed, key, fields, 10)))

    def test_interrupt_never_prints_pass(self):
        ros = types.ModuleType("rclpy")
        ros.init, ros.try_shutdown = Mock(), Mock()
        node = Mock()
        node.get_node_names.return_value = []
        node.get_publishers_info_by_topic.return_value = []
        ros.create_node = Mock(return_value=node)
        executors = types.ModuleType("rclpy.executors")
        executor = Mock()
        executor.spin_once.side_effect = KeyboardInterrupt
        executors.SingleThreadedExecutor = Mock(return_value=executor)
        executors.ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})
        diagnostic_msgs = types.ModuleType("diagnostic_msgs")
        diagnostic_types = types.ModuleType("diagnostic_msgs.msg")
        diagnostic_types.DiagnosticArray = object
        simulated_ros = {"rclpy": ros, "rclpy.executors": executors,
                         "diagnostic_msgs": diagnostic_msgs, "diagnostic_msgs.msg": diagnostic_types}
        client = Mock()
        client.client.service_is_ready.return_value = False
        output = io.StringIO()
        with patch.dict(sys.modules, simulated_ros), patch.object(probe, "DialogueClient", return_value=client), \
                patch.object(sys, "argv", ["probe", "--wait-ready", "10"]), contextlib.redirect_stdout(output):
            result = probe.main()
        self.assertEqual(result, 130)
        self.assertIn(f"Synthetic cases passed: 0/{len(tuple(probe.cases()))}", output.getvalue())
        self.assertIn("===== RESULT =====\nFAIL", output.getvalue())
        self.assertIn("Interrupted", output.getvalue())
        self.assertNotIn("===== RESULT =====\nPASS", output.getvalue())
        node.destroy_node.assert_called_once()


if __name__ == "__main__":
    unittest.main(verbosity=2)

