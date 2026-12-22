"""Regression of the ROS bench predicates without ROS or physical hardware."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from qboard2_ros_probe import (  # noqa: E402
    color_confirmed, command_confirmed, disarm_confirmed, mask_confirmed,
    quiet, response_sequence, test_completed,
)


def diagnostic(**values):
    base = {
        "Feedback": "Firmware sample", "Test active": "False",
        "Test state": "COMPLETED", "Test sequence": "1",
        "Accepted command sequence": "7", "Command observed": "True",
        "Last command": "mask", "Last command result": "1",
        "Requested mask": "0", "Acknowledged mask": "0", "Manual mask": "0",
        "Active mask": "0", "Requested mask confirmed": "True",
        "Mode": "IDLE", "Animation armed": "False", "Animation lease": "False",
        "Watchdog expired": "False",
    }
    return base | values


class ProbeTest(unittest.TestCase):
    def test_three_successive_sequences(self):
        for sequence in (2, 3, 4):
            previous = diagnostic(**{"Test sequence": str(sequence - 1)})
            self.assertFalse(test_completed(previous, sequence))
            pending = diagnostic(**{"Test sequence": str(sequence), "Test state": "PENDING"})
            self.assertFalse(test_completed(pending, sequence))
            running = pending | {"Test state": "RUNNING", "Test active": "True", "Mode": "TEST"}
            self.assertFalse(test_completed(running, sequence))
            complete = running | {"Test state": "COMPLETED", "Test active": "False", "Mode": "IDLE"}
            self.assertTrue(test_completed(complete, sequence))

    def test_reject_future_sequence_and_unknown_feedback(self):
        self.assertFalse(test_completed(diagnostic(**{"Test sequence": "3"}), 2))
        self.assertFalse(test_completed(diagnostic(Feedback="Unavailable"), 1))
        self.assertFalse(test_completed(diagnostic(**{"Test active": "N/A"}), 1))
        self.assertFalse(test_completed(diagnostic(**{"Test state": "UNCONFIRMED"}), 1))
        self.assertFalse(quiet(diagnostic(**{"Test state": "N/A"})))

    def test_zero_mask_in_test_is_not_idle(self):
        s = diagnostic(Mode="TEST", **{"Test active": "True", "Test state": "RUNNING"})
        self.assertFalse(mask_confirmed(s, 7, 0))

    def test_value_unchanged_requires_new_ack(self):
        s = diagnostic()
        self.assertFalse(mask_confirmed(s, 8, 0))
        s["Accepted command sequence"] = "8"
        s["Command observed"] = "False"
        self.assertFalse(mask_confirmed(s, 8, 0))
        s["Command observed"] = "True"
        self.assertTrue(mask_confirmed(s, 8, 0))
        s["Last command result"] = "-12"
        self.assertFalse(mask_confirmed(s, 8, 0))

    def test_wrong_value_or_wrong_command(self):
        self.assertFalse(mask_confirmed(diagnostic(**{"Manual mask": "32"}), 7, 0))
        self.assertFalse(mask_confirmed(diagnostic(Mode="EXPRESSION"), 7, 0))
        self.assertFalse(command_confirmed(diagnostic(), 7, "disarm"))

    def test_cleanup_disarm_is_new_and_observed(self):
        s = diagnostic(**{"Last command": "disarm"})
        self.assertTrue(disarm_confirmed(s, 7))
        self.assertFalse(disarm_confirmed(s, 8))
        self.assertFalse(disarm_confirmed(s | {"Command observed": "False"}, 7))
        self.assertFalse(disarm_confirmed(s | {"Test state": "PENDING"}, 7))
        self.assertFalse(disarm_confirmed(s | {"Watchdog expired": "True"}, 7))

    def test_cleanup_nose_off_requires_its_own_ack(self):
        s = diagnostic(**{"Last command": "color", "color_code": "0",
                          "requested_color_code": "0", "acknowledged_color_code": "0",
                          "Requested color confirmed": "True"})
        self.assertTrue(color_confirmed(s, 7, 0))
        self.assertFalse(color_confirmed(s, 8, 0))
        self.assertFalse(color_confirmed(s | {"Test active": "True"}, 7, 0))
        self.assertFalse(color_confirmed(s | {"Last command result": "-12"}, 7, 0))

    def test_service_sequence(self):
        self.assertEqual(response_sequence("Mouth test accepted (asynchronous); sequence=12"), 12)
        for value in ("old message", "test; sequence=0", "test; sequence=-1", "test; sequence=NaN"):
            with self.assertRaises(RuntimeError):
                response_sequence(value)


if __name__ == "__main__":
    unittest.main()
