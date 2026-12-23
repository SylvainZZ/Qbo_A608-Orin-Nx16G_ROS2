"""Pure Python tests of passive bench statistics (no ROS or hardware)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from face_head_physical_probe import AXES, Bench, diagnostic_level, sample


class PhysicalProbeTests(unittest.TestCase):
    def setUp(self):
        self.b = Bench()
        for i in range(10):
            t = i*0.1
            self.b.feedback(AXES, [0.1, -0.1], [0.05, 0.06], 10+t, 10+t, t)

    def test_humble_diagnostic_levels(self):
        for level in range(4):
            self.assertEqual(diagnostic_level(bytes([level])), level)

    def test_integer_diagnostic_levels(self):
        for level in range(4):
            self.assertEqual(diagnostic_level(level), level)
            self.assertEqual(diagnostic_level(bytearray([level])), level)

    def test_invalid_diagnostic_levels(self):
        for value in (b"", b"00", b"\xff", -1, 4, True, "0", None):
            with self.assertRaises(ValueError):
                diagnostic_level(value)

    def test_idle(self):
        self.assertTrue(self.b.report(0, 1, "idle")["pass_observed_contract"])

    def test_tracking(self):
        self.b.states[3] = 1
        self.b.command([AXES[0]], [0.2], [0.25], 10.91, 10.91, 0.91)
        r = self.b.report(0, 1, "tracking")
        self.assertTrue(r["pass_observed_contract"])
        self.assertAlmostEqual(r["axes"][AXES[0]]["goal_delta_from_recent_feedback_rad"]["max"], 0.1)
        self.assertEqual(r["axes"][AXES[0]]["actual_abs_speed_rad_s"]["max"], 0.05)

    def test_unexpected_command(self):
        self.b.command([AXES[0]], [0.2], [0.25], 10.91, 10.91, 0.91)
        self.assertFalse(self.b.report(0, 1, "idle")["pass_observed_contract"])

    def test_invalid_speed_and_goal(self):
        self.b.command([AXES[1]], [0.9], [0.9], 10.91, 10.91, 0.91)
        self.assertEqual(self.b.errors["command speed outside bench"], 1)
        self.assertEqual(self.b.errors["goal outside bench"], 1)

    def test_outside_goal_evidence(self):
        self.b.command([AXES[1]], [-0.353], [0.15], 10.91, 10.91, 0.91)
        r = self.b.report(0, 1, "observe")
        self.assertFalse(r["pass_observed_contract"])
        self.assertEqual(r["outside_goals"], [{
            "axis": AXES[1], "position_rad": -0.353, "speed_rad_s": 0.15,
            "source_stamp_s": 10.91, "last_feedback_rad": -0.1}])

    def test_invalid_vectors(self):
        for names, p, v in (([AXES[0]], [0], [0]), (AXES, [0], []),
                            (AXES, [0, float("nan")], [])):
            with self.assertRaises(ValueError):
                sample(names, p, v, True)

    def test_velocity_unavailable(self):
        b = Bench()
        b.feedback(AXES, [0, 0], [], 10, 10, 0)
        self.assertEqual(b.report(0, 0.1, "idle")["axes"][AXES[0]]["actual_abs_speed_rad_s"]["count"], 0)

    def test_silence(self):
        self.assertFalse(self.b.report(0, 1.5, "observe")["pass_observed_contract"])

    def test_bad_stamp(self):
        self.b.feedback(AXES, [0, 0], [], 9, 11, 1)
        self.assertFalse(self.b.report(0, 1, "observe")["pass_observed_contract"])

    def test_feedback_outside_window(self):
        self.b.feedback(AXES, [0.8, 0], [], 11, 11, 1)
        self.assertEqual(self.b.errors["feedback outside bench window"], 1)

    def test_base_message(self):
        self.b.base_messages = 1
        self.assertFalse(self.b.report(0, 1, "observe")["pass_observed_contract"])

    def test_empty_tracking(self):
        self.assertFalse(self.b.report(0, 1, "tracking")["pass_observed_contract"])


if __name__ == "__main__":
    unittest.main()
