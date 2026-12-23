"""Pure Python tests of passive bench statistics (no ROS or hardware)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from face_head_physical_probe import AXES, Bench, diagnostic_level, sample, load_profile, profile_from_params, profile_matches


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

    def test_profile_envelope(self):
        path = Path(__file__).resolve().parents[1] / "config" / "face_follower_fluidity_bench.yaml"
        expected, bounds = load_profile(path)
        self.assertEqual(bounds[AXES[1]], (-0.48, 0.25))
        self.assertTrue(profile_matches({k: str(v) for k, v in expected.items()}, expected))
        self.assertFalse(profile_matches({}, expected))
        self.assertFalse(profile_matches({**expected, "head_tilt_min_rad": -0.35}, expected))
        self.assertFalse(profile_matches({**expected, "head_max_speed": "nan"}, expected))
        b = Bench(bounds, expected["head_max_speed"])
        b.feedback(AXES, [0, -0.485], [0, 0], 10, 10, 0)
        b.command([AXES[1]], [-0.48], [0.12], 10, 10, 0.01)
        self.assertFalse(b.errors)
        b.command([AXES[1]], [-0.481], [0.12], 10.02, 10.02, 0.02)
        b.feedback(AXES, [0, -0.491], [0, 0], 10.03, 10.03, 0.03)
        self.assertEqual(b.errors["goal outside bench"], 1)
        self.assertEqual(b.errors["feedback outside bench window"], 1)

    def test_profile_rejects_excess_and_invalid(self):
        path = Path(__file__).resolve().parents[1] / "config" / "face_follower_fluidity_bench.yaml"
        expected, _ = load_profile(path)
        for key, value in (("head_tilt_min_rad", -0.49), ("head_max_speed", 0.31),
                           ("head_pan_max_rad", 0.71), ("head_pan_min_rad", True),
                           ("head_tilt_max_rad", float("nan")), ("head_pan_min_rad", 0.70)):
            with self.assertRaises(ValueError):
                profile_from_params({**expected, key: value})
        with self.assertRaises(ValueError):
            profile_from_params({})

    def test_candidate_policy(self):
        path = Path(__file__).resolve().parents[1] / "config" / "face_follower_fluidity_candidate.yaml"
        expected, bounds = load_profile(path)
        self.assertIs(expected["head_fluidity_enabled"], True)
        self.assertEqual(bounds[AXES[1]], (-0.48, 0.25))
        diag = {k: str(v).lower() for k, v in expected.items()}
        self.assertTrue(profile_matches(diag, expected))
        self.assertFalse(profile_matches({**diag, "head_fluidity_enabled": "false"}, expected))
        self.assertFalse(profile_matches({k: v for k, v in diag.items()
                                          if k != "head_fluidity_enabled"}, expected))
        with self.assertRaises(ValueError):
            profile_from_params({**expected, "head_fluidity_enabled": "true"})

    def test_trace_and_source_intervals(self):
        b = Bench(trace=True)
        b.trace_start = 100
        b.feedback(AXES, [0, -0.05], [0, 0], 10, 10, 100.01)
        b.command(AXES, [0.1, -0.1], [0.1, 0.1], 10.02, 10.03, 100.03)
        b.command([AXES[0]], [0.1], [0.1], 10.1, 10.11, 100.031)
        b.observation(3, 10.1, 10.11, 100.04, [0.5, 0.5])
        r = b.report(100, 100.1, "tracking")
        self.assertEqual(r["combined_messages"], 1)
        self.assertAlmostEqual(r["command_interval_ms"]["min"], 1)
        self.assertAlmostEqual(r["command_stamp_interval_ms"]["min"], 80)
        self.assertAlmostEqual(r["trace"]["feedback"][0]["t_s"], 0.01)
        self.assertEqual(r["trace"]["command"][0]["recent_feedback"][AXES[1]]["position_rad"], -0.05)
        self.assertEqual(r["trace"]["observation"][0]["center_normalized"], [0.5, 0.5])
        self.assertTrue(r["trace"]["complete"])
        self.assertNotIn("trace", self.b.report(0, 1, "idle"))

    def test_bounded_trace(self):
        from unittest.mock import patch
        b = Bench(trace=True)
        with patch("face_head_physical_probe.TRACE_LIMIT", 1):
            b.observation(3, 10, 10, 100)
            b.observation(3, 10.1, 10.1, 100.1)
        r = b.report(100, 100.2, "observe")
        self.assertEqual(len(r["trace"]["observation"]), 1)
        self.assertEqual(r["trace"]["dropped"], {"observation": 1})
        self.assertFalse(r["trace"]["complete"])

    def test_empty_tracking(self):
        self.assertFalse(self.b.report(0, 1, "tracking")["pass_observed_contract"])


if __name__ == "__main__":
    unittest.main()
