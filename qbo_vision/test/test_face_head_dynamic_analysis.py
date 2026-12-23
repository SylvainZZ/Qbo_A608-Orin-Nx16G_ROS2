"""Pure tests for dynamic evidence, no motor or ROS dependencies."""
import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from face_head_dynamic_analysis import calibration, optical_errors, dynamic_summary, episodes, gaps
from face_head_physical_probe import Bench, AXES


class DynamicAnalysisTests(unittest.TestCase):
    def test_projection(self):
        c = calibration("camera", 640, 480, [462, 0, 325, 0, 0, 468, 233, 0, 0, 0, 1, 0])
        self.assertEqual(optical_errors(c, "camera", 640, 480, 325, 233), [0, 0])
        pan, tilt = optical_errors(c, "camera", 640, 480, 425, 333)
        self.assertAlmostEqual(pan, -math.atan2(100, 462))
        self.assertAlmostEqual(tilt, math.atan2(100, 468))
        self.assertIsNone(optical_errors(c, "other", 640, 480, 425, 333))
        self.assertIsNone(optical_errors(c, "camera", 320, 240, 100, 100))
        self.assertIsNone(optical_errors(c, "camera", 640, 480, float("nan"), 100))

    def test_invalid_calibration(self):
        self.assertIsNone(calibration("camera", 640, 480, [0]*12))
        self.assertIsNone(calibration("", 640, 480, [0]*12))
        self.assertIsNone(calibration("camera", 640, 480, []))

    def test_interruption_and_reacquisition(self):
        rows = [{"t_s": t, "state": state} for t, state in
                [(0, 1), (.1, 3), (.3, 0), (.4, 1), (.6, 3), (.8, 2)]]
        events = episodes(rows, 1)
        self.assertEqual(len(events), 2)
        self.assertTrue(events[0]["reacquired"])
        self.assertAlmostEqual(events[0]["duration_s"], .3)
        self.assertFalse(events[1]["reacquired"])
        self.assertAlmostEqual(events[1]["duration_s"], .2)

    def test_gap_and_zero_source(self):
        rows = [{"t_s": t, "stamp_s": stamp} for t, stamp in
                [(0, 10), (.1, 0), (.3, 10.31)]]
        self.assertEqual(len(gaps(rows, "stamp_s")), 1)
        self.assertAlmostEqual(gaps(rows, "stamp_s")[0]["gap_s"], .31)
        self.assertEqual(gaps(rows, "t_s"), [])

    def test_dynamic_passive_trace(self):
        b = Bench(dynamic=True)
        for i in range(7):
            t = i*.1
            b.feedback(AXES, [t*.4, -.1], [.32, 0.],
                       10+t, 10+t, t)
            b.observation(3, 10+t, 10+t, t, [.5, .5], [.2, 0.])
        b.command([AXES[0]], [.26], [.3], 10.61, 10.61, .61)
        b.record("follower", .61, 10.61, state=0, head_enabled=True, base_enabled=False)
        b.record("diagnostic", .62, 10.62, name="face_follower", level=1,
                 message="test", values={})
        r = b.report(0, .7, "tracking")
        d = r["dynamic"]
        self.assertTrue(r["pass_observed_contract"])  # command limit, not measured speed
        self.assertEqual(d["follower_inhibited_with_recent_tracking"], [.61])
        self.assertEqual(d["diagnostic_non_ok"]["face_follower"]["count"], 1)
        a = d["axes"][AXES[0]]
        self.assertEqual(a["commands_near_speed_ceiling"], 1)
        self.assertEqual(len(a["reported_speed_above_command_ceiling"]), 7)
        self.assertEqual(a["large_optical_error_samples_gt_0_15rad"], 7)
        self.assertAlmostEqual(a["position_window_abs_speed_rad_s"]["max"], .4)
        self.assertGreater(a["position_windows_above_command_ceiling"], 0)

    def test_absence_not_zero_error(self):
        t = {"observation": [], "command": [], "feedback": [], "complete": False}
        r = dynamic_summary(t, .3, {AXES[0]: (-.7, .7), AXES[1]: (-.48, .25)}, 1.)
        self.assertIsNone(r["axes"][AXES[0]]["optical_error_abs_rad"]["max"])
        self.assertEqual(r["diagnostic_sources"], [])
        self.assertFalse(r["trace_complete"])
        self.assertEqual(r["observation_boundary_silence_s"]["final"], 1.)

    def test_feedback_discontinuity_excluded(self):
        b = Bench(dynamic=True)
        for t, p in [(0, 0), (.1, .01), (.6, .3), (.7, .31)]:
            b.feedback(AXES, [p, 0], [], 10+t, 10+t, t)
        r = b.report(0, .8, "observe")["dynamic"]
        self.assertEqual(r["axes"][AXES[0]]["position_window_abs_speed_rad_s"]["count"], 0)
        self.assertEqual(r["axes"][AXES[0]]["reported_speed_above_command_ceiling"], [])

    def test_legacy_trace_compatibility(self):
        b = Bench(trace=True)
        b.observation(3, 10, 10, 0, [.5, .5])
        r = b.report(0, .1, "observe")
        self.assertNotIn("dynamic", r)
        self.assertNotIn("optical_error_rad", r["trace"]["observation"][0])
        self.assertNotIn("follower", r["trace"])


if __name__ == "__main__":
    unittest.main()
