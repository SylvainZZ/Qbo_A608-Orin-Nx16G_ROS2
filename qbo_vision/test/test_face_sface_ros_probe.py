"""Pure Python regression checks for synthetic SFace probe (no ROS)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from face_sface_ros_probe import (
    SYNTHETIC_PAIRS, SYNTHETIC_PERIOD_S, run_synthetic, synthetic_checks,
)


class SFaceProbeTests(unittest.TestCase):
    def simulate(self, publish_delays):
        now = [0.0]
        sent = []

        def send():
            sent.append(now[0])
            now[0] += publish_delays[len(sent)-1]

        def spin(seconds):
            self.assertGreater(seconds, 0)
            now[0] += seconds

        gaps = run_synthetic(send, spin, lambda: now[0])
        self.assertEqual(len(sent), SYNTHETIC_PAIRS)
        return gaps

    def counters(self):
        delta = dict.fromkeys((
            "Images received", "Observations received", "Pairs accepted",
            "Extraction eligible", "Inference attempts",
        ), SYNTHETIC_PAIRS)
        delta.update(dict.fromkeys((
            "Images rejected", "Observations rejected", "Audit rate skips",
            "Pairs rejected", "Stale extractions",
        ), 0))
        delta.update({"Input resets": 1, "Input timeouts": 1})
        latest = {"Timing window samples": "27", "Buffered images": "0",
                  "Pending observation": "No"}
        return delta, latest

    def test_pacing_subtracts_publish_time(self):
        gaps = self.simulate([.08]*SYNTHETIC_PAIRS)
        self.assertTrue(all(abs(g-SYNTHETIC_PERIOD_S)<1e-8 for g in gaps))

    def test_overrun_never_bursts(self):
        delays = [.08]*SYNTHETIC_PAIRS
        delays[0] = .45
        gaps = self.simulate(delays)
        self.assertAlmostEqual(gaps[0], .45)
        self.assertAlmostEqual(gaps[1], .30)

    def test_complete_stream(self):
        delta, latest = self.counters()
        self.assertTrue(all(synthetic_checks(delta, latest, [.3]*29).values()))

    def test_lost_pair_not_hidden_by_minimum(self):
        delta, latest = self.counters()
        delta["Pairs accepted"] = 29
        self.assertFalse(synthetic_checks(delta, latest, [.3]*29)[
            "All synthetic pairs delivered and processed"])

    def test_timeout_during_stream_rejected(self):
        delta, latest = self.counters()
        delta["Input timeouts"] = 2
        self.assertFalse(synthetic_checks(delta, latest, [.3]*29)[
            "Only final silence invalidates and clears buffers"])

    def test_bad_publisher_gap_rejected(self):
        delta, latest = self.counters()
        self.assertFalse(synthetic_checks(delta, latest, [.3]*28+[.5])[
            "Synthetic cadence within input and rate limits"])
        self.assertFalse(synthetic_checks(delta, latest, [.3]*28+[.1])[
            "Synthetic cadence within input and rate limits"])


if __name__ == "__main__":
    unittest.main()
