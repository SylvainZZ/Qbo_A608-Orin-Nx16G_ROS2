import unittest
from qbo_driver.listen_segmentation import (
    Segmenter, TTSGate, Utterance, reject_reason, diagnostic_health,
)


class SegmentationTests(unittest.TestCase):
    def make(self):
        return Segmenter(20, 15, 20, 40, 10000)

    def test_idle_never_times_out(self):
        s = self.make()
        for _ in range(3000):
            self.assertIsNone(s.feed(b"s", False))
        self.assertFalse(s.recording)
        self.assertEqual(len(s.pre), 15)

    def test_pre_roll_first_frame_once_and_pause(self):
        s = self.make()
        for _ in range(20):
            s.feed(b"p", False)
        for _ in range(10):
            s.feed(b"a", True)
        for _ in range(12):
            s.feed(b"b", False)
        for _ in range(10):
            s.feed(b"c", True)
        for _ in range(19):
            self.assertIsNone(s.feed(b"d", False))
        result = s.feed(b"d", False)
        self.assertEqual(result.pcm, b"p"*15+b"a"*10+b"b"*12+b"c"*10+b"d"*20)
        self.assertEqual(result.duration_ms, 1040)
        self.assertAlmostEqual(result.speech_ratio, 20/52)
        self.assertFalse(s.recording)

    def test_soft_limit_and_hard_cap(self):
        s = self.make()
        for _ in range(500):
            self.assertIsNone(s.feed(b"a", True))
        for _ in range(39):
            self.assertIsNone(s.feed(b"s", False))
        self.assertFalse(s.feed(b"s", False).hard_cap)
        for _ in range(749):
            self.assertIsNone(s.feed(b"a", True))
        self.assertTrue(s.feed(b"a", True).hard_cap)

    def test_reset_discards_old_audio(self):
        s = self.make()
        s.feed(b"old", True)
        s.reset()
        s.feed(b"new", True)
        for _ in range(19):
            s.feed(b"s", False)
        self.assertEqual(s.feed(b"s", False).pcm, b"new"+b"s"*20)

    def test_ratio_threshold_is_configurable(self):
        u = Utterance(b"", 600, 0.2, False)
        self.assertIsNone(reject_reason(u, 300, 0.15))
        self.assertEqual(reject_reason(u, 300, 0.25), "Low speech ratio")

    def test_invalid_configuration(self):
        with self.assertRaises(ValueError):
            Segmenter(25, 15, 20, 40, 10000)


class GateTests(unittest.TestCase):
    def test_complete_cycle_invalidates_inflight_transcription(self):
        g = TTSGate(500)
        token = g.generation
        g.update(True, 1)
        self.assertFalse(g.valid(token, 1.1))
        g.update(False, 2)
        self.assertTrue(g.blocked(2.49))
        self.assertFalse(g.blocked(2.5))
        self.assertFalse(g.valid(token, 10))
        self.assertTrue(g.valid(g.generation, 10))

    def test_duplicate_false_no_extended_margin(self):
        g = TTSGate(500)
        g.update(True, 1)
        g.update(False, 2)
        g.update(False, 2.4)
        self.assertFalse(g.blocked(2.5))


class DiagnosticTests(unittest.TestCase):
    def health(self, **kw):
        args = dict(state="IDLE", worker_alive=True, frame_age=0.01,
                    error="", inference_error="", recent_loss=False,
                    source_configured=True)
        args.update(kw)
        return diagnostic_health(**args)[0]

    def test_healthy(self):
        self.assertEqual(self.health(), 0)

    def test_dead_worker(self):
        self.assertEqual(self.health(worker_alive=False), 2)

    def test_no_recent_frame(self):
        self.assertEqual(self.health(frame_age=3.0), 2)
        self.assertEqual(self.health(frame_age=None), 2)

    def test_inference_failure(self):
        self.assertEqual(self.health(inference_error="GPU error"), 2)

    def test_frame_loss(self):
        self.assertEqual(self.health(recent_loss=True), 1)

    def test_starting(self):
        self.assertEqual(self.health(state="STARTING", frame_age=None), 1)


if __name__ == "__main__":
    unittest.main()
