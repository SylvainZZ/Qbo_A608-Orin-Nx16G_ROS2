"""Integration with actual Humble imports when available; no audio hardware."""
import importlib.util
import queue
import shutil
import struct
import wave
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROS_AVAILABLE = all(importlib.util.find_spec(m) is not None
                    for m in ("rclpy", "diagnostic_updater", "qbo_msgs"))

if ROS_AVAILABLE:
    from qbo_driver.tts_pico import PicoTTSNode
    from qbo_driver.tts_runtime import TTSError, TTSRequestItem


@unittest.skipUnless(ROS_AVAILABLE, "requires ROS 2 Humble environment")
class NodeTests(unittest.TestCase):
    def setUp(self):
        # Exercise the actual worker and service methods without creating a ROS
        # node or a physical audio stream. Bind only the methods they use.
        self.node = n = SimpleNamespace(
            _stop=threading.Event(), _q=queue.Queue(1),
            _accept_lock=threading.Lock(), _metrics_lock=threading.Lock(),
            _metrics=dict(accepted=0, completed=0, failed=0, rejected=0,
                          queue_full=False), get_logger=Mock(),
            _sanitize_text=lambda text: text.strip(), _pick_lang=lambda req: "fr-FR",
            _timeout=lambda name: 1.0,
            get_parameter=lambda name: SimpleNamespace(value=True),
        )
        for name in ("_on_say_request", "_finish_item", "_worker_loop", "stop_worker"):
            setattr(n, name, getattr(PicoTTSNode, name).__get__(n))
        n._process_item = Mock()
        n._worker = threading.Thread(target=n._worker_loop)
        n._worker.start()

    def tearDown(self):
        self.node.stop_worker()

    def test_service_success_and_failure(self):
        n = self.node
        req = SimpleNamespace(sentence="Bonjour")
        self.assertTrue(n._on_say_request(req, SimpleNamespace()).success)
        n._process_item.side_effect = TTSError("Playback exit 1")
        self.assertFalse(n._on_say_request(req, SimpleNamespace()).success)
        self.assertEqual(n._metrics["failed"], 1)
        self.assertEqual(n._metrics["completed"], 1)

    def test_worker_survives_unexpected_error(self):
        n = self.node
        req = SimpleNamespace(sentence="Bonjour")
        n._process_item.side_effect = [ValueError("bad map"), None]
        self.assertFalse(n._on_say_request(req, SimpleNamespace()).success)
        self.assertTrue(n._on_say_request(req, SimpleNamespace()).success)


@unittest.skipUnless(ROS_AVAILABLE, "requires ROS 2 Humble environment")
class PlaybackPipelineTests(unittest.TestCase):
    def exercise(self, enabled, malformed=False, visual=False, playback_failure=False):
        metrics, activity, played = {}, [], []
        n = SimpleNamespace(
            _stop=threading.Event(), _bin_pico2wave="pico2wave",
            _bin_sox="sox", _bin_paplay="paplay",
            _backend=lambda: "pulse", _timeout=lambda name: 10.0,
            _resolve_sink=lambda item: "test_sink",
            _normalization_settings=lambda: (enabled, -3.0, 6.0),
            _set_metrics=lambda **values: metrics.update(values),
            _publish_tts_active=activity.append,
            preprocess_text=lambda text: text,
            _prepare_mouth=lambda wav, item: None,
        )
        item = TTSRequestItem("Bonjour", "fr-FR", time.monotonic() + 10)
        visual_events = []
        if visual:
            def prepare(wav, _):
                self.assertTrue(wav.endswith("tts_normalized.wav"))
                with wave.open(wav, "rb") as w:
                    self.assertAlmostEqual(struct.unpack("<3h", w.readframes(3))[0], 23197, delta=1)
                return SimpleNamespace(
                    start=lambda: visual_events.append("start"),
                    finish=lambda: visual_events.append("finish"),
                    stop=threading.Event(), thread=object())
            n._prepare_mouth = prepare

        def fake_run(cmd, timeout, stop, request, on_started=None):
            if cmd[0] == "pico2wave":
                with wave.open(cmd[4], "wb") as w:
                    w.setnchannels(1)
                    w.setsampwidth(1 if malformed else 2)
                    w.setframerate(48000)
                    w.writeframes(b"abc" if malformed else struct.pack("<3h", 14833, -12000, 0))
            elif cmd[0] == "sox":
                shutil.copyfile(cmd[1], cmd[-1])
            elif cmd[0] == "paplay":
                if on_started:
                    on_started()
                if playback_failure:
                    raise TTSError("playback failed")
                with wave.open(cmd[-1], "rb") as w:
                    played.extend(struct.unpack("<3h", w.readframes(3)))
            else:
                self.fail(f"unexpected command: {cmd}")

        with patch("qbo_driver.tts_pico.run_checked", side_effect=fake_run):
            if malformed:
                with self.assertRaises(TTSError):
                    PicoTTSNode._process_item(n, item)
            elif playback_failure:
                with self.assertRaisesRegex(TTSError, "playback failed"):
                    PicoTTSNode._process_item(n, item)
            else:
                PicoTTSNode._process_item(n, item)
        if visual:
            self.assertEqual(visual_events, ["start", "finish"])
        return metrics, activity, played

    def test_normalization_before_playback(self):
        metrics, activity, played = self.exercise(True)
        self.assertEqual(activity, [True, False])
        self.assertAlmostEqual(played[0], 23197, delta=1)
        self.assertAlmostEqual(metrics["peak_after"], -3.0, places=3)
        self.assertEqual(metrics["normalization_state"], "Normalized")

    def test_disabled_preserves_original_samples(self):
        metrics, activity, played = self.exercise(False)
        self.assertEqual(activity, [True, False])
        self.assertEqual(played, [14833, -12000, 0])
        self.assertEqual(metrics["normalization_state"], "Disabled")

    def test_visual_after_normalization(self):
        _, activity, played = self.exercise(True, visual=True)
        self.assertEqual(activity, [True, False])
        self.assertTrue(played)

    def test_visual_cleanup_on_audio_failure(self):
        _, activity, played = self.exercise(True, visual=True, playback_failure=True)
        self.assertEqual(activity, [True, False])
        self.assertFalse(played)

    def test_normalization_failure_never_activates_playback(self):
        metrics, activity, played = self.exercise(True, malformed=True)
        self.assertEqual(activity, [])
        self.assertEqual(played, [])
        self.assertEqual(metrics["normalization_state"], "Failed")


if __name__ == "__main__":
    unittest.main()
