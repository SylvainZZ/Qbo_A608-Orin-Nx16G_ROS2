"""Integration with actual Humble imports when available; no audio hardware."""
import importlib.util
import queue
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROS_AVAILABLE = all(importlib.util.find_spec(m) is not None
                    for m in ("rclpy", "diagnostic_updater", "qbo_msgs"))

if ROS_AVAILABLE:
    from qbo_driver.tts_pico import PicoTTSNode
    from qbo_driver.tts_runtime import TTSError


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


if __name__ == "__main__":
    unittest.main()
