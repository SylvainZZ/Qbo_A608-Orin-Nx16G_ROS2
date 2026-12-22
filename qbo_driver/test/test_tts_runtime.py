import os
import sys
import tempfile
import threading
import time
import unittest
import wave
from pathlib import Path

from qbo_driver.tts_runtime import (
    TTSRequestItem, TTSError, run_checked, sink_exists, validate_timeout, wav_duration
)


class RuntimeTests(unittest.TestCase):
    def setUp(self):
        self.stop = threading.Event()

    def run_python(self, source, timeout=2.0, item=None):
        return run_checked([sys.executable, "-c", source], timeout, self.stop, item)

    def test_start_hook_only_on_spawn(self):
        calls = []
        run_checked([sys.executable, "-c", "pass"], 2, self.stop,
                    on_started=lambda: calls.append(True))
        self.assertEqual(calls, [True])
        with self.assertRaises(FileNotFoundError):
            run_checked(["/nonexistent-qbo-audio"], 2, self.stop,
                        on_started=lambda: calls.append(False))
        self.assertEqual(calls, [True])

    def test_success(self):
        self.assertEqual(self.run_python("print('ok')").strip(), "ok")

    def test_playback_failure_is_not_success(self):
        with self.assertRaisesRegex(TTSError, "exit 7.*No such entity"):
            self.run_python("import sys; print('No such entity', file=sys.stderr); sys.exit(7)")

    def test_timeout(self):
        start = time.monotonic()
        with self.assertRaisesRegex(TTSError, "timed out"):
            self.run_python("import time; time.sleep(20)", timeout=0.15)
        self.assertLess(time.monotonic() - start, 2)

    def test_expired_item_cannot_start(self):
        item = TTSRequestItem("test", "fr-FR", time.monotonic() - 1)
        with self.assertRaisesRegex(TTSError, "expired"):
            self.run_python("raise Exception('should not execute')", item=item)

    def test_deadline_kills_running_command(self):
        item = TTSRequestItem("test", "fr-FR", time.monotonic() + 0.15)
        with self.assertRaises(TTSError):
            self.run_python("import time; time.sleep(20)", item=item)

    def test_cancel_during_process(self):
        item = TTSRequestItem("test", "fr-FR", time.monotonic() + 10)
        timer = threading.Timer(0.15, item.cancel.set)
        timer.start()
        try:
            with self.assertRaisesRegex(TTSError, "cancelled"):
                self.run_python("import time; time.sleep(20)", item=item)
        finally:
            timer.join()

    def test_shutdown_during_process(self):
        timer = threading.Timer(0.15, self.stop.set)
        timer.start()
        try:
            with self.assertRaisesRegex(TTSError, "shutting down"):
                self.run_python("import time; time.sleep(20)")
        finally:
            timer.join()

    def test_invalid_timeouts(self):
        for value in (0, -1, float("inf"), float("nan")):
            with self.assertRaises(ValueError):
                validate_timeout(value)

    def test_sink_exact_match(self):
        output = "1\talsa_output.platform-sound.analog-stereo\tmodule-alsa-card.c\n"
        self.assertTrue(sink_exists(output, "alsa_output.platform-sound.analog-stereo"))
        self.assertFalse(sink_exists(output, "alsa_output.platform-sound"))
        self.assertFalse(sink_exists(output, "missing"))

    def test_wav_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.wav"
            with wave.open(str(path), "wb") as w:
                w.setnchannels(1)
                w.setsampwidth(2)
                w.setframerate(16000)
                w.writeframes(b"\0" * 32000)
            self.assertEqual(wav_duration(path), 1.0)
            path.write_bytes(path.read_bytes()[:-2])
            with self.assertRaisesRegex(TTSError, "Truncated"):
                wav_duration(path)

    def test_completion(self):
        item = TTSRequestItem("test", "fr-FR", time.monotonic() + 1)
        item.finish(False, "playback failed")
        self.assertTrue(item.done.is_set())
        self.assertFalse(item.ok)


if __name__ == "__main__":
    unittest.main()
