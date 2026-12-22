"""Pure animation scheduling and bounded request tests; no ROS or audio."""
import threading
import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock

from qbo_driver.tts_mouth_envelope import EnvelopeConfig, MouthEnvelope, MouthFrame
from qbo_driver.tts_mouth_playback import AnimationPlayback, BEGIN, LEVEL, END, call_frame, validate_offset


def envelope():
    return MouthEnvelope(1000, 1, 200, EnvelopeConfig(),
                         tuple(MouthFrame(i*40, 40, -20.0, i, i) for i in range(5)))


class PlaybackTests(unittest.TestCase):
    def make(self, request=None, offset=0, cancelled=lambda: False):
        self.calls, self.metrics = [], {}
        def send(op, session, level, cancel):
            self.calls.append((op, session, level, time.monotonic()))
            if request:
                request(op, session, level, cancel)
        return AnimationPlayback(envelope(), send, self.metrics.update, offset, cancelled=cancelled)

    def test_normal(self):
        a = self.make()
        a.start()
        a.thread.join(1)
        self.assertFalse(a.thread.is_alive())
        self.assertEqual([x[0] for x in self.calls], [BEGIN]+[LEVEL]*5+[END])
        self.assertEqual([x[2] for x in self.calls if x[0]==LEVEL], list(range(5)))
        self.assertEqual(len({x[1] for x in self.calls}), 1)
        self.assertEqual(self.metrics["mouth_frames"], 5)
        self.assertEqual(self.metrics["mouth_state"], "Finished")

    def test_late_frames_not_replayed(self):
        def slow(op, *_):
            if op==BEGIN:
                time.sleep(.105)
        a = self.make(slow)
        a.start()
        a.thread.join(1)
        levels = [x[2] for x in self.calls if x[0]==LEVEL]
        self.assertGreaterEqual(levels[0], 2)
        self.assertEqual(self.metrics["mouth_skipped"]+len(levels), 5)

    def test_failed_begin_still_closes(self):
        def fail(op, *_):
            if op==BEGIN:
                raise RuntimeError("no ACK")
        a = self.make(fail)
        a.start()
        a.thread.join(1)
        self.assertEqual([x[0] for x in self.calls], [BEGIN, END])
        self.assertEqual(self.metrics["mouth_state"], "Failed")

    def test_failed_level_no_rearm(self):
        def fail(op, *_):
            if op==LEVEL:
                raise RuntimeError("NACK")
        a = self.make(fail)
        a.start()
        a.thread.join(1)
        self.assertEqual([x[0] for x in self.calls], [BEGIN, LEVEL, END])
        self.assertIn("NACK", self.metrics["mouth_error"])

    def test_early_stop(self):
        started = threading.Event()
        def send(op, *_):
            if op==LEVEL:
                started.set()
        a = self.make(send)
        a.start()
        self.assertTrue(started.wait(1))
        a.finish()
        self.assertEqual(self.calls[-1][0], END)
        self.assertLess(self.metrics["mouth_frames"], 5)

    def test_stop_before_delayed_start(self):
        a = self.make(offset=150)
        a.start()
        a.finish()
        self.assertEqual(self.calls, [])

    def test_offset_delays_begin_not_audio(self):
        a = self.make(offset=200)
        before = time.monotonic()
        a.start()
        a.thread.join(1)
        self.assertGreaterEqual(self.calls[0][3]-before, .195)
        self.assertEqual(self.metrics["mouth_end"], "ACK")

    def test_cancel_before_begin(self):
        cancel = threading.Event()
        a = self.make(offset=200, cancelled=cancel.is_set)
        a.start()
        cancel.set()
        a.thread.join(1)
        self.assertEqual(self.calls, [])
        self.assertEqual(self.metrics["mouth_state"], "Interrupted")
        self.assertEqual(self.metrics["mouth_not_sent"], 5)

    def test_cancel_during_inflight_level(self):
        cancel = threading.Event()
        def send(op, session, level, token):
            if op==LEVEL:
                cancel.set()
                self.assertTrue(token.wait(.05))
                raise RuntimeError("cancelled")
            if op==END:
                self.assertFalse(token.is_set())
        a = self.make(send, cancelled=cancel.is_set)
        a.start()
        a.thread.join(1)
        self.assertEqual([x[0] for x in self.calls], [BEGIN, LEVEL, END])
        self.assertEqual(self.metrics["mouth_state"], "Interrupted")
        self.assertEqual(self.metrics["mouth_end"], "ACK")
        self.assertEqual(self.metrics["mouth_not_sent"], 5)

    def test_head_loss_and_next_phrase(self):
        def send(op, *_):
            if op in (LEVEL, END):
                raise RuntimeError("unavailable")
        a = self.make(send)
        a.start()
        a.thread.join(1)
        self.assertEqual([x[0] for x in self.calls], [BEGIN, LEVEL, END])
        self.assertEqual(self.metrics["mouth_end"], "Unconfirmed")
        self.assertEqual(self.metrics["mouth_state"], "Failed")
        previous = self.calls[0][1]
        a = self.make()
        a.start()
        a.thread.join(1)
        self.assertGreater(self.calls[0][1], previous)
        self.assertEqual(self.metrics["mouth_state"], "Finished")

    def test_end_failure_visible(self):
        def fail(op, *_):
            if op==END:
                raise RuntimeError("lost")
        a = self.make(fail)
        a.start()
        a.thread.join(1)
        self.assertIn("END: lost", self.metrics["mouth_error"])

    def test_offset_validation(self):
        for x in (-1, 501, float("nan")):
            with self.assertRaises(ValueError):
                validate_offset(x)
        self.assertEqual(validate_offset(50), .05)


class FrameClientTests(unittest.TestCase):
    def test_ack_and_nack(self):
        for ok in (True, False):
            f = Future()
            f.set_result(SimpleNamespace(success=ok, code=1 if ok else -12))
            client = Mock(service_is_ready=Mock(return_value=True), call_async=Mock(return_value=f))
            if ok:
                call_frame(client, object(), threading.Event())
            else:
                with self.assertRaisesRegex(RuntimeError, "NACK"):
                    call_frame(client, object(), threading.Event())

    def test_timeout_removes_pending(self):
        f = Future()
        client = Mock(service_is_ready=Mock(return_value=True), call_async=Mock(return_value=f))
        with self.assertRaisesRegex(RuntimeError, "timeout"):
            call_frame(client, object(), threading.Event(), timeout=.01)
        client.remove_pending_request.assert_called_once_with(f)

    def test_unavailable_never_calls(self):
        client = Mock(service_is_ready=Mock(return_value=False))
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            call_frame(client, object(), threading.Event())
        client.call_async.assert_not_called()

    def test_cancel_never_calls(self):
        client = Mock()
        stop = threading.Event()
        stop.set()
        with self.assertRaisesRegex(RuntimeError, "cancelled"):
            call_frame(client, object(), stop)
        client.call_async.assert_not_called()
