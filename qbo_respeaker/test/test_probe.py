"""Tests without ROS, USB hardware or microphone access."""

import contextlib
import io
import struct
import unittest
from unittest.mock import patch

from qbo_respeaker.probe import Probe


class FakeUsb:
    def __init__(self):
        self.mute = 0
        self.effect = 4
        self.color = 8256
        self.retries = 0
        self.writes = []
        self.bad_read = False
        self.short_write = False

    def ctrl_transfer(self, request_type, request, value, index, data, timeout):
        assert request == 0
        if request_type == 0xC0:
            if self.retries:
                self.retries -= 1
                return bytes([0x40]) + bytes(data - 1)
            if self.bad_read:
                return bytes([0x42]) + bytes(data - 1)
            key = (index, value & 0x7F)
            responses = {
                (48, 0): struct.pack("<3B", 2, 0, 10),
                (20, 0): struct.pack("<5B", 0, self.mute, 0, 1, 0),
                (20, 12): struct.pack("<B", self.effect),
                (20, 16): struct.pack("<I", self.color),
                (20, 18): struct.pack("<2H", 358, 1),
            }
            response = b"\x00" + responses[key]
            assert data == len(response)
            return response
        assert request_type == 0x40 and index == 20
        self.writes.append(value)
        if value == 12:
            self.effect = struct.unpack("<B", data)[0]
        elif value == 16:
            self.color = struct.unpack("<I", data)[0]
        else:
            raise AssertionError("Unexpected write")
        return len(data) - 1 if self.short_write else len(data)


class ProbeTests(unittest.TestCase):
    def setUp(self):
        self.dev = FakeUsb()
        self.probe = Probe(self.dev)
        self.addCleanup(patch.stopall)
        patch("qbo_respeaker.probe.time.sleep").start()

    def test_version_and_doa(self):
        self.assertEqual(self.probe.read("VERSION"), (2, 0, 10))
        self.assertEqual(self.probe.read("DOA_VALUE"), (358, 1))

    def test_retry(self):
        self.dev.retries = 2
        self.assertEqual(self.probe.read("LED_EFFECT"), (4,))

    def test_retry_limit(self):
        self.dev.retries = 5
        with self.assertRaises(RuntimeError):
            self.probe.read("LED_EFFECT")

    def test_bad_status(self):
        self.dev.bad_read = True
        with self.assertRaises(RuntimeError):
            self.probe.read("LED_EFFECT")

    def test_mute_and_disallowed_write(self):
        self.dev.mute = 1
        with self.assertRaises(RuntimeError):
            self.probe.write_led("LED_EFFECT", 0)
        with self.assertRaises(ValueError):
            self.probe.write_led("GPO_READ_VALUES", 0)
        self.assertEqual(self.dev.writes, [])

    def test_basic_restores_initial_state(self):
        with patch.object(self.probe, "hold"), contextlib.redirect_stdout(io.StringIO()):
            self.probe.led_basic()
        self.assertEqual((self.dev.effect, self.dev.color), (4, 8256))
        self.assertEqual(self.dev.writes, [12, 16, 12, 16, 16, 16, 12])

    def test_restore_when_interrupted(self):
        with patch.object(self.probe, "hold", side_effect=KeyboardInterrupt), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                self.probe.led_basic()
        self.assertEqual((self.dev.effect, self.dev.color), (4, 8256))

    def test_no_restore_if_muted_during_test(self):
        def mute_during_hold(seconds):
            self.dev.mute = 1
            self.probe.check_mute()
        with patch.object(self.probe, "hold", side_effect=mute_during_hold), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(RuntimeError):
                self.probe.led_basic()
        self.assertEqual(self.dev.writes, [12])

    def test_short_write(self):
        self.dev.short_write = True
        with self.assertRaises(RuntimeError):
            self.probe.write_led("LED_EFFECT", 0)


if __name__ == "__main__":
    unittest.main()
