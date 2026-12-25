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
        self.brightness = 127
        self.speed = 8
        self.ring = tuple(range(12))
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
                (20, 13): struct.pack("<B", self.brightness),
                (20, 15): struct.pack("<B", self.speed),
                (20, 16): struct.pack("<I", self.color),
                (20, 18): struct.pack("<2H", 358, 1),
                (20, 19): struct.pack("<12I", *self.ring),
            }
            response = b"\x00" + responses[key]
            assert data == len(response)
            return response
        assert request_type == 0x40 and index == 20
        self.writes.append(value)
        if value == 12:
            self.effect = struct.unpack("<B", data)[0]
        elif value == 13:
            self.brightness = struct.unpack("<B", data)[0]
        elif value == 15:
            self.speed = struct.unpack("<B", data)[0]
        elif value == 16:
            self.color = struct.unpack("<I", data)[0]
        elif value == 19:
            self.ring = struct.unpack("<12I", data)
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


    def test_effects_restore_and_sequences(self):
        states = []
        def capture(seconds):
            states.append((self.dev.effect, self.dev.color,
                           self.dev.brightness, self.dev.speed))
        with patch.object(self.probe, "hold", side_effect=capture), contextlib.redirect_stdout(io.StringIO()):
            self.probe.led_effects()
        self.assertEqual(states, [(1, 0xFF8800, 255, 1), (1, 0xFF8800, 96, 1),
                                  (2, 0xFF8800, 96, 4), (2, 0xFF8800, 96, 8)])
        self.assertEqual((self.dev.effect, self.dev.color,
                          self.dev.brightness, self.dev.speed), (4, 8256, 127, 8))
        self.assertEqual(self.dev.writes, [12, 16, 15, 13, 13, 12, 15, 15, 16, 13, 15, 12])

    def test_effects_restore_on_interrupt(self):
        with patch.object(self.probe, "hold", side_effect=KeyboardInterrupt), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                self.probe.led_effects()
        self.assertEqual((self.dev.effect, self.dev.color,
                          self.dev.brightness, self.dev.speed), (4, 8256, 127, 8))

    def test_effects_no_writes_when_muted(self):
        self.dev.mute = 1
        with self.assertRaises(RuntimeError):
            self.probe.led_effects()
        self.assertEqual(self.dev.writes, [])

    def test_effects_stop_on_mute_during_test(self):
        def mute_during_hold(seconds):
            self.dev.mute = 1
            self.probe.check_mute()
        with patch.object(self.probe, "hold", side_effect=mute_during_hold), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(RuntimeError):
                self.probe.led_effects()
        self.assertEqual(self.dev.writes, [12, 16, 15, 13])

    def test_readback_delayed(self):
        real_read = self.probe.read
        results = iter([(4,), (8,)])
        def delayed(name):
            return next(results) if name == "LED_SPEED" else real_read(name)
        with patch.object(self.probe, "read", side_effect=delayed), contextlib.redirect_stdout(io.StringIO()):
            self.probe.write_led("LED_SPEED", 8)
        self.assertEqual(self.dev.writes, [15])

    def test_readback_persistent_mismatch(self):
        real_read = self.probe.read
        def unchanged(name):
            return (4,) if name == "LED_SPEED" else real_read(name)
        with patch.object(self.probe, "read", side_effect=unchanged):
            with self.assertRaisesRegex(RuntimeError, "attendu=12, lu=4"):
                self.probe.write_led("LED_SPEED", 12)
        self.assertEqual(self.dev.writes, [15])

    def test_effect_parameter_ranges(self):
        for name in ("LED_BRIGHTNESS", "LED_SPEED"):
            for value in (-1, 256):
                with self.assertRaises(ValueError):
                    self.probe.write_led(name, value)
        self.assertEqual(self.dev.writes, [])


    def test_ring_sequence_and_restore(self):
        initial = self.dev.ring
        states = []
        def capture(seconds):
            states.append((self.dev.effect, self.dev.ring, seconds))
        with patch.object(self.probe, "hold", side_effect=capture), contextlib.redirect_stdout(io.StringIO()):
            self.probe.led_ring()
        self.assertEqual(states[0], (5, (0,) * 12, 2))
        for index in range(12):
            expected = tuple(0x303030 if i == index else 0 for i in range(12))
            self.assertEqual(states[index + 1], (5, expected, 3))
        self.assertEqual(states[-1], (5, (0x400000, 0x004000, 0x000040) * 4, 5))
        self.assertEqual(len(states), 14)
        self.assertEqual((self.dev.effect, self.dev.ring), (4, initial))
        self.assertEqual(self.dev.writes, [19, 12] + [19] * 14 + [12])
        self.assertEqual((self.dev.color, self.dev.brightness, self.dev.speed), (8256, 127, 8))

    def test_ring_invalid_payloads(self):
        for value in (0, (0,) * 11, (0,) * 13, (-1,) * 12,
                      (0x1000000,) * 12, (1.5,) * 12):
            with self.assertRaises(ValueError):
                self.probe.write_led("LED_RING_COLOR", value)
        self.assertEqual(self.dev.writes, [])

    def test_ring_restore_on_interrupt(self):
        initial = self.dev.ring
        with patch.object(self.probe, "hold", side_effect=KeyboardInterrupt), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                self.probe.led_ring()
        self.assertEqual((self.dev.effect, self.dev.ring), (4, initial))

    def test_ring_no_writes_when_muted(self):
        self.dev.mute = 1
        with self.assertRaises(RuntimeError):
            self.probe.led_ring()
        self.assertEqual(self.dev.writes, [])

    def test_ring_stop_on_mute_during_test(self):
        def mute_during_hold(seconds):
            self.dev.mute = 1
            self.probe.check_mute()
        with patch.object(self.probe, "hold", side_effect=mute_during_hold), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(RuntimeError):
                self.probe.led_ring()
        self.assertEqual(self.dev.writes, [19, 12])

    def test_ring_readback_mismatch(self):
        real_read = self.probe.read
        def unchanged(name):
            return (0,) * 12 if name == "LED_RING_COLOR" else real_read(name)
        with patch.object(self.probe, "read", side_effect=unchanged):
            with self.assertRaisesRegex(RuntimeError, "LED_RING_COLOR: attendu="):
                self.probe.write_led("LED_RING_COLOR", (64,) * 12)
        self.assertEqual(self.dev.writes, [19])


    def test_coexistence_schedule(self):
        clock = [0.0]
        def sleep(seconds):
            clock[0] += seconds
        with patch("qbo_respeaker.probe.time.monotonic", side_effect=lambda: clock[0]), patch("qbo_respeaker.probe.time.sleep", side_effect=sleep), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(self.probe.measure_coexistence("TEST", 90, animate=True), (100, 20, 0))
        self.assertEqual(self.dev.writes, [19] * 20)
        self.assertAlmostEqual(clock[0], 12.0)

    def test_coexistence_invalid_doa(self):
        real_read = self.probe.read
        def invalid(name):
            return (360, 1) if name == "DOA_VALUE" else real_read(name)
        with patch.object(self.probe, "hold"), patch.object(self.probe, "read", side_effect=invalid), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "DOA_VALUE invalide"):
                self.probe.measure_coexistence("TEST", 90)

    def test_coexistence_modes_and_restore(self):
        initial = self.dev.ring
        modes = []
        def measure(label, target, animate=False):
            modes.append((target, self.dev.effect, animate))
        with patch("builtins.input", return_value=""), patch.object(self.probe, "measure_coexistence", side_effect=measure), contextlib.redirect_stdout(io.StringIO()):
            self.probe.led_doa()
        self.assertEqual(modes, [(90, 4, False), (90, 2, False), (90, 5, True),
                                 (180, 4, False), (180, 2, False), (180, 5, True)])
        self.assertEqual((self.dev.effect, self.dev.ring), (4, initial))
        self.assertEqual((self.dev.brightness, self.dev.speed, self.dev.color), (127, 8, 8256))

    def test_coexistence_restore_on_error(self):
        initial = self.dev.ring
        with patch("builtins.input", return_value=""), patch.object(self.probe, "measure_coexistence", side_effect=RuntimeError("test")), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "test"):
                self.probe.led_doa()
        self.assertEqual((self.dev.effect, self.dev.ring), (4, initial))

    def test_coexistence_mute_stops(self):
        def mute(label, target, animate=False):
            self.dev.mute = 1
            self.probe.check_mute()
        with patch("builtins.input", return_value=""), patch.object(self.probe, "measure_coexistence", side_effect=mute), contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(RuntimeError):
                self.probe.led_doa()
        self.assertEqual(self.dev.writes, [12])


    def test_guided_positions_and_restore(self):
        initial = self.dev.ring
        states = []
        def measure(label, target):
            states.append((label, target, self.dev.effect, self.dev.ring))
        with patch.object(self.probe, "hold"), patch.object(self.probe, "measure_coexistence", side_effect=measure), contextlib.redirect_stdout(io.StringIO()):
            self.probe.led_guided()
        self.assertEqual(len(states), 8)
        for i, target in enumerate((90, 180, 270, 0)):
            self.assertEqual(states[2*i], ("GUIDE BLEU", target, 5, self.probe.guide_colors(target, 64)))
            self.assertEqual(states[2*i+1], ("LED ETEINTES", target, 0, (0,) * 12))
        self.assertEqual((self.dev.effect, self.dev.ring), (4, initial))

    def test_guide_mapping(self):
        for target, index in ((90, 9), (180, 0), (270, 3), (0, 6)):
            colors = self.probe.guide_colors(target, 64)
            self.assertEqual(colors[index], 64)
            self.assertEqual(colors[(index+1)%12], 64)
            self.assertEqual(sum(colors), 128)


if __name__ == "__main__":
    unittest.main()
