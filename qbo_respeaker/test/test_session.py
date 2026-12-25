"""Simulate recovery with real Probe protocol and no ROS/USB hardware."""
import math
import struct
import unittest
from unittest.mock import patch

from qbo_respeaker.session import ReSpeakerSession, ros_azimuth_rad
from test_probe import FakeUsb


class HotplugUsb(FakeUsb):
    def __init__(self):
        super().__init__()
        self.online = True
        self.doa = (94, 1)
        self.ignore_effect_write = False

    def ctrl_transfer(self, request_type, request, value, index, data, timeout):
        if not self.online:
            raise OSError('Device disappeared')
        if request_type == 0xC0 and (index, value & 0x7f) == (20, 18):
            return b'\x00' + struct.pack('<2H', *self.doa)
        if self.ignore_effect_write and request_type == 0x40 and value == 12:
            self.writes.append(value)
            return len(data)
        return super().ctrl_transfer(request_type, request, value, index, data, timeout)


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.device = HotplugUsb()
        self.disposed = []
        self.logs = []
        self.session = ReSpeakerSession(
            self.find, self.disposed.append,
            lambda level, message: self.logs.append((level, message)),
            clock=lambda: self.now)
        p = patch('qbo_respeaker.probe.time.sleep')
        p.start()
        self.addCleanup(p.stop)

    def find(self):
        if self.device is None:
            raise RuntimeError('No matching device')
        return self.device

    def poll_at(self, now):
        self.now = now
        return self.session.poll()

    def ready(self):
        self.assertEqual(self.poll_at(0), (None, False))
        self.assertEqual(self.session.state, 'settling')
        self.assertFalse(self.session.dark)
        self.assertEqual(self.device.writes, [])
        self.assertEqual(self.poll_at(2), (94, True))
        self.assertTrue(self.session.dark)
        self.assertEqual(self.session.state, 'ready')

    def test_startup_settling_and_silence(self):
        self.ready()
        self.assertEqual(self.device.writes, [12])
        self.assertEqual(self.session.led_corrections, 1)
        self.device.doa = (94, 0)
        self.assertEqual(self.poll_at(2.1), (94, False))
        self.assertEqual(self.poll_at(4), (94, False))
        self.assertEqual(self.device.writes, [12])  # read only, no needless writes
        self.assertEqual(self.session.state, 'ready')
        self.assertEqual(self.session.vad_samples, 1)
        self.assertEqual(self.session.failures, 0)

    def test_led_mode_reverts_after_connection(self):
        self.ready()
        self.device.effect = 4
        self.assertEqual(self.poll_at(4), (94, True))
        self.assertEqual(self.device.effect, 0)
        self.assertEqual(self.device.writes, [12, 12])
        self.assertEqual(self.session.led_corrections, 2)
        self.assertTrue(any('drift' in msg for _, msg in self.logs))
        self.assertEqual(self.session.reconnects, 0)

    def test_full_disconnect_and_new_usb_handle(self):
        self.ready()
        old = self.device
        old.online = False
        self.device = None
        self.assertEqual(self.poll_at(2.1), (None, False))
        self.assertFalse(self.session.connected)
        self.assertFalse(self.session.mute_known)
        self.assertTrue(self.session.muted)
        self.assertFalse(self.session.dark)
        self.assertEqual(self.disposed, [old])
        self.assertEqual(self.poll_at(3), (None, False))
        self.assertEqual(self.session.attempts, 1)
        self.assertEqual(self.poll_at(4.2), (None, False))
        self.assertEqual(self.session.attempts, 2)
        self.device = HotplugUsb()
        self.device.doa = (65, 1)
        self.assertEqual(self.poll_at(6.3), (None, False))
        self.assertTrue(self.session.connected)
        self.assertFalse(self.session.dark)
        self.assertEqual(self.device.writes, [])
        self.assertEqual(self.poll_at(8.4), (65, True))
        self.assertEqual(self.device.writes, [12])
        self.assertEqual(self.session.reconnects, 1)
        self.assertEqual(self.session.connections, 2)
        self.assertTrue(self.session.dark)
        self.assertTrue(any('USB lost' in msg for _, msg in self.logs))

    def test_mute_at_startup_protects_leds(self):
        self.device.mute = 1
        self.assertEqual(self.poll_at(0), (None, False))
        self.assertEqual(self.poll_at(4), (None, False))
        self.assertEqual(self.device.writes, [])
        self.assertTrue(self.session.muted)
        self.assertTrue(self.session.mute_known)
        self.assertEqual(self.session.state, 'muted')
        self.device.mute = 0
        self.assertEqual(self.poll_at(4.1), (94, True))
        self.assertEqual(self.device.writes, [12])

    def test_mute_during_run_and_unmute(self):
        self.ready()
        self.device.mute = 1
        self.device.effect = 4
        self.assertEqual(self.poll_at(4), (None, False))
        self.assertEqual(self.device.writes, [12])
        self.assertIsNone(self.session.led_effect)
        self.device.mute = 0
        self.assertEqual(self.poll_at(4.1), (94, True))
        self.assertEqual(self.device.writes, [12, 12])
        self.assertTrue(self.session.dark)
        self.assertEqual(self.session.reconnects, 0)

    def test_unconfirmed_extinction_fails_closed(self):
        self.device.ignore_effect_write = True
        self.assertEqual(self.poll_at(0), (None, False))
        self.assertEqual(self.poll_at(2), (None, False))
        self.assertEqual(self.device.writes, [12])
        self.assertFalse(self.session.dark)
        self.assertFalse(self.session.connected)
        self.assertEqual(self.session.led_corrections, 0)
        self.assertEqual(self.session.failures, 1)

    def test_invalid_doa_and_mute_fail_closed(self):
        self.ready()
        self.device.doa = (360, 1)
        self.assertEqual(self.poll_at(2.1), (None, False))
        self.assertFalse(self.session.connected)
        self.device.doa = (94, 1)
        self.device.mute = 7
        self.assertEqual(self.poll_at(4.2), (None, False))
        self.assertFalse(self.session.mute_known)
        self.assertEqual(self.device.writes, [12])

    def test_shutdown_has_no_writes(self):
        self.ready()
        self.session.close()
        self.assertEqual(self.device.writes, [12])
        self.assertEqual(self.disposed, [self.device])
        self.assertFalse(self.session.connected)

    def test_led_confirmation_expires(self):
        self.ready()
        self.now = 4.6
        self.assertFalse(self.session.dark)
        self.assertEqual(self.poll_at(4.6), (94, True))
        self.assertTrue(self.session.dark)

    def test_ros_angles(self):
        for raw, deg in ((90, 0), (180, -90), (270, -180), (0, 90), (359, 91)):
            self.assertAlmostEqual(ros_azimuth_rad(raw), math.radians(deg))


if __name__ == '__main__':
    unittest.main()
