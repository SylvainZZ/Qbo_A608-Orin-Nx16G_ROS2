"""Regression for Humble logger severity and USB recovery after a log error."""
import inspect
import unittest
from unittest.mock import patch

from qbo_respeaker.logging_adapter import log_ros_message
from qbo_respeaker.session import ReSpeakerSession
from test_session import HotplugUsb


class SeverityByCallerLogger:
    """Reproduce Humble's per-call-site severity restriction in plain Python."""

    def __init__(self):
        self.contexts = {}
        self.messages = []

    def _record(self, level, message, caller):
        key = (caller.f_code.co_filename, caller.f_code.co_name,
               caller.f_lineno, caller.f_lasti)
        if key in self.contexts and self.contexts[key] != level:
            raise ValueError('Logger severity cannot be changed between calls.')
        self.contexts[key] = level
        self.messages.append((level, message))

    def info(self, message):
        self._record('info', message, inspect.currentframe().f_back)

    def warning(self, message):
        self._record('warning', message, inspect.currentframe().f_back)


class LoggingRecoveryTests(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.device = HotplugUsb()
        self.disposed = []
        p = patch('qbo_respeaker.probe.time.sleep')
        p.start()
        self.addCleanup(p.stop)

    def find(self):
        if self.device is None:
            raise RuntimeError('No matching device')
        return self.device

    def session(self, log, dispose=None):
        return ReSpeakerSession(
            self.find, dispose or self.disposed.append, log=log,
            clock=lambda: self.now)

    def poll_at(self, session, now):
        self.now = now
        return session.poll()

    def test_old_dynamic_call_reproduces_crash(self):
        logger = SeverityByCallerLogger()

        def old_log(level, message):
            getattr(logger, level)(message)

        old_log('info', 'Connected')
        with self.assertRaisesRegex(ValueError, 'severity cannot be changed'):
            old_log('warning', 'USB lost')

    def test_distinct_call_sites_allow_alternating_severity(self):
        logger = SeverityByCallerLogger()
        for level in ('info', 'warning', 'info', 'warning'):
            log_ros_message(logger, level, level)
        self.assertEqual(len(logger.messages), 4)

    def test_three_hotplug_cycles_with_strict_logger(self):
        logger = SeverityByCallerLogger()
        session = self.session(lambda level, msg: log_ros_message(logger, level, msg))
        self.assertEqual(self.poll_at(session, 0), (None, False))
        self.assertEqual(self.poll_at(session, 2), (94, True))
        for i in range(3):
            start = 3 + i * 10
            old = self.device
            old.online = False
            self.device = None
            self.assertEqual(self.poll_at(session, start), (None, False))
            self.assertEqual(session.state, 'disconnected')
            self.assertTrue(session.muted)
            self.assertFalse(session.connected)
            self.assertEqual(self.poll_at(session, start + 2.1), (None, False))
            self.device = HotplugUsb()
            self.assertEqual(self.poll_at(session, start + 4.2), (None, False))
            self.assertEqual(session.state, 'settling')
            self.assertEqual(self.poll_at(session, start + 6.3), (94, True))
            self.assertEqual(self.device.effect, 0)
            self.assertTrue(session.dark)
            self.assertEqual(session.state, 'ready')
        self.assertEqual(session.reconnects, 3)
        self.assertEqual(session.logging_failures, 0)
        self.assertEqual(len(self.disposed), 3)
        self.assertTrue(any('USB lost' in msg for _, msg in logger.messages))

    def test_failed_log_cannot_interrupt_recovery(self):
        def broken_log(level, message):
            raise ValueError('Logger failure')

        session = self.session(broken_log)
        with self.assertLogs('qbo_respeaker.session', level='ERROR'):
            self.assertEqual(self.poll_at(session, 0), (None, False))
            self.assertEqual(self.poll_at(session, 2), (94, True))
            self.device.effect = 4
            self.assertEqual(self.poll_at(session, 4), (94, True))
            self.assertTrue(session.dark)
            self.device.online = False
            self.device = None
            self.assertEqual(self.poll_at(session, 5), (None, False))
            self.assertEqual(session.state, 'disconnected')
            self.assertFalse(session.connected)
            self.device = HotplugUsb()
            self.assertEqual(self.poll_at(session, 7.1), (None, False))
            self.assertEqual(self.poll_at(session, 9.2), (94, True))
        self.assertGreater(session.logging_failures, 0)
        self.assertEqual(session.last_logging_error, 'Logger failure')
        self.assertEqual(session.reconnects, 1)
        self.assertEqual(session.state, 'ready')

    def test_failed_dispose_and_logging_do_not_keep_stale_handle(self):
        def broken_dispose(device):
            raise OSError('Cannot release old USB handle')

        def broken_log(level, message):
            raise ValueError('Logger failure')

        session = self.session(broken_log, broken_dispose)
        with self.assertLogs('qbo_respeaker.session', level='ERROR'):
            self.poll_at(session, 0)
            self.poll_at(session, 2)
            self.device.online = False
            self.device = None
            self.assertEqual(self.poll_at(session, 3), (None, False))
        self.assertFalse(session.connected)
        self.assertIsNone(session.dev)
        self.assertIsNone(session.probe)
        self.assertFalse(session.mute_known)
        self.assertEqual(session.state, 'disconnected')
        self.assertIn('Device disappeared', session.last_usb_error)

    def test_real_humble_logger_when_available(self):
        try:
            from rclpy.logging import get_logger
        except ImportError:
            self.skipTest('rclpy not installed; run on Qbo for real logger check')
        logger = get_logger('qbo_respeaker_logging_regression')
        for level in ('info', 'warning', 'info'):
            log_ros_message(logger, level, 'ReSpeaker logging regression')


if __name__ == '__main__':
    unittest.main()
