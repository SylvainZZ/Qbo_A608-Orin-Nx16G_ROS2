"""Run with unittest on Linux; fixtures never launch ROS or hardware."""
import ctypes
import os
import signal
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from qbo_bringup.profile_process import (
    ProfileProcess, STATE_ERROR, STATE_RUNNING, STATE_STOPPED,
)


class FixtureProcess(ProfileProcess):
    START_GRACE = 0.5
    INT_TIMEOUT = 0.3
    TERM_TIMEOUT = 0.3
    KILL_TIMEOUT = 1.0

    def __init__(self, source):
        super().__init__('TEST', '(local Python fixture)', Mock())
        self.source = source

    def _command(self):
        return [sys.executable, '-c', self.source]


class ProcessTests(unittest.TestCase):
    def test_ros_launch_command_is_noninteractive(self):
        proc = ProfileProcess('TEST', '/tmp/fixture.launch.py', Mock())
        self.assertEqual(proc._command(), [
            'ros2', 'launch', '--noninteractive', '/tmp/fixture.launch.py',
        ])

    def make_process(self, source):
        proc = FixtureProcess(source)
        self.addCleanup(proc.stop)
        return proc

    def test_normal_stop_and_duplicate(self):
        proc = self.make_process(
            'import signal,time; signal.signal(signal.SIGINT, lambda *_: exit(0)); time.sleep(60)'
        )
        self.assertTrue(proc.start())
        pid = proc.process.pid
        self.assertEqual(proc.get_state(), STATE_RUNNING)
        self.assertFalse(proc.start())
        self.assertEqual(proc.process.pid, pid)
        self.assertTrue(proc.stop())
        self.assertEqual(proc.get_state(), STATE_STOPPED)
        self.assertEqual(proc.process.returncode, 0)
        self.assertFalse(proc._group_alive())
        self.assertTrue(proc.stop())

    def test_early_exit(self):
        proc = self.make_process('raise SystemExit(7)')
        self.assertFalse(proc.start())
        self.assertEqual(proc.get_state(), STATE_ERROR)
        self.assertEqual(proc.process.returncode, 7)
        self.assertTrue(proc.stop())

    def test_spawn_failure(self):
        proc = self.make_process('')
        with patch.object(proc, '_command', return_value=['/nonexistent/qbo-test-command']):
            self.assertFalse(proc.start())
        self.assertEqual(proc.get_state(), STATE_ERROR)
        self.assertTrue(proc.stop())

    def test_escalation(self):
        proc = self.make_process(
            'import signal,time; signal.signal(signal.SIGINT, signal.SIG_IGN); '
            'signal.signal(signal.SIGTERM, signal.SIG_IGN); time.sleep(60)'
        )
        self.assertTrue(proc.start())
        start = time.monotonic()
        self.assertTrue(proc.stop())
        self.assertLess(time.monotonic() - start, 3.0)
        self.assertEqual(proc.process.returncode, -signal.SIGKILL)
        self.assertFalse(proc._group_alive())

    def test_unexpected_exit_and_restart(self):
        proc = self.make_process('import signal,time; signal.signal(signal.SIGINT, lambda *_: exit(0)); time.sleep(60)')
        self.assertTrue(proc.start())
        proc.process.kill()
        proc.process.wait(timeout=2)
        self.assertEqual(proc.get_state(), STATE_ERROR)
        self.assertTrue(proc.stop())
        self.assertTrue(proc.start())
        self.assertEqual(proc.get_state(), STATE_RUNNING)

    def test_failed_cleanup_keeps_error(self):
        proc = self.make_process('import signal,time; signal.signal(signal.SIGINT, lambda *_: exit(0)); time.sleep(60)')
        self.assertTrue(proc.start())
        with patch.object(proc, '_wait_gone', return_value=False), patch.object(proc, '_signal_group'):
            # No real group escalation in the injected failure case.
            with patch.object(proc.process, 'send_signal'):
                self.assertFalse(proc.stop())
        self.assertEqual(proc.get_state(), STATE_ERROR)
        self.assertTrue(proc._group_alive())
        self.assertTrue(proc.stop())

    def test_dead_leader_live_child(self):
        # Adopt the orphan test child, then reap it ourselves. This changes
        # only this unittest process, not the manager or the OS configuration.
        libc = ctypes.CDLL(None, use_errno=True)
        previous = ctypes.c_int()
        self.assertEqual(libc.prctl(37, ctypes.byref(previous), 0, 0, 0), 0)
        self.assertEqual(libc.prctl(36, 1, 0, 0, 0), 0)
        try:
            with tempfile.TemporaryDirectory() as temp:
                pidfile = Path(temp) / 'child.pid'
                source = (
                    'import subprocess,sys,time,pathlib; '
                    'p=subprocess.Popen([sys.executable,"-c","import time;time.sleep(60)"]); '
                    f'pathlib.Path({str(pidfile)!r}).write_text(str(p.pid)); time.sleep(60)'
                )
                proc = self.make_process(source)
                self.assertTrue(proc.start())
                deadline = time.monotonic() + 2
                while not pidfile.exists() and time.monotonic() < deadline:
                    time.sleep(0.02)
                child = int(pidfile.read_text())
                try:
                    proc.process.kill()
                    proc.process.wait(timeout=2)
                    self.assertEqual(proc.get_state(), STATE_ERROR)
                    self.assertTrue(proc._group_alive())
                    self.assertFalse(proc.start()) # refuses to overwrite a live group
                    self.assertTrue(proc.stop())
                    self.assertFalse(proc._group_alive())
                finally:
                    proc.stop()
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        try:
                            reaped, _ = os.waitpid(child, os.WNOHANG)
                        except ChildProcessError:
                            break
                        if reaped:
                            break
                        time.sleep(0.02)
                    else:
                        self.fail('test child was not reaped')
        finally:
            libc.prctl(36, previous.value, 0, 0, 0)


if __name__ == '__main__':
    unittest.main()
