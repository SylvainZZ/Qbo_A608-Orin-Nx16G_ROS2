"""Test the Linux lock with real processes; no ROS or hardware."""
import select
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from qbo_bringup.manager_lock import ManagerLockError, manager_lock


class ManagerLockTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / 'state' / 'manager.lock'

    def test_competing_process_and_reacquire(self):
        script = (
            'from qbo_bringup.manager_lock import manager_lock, ManagerLockError\n'
            'import sys\n'
            'try:\n'
            '    with manager_lock(sys.argv[1]): pass\n'
            'except ManagerLockError:\n'
            '    sys.exit(23)\n'
        )
        with manager_lock(self.path):
            child = subprocess.run(
                [sys.executable, '-c', script, str(self.path)],
                timeout=5, check=False,
            )
            self.assertEqual(child.returncode, 23)
        self.assertTrue(self.path.is_file())
        child = subprocess.run(
            [sys.executable, '-c', script, str(self.path)],
            timeout=5, check=False,
        )
        self.assertEqual(child.returncode, 0)

    def test_hard_exit_releases_lock(self):
        script = (
            'from qbo_bringup.manager_lock import manager_lock\n'
            'import sys, time\n'
            'with manager_lock(sys.argv[1]):\n'
            '    print("LOCKED", flush=True)\n'
            '    time.sleep(60)\n'
        )
        with subprocess.Popen(
            [sys.executable, '-c', script, str(self.path)],
            stdout=subprocess.PIPE, text=True,
        ) as child:
            try:
                self.assertTrue(select.select([child.stdout], [], [], 5)[0])
                self.assertEqual(child.stdout.readline().strip(), 'LOCKED')
                with self.assertRaises(ManagerLockError):
                    with manager_lock(self.path):
                        self.fail('second lock unexpectedly acquired')
            finally:
                if child.poll() is None:
                    child.kill()
                child.wait(timeout=5)
        with manager_lock(self.path):
            self.assertTrue(self.path.is_file())

    def test_exception_releases_lock(self):
        with self.assertRaises(ValueError):
            with manager_lock(self.path):
                raise ValueError('fixture exception')
        with manager_lock(self.path):
            pass

    def test_unusable_path_fails_closed(self):
        self.path.mkdir(parents=True)
        with self.assertRaises(ManagerLockError):
            with manager_lock(self.path):
                self.fail('unusable lock path unexpectedly accepted')

    def test_default_path_is_stable(self):
        with patch('qbo_bringup.manager_lock.Path.home', return_value=self.path.parent):
            with manager_lock():
                expected = self.path.parent / '.local/state/qbo_bringup/manager.lock'
                self.assertTrue(expected.is_file())
                with self.assertRaises(ManagerLockError):
                    with manager_lock():
                        self.fail('second default lock unexpectedly acquired')


if __name__ == '__main__':
    unittest.main()
