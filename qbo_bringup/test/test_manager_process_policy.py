"""Manager policy tests: fake processes, no ROS graph or hardware."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from qbo_msgs.srv import ManageProfile
from qbo_bringup.qbo_bringup_manager import (
    QboBringupManager, STATE_ERROR, STATE_RUNNING, STATE_STOPPED,
)


class ManagerPolicyTests(unittest.TestCase):
    def setUp(self):
        self.manager = Mock()
        self.manager.active_profiles = {}
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.manager.launch_dir = temp.name
        (Path(temp.name) / 'profile_minimal.launch.py').touch()
        self.response = ManageProfile.Response

    def test_failed_spawn_kept_for_diagnostics(self):
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = False
            result = QboBringupManager._handle_start(self.manager, 'MINIMAL', self.response())
            self.assertFalse(result.success)
            self.assertEqual(result.profile_state, STATE_ERROR)
            self.assertIs(self.manager.active_profiles['MINIMAL'], factory.return_value)

    def test_failed_cleanup_prevents_replacement(self):
        old = Mock()
        old.get_state.return_value = STATE_ERROR
        old.stop.return_value = False
        self.manager.active_profiles['MINIMAL'] = old
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            result = QboBringupManager._handle_start(self.manager, 'MINIMAL', self.response())
            self.assertFalse(result.success)
            factory.assert_not_called()
            self.assertIs(self.manager.active_profiles['MINIMAL'], old)

    def test_cleaned_error_can_start_again(self):
        old = Mock()
        old.get_state.return_value = STATE_ERROR
        old.stop.return_value = True
        self.manager.active_profiles['MINIMAL'] = old
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            result = QboBringupManager._handle_start(self.manager, 'MINIMAL', self.response())
            self.assertTrue(result.success)
            self.assertEqual(result.profile_state, STATE_RUNNING)
            old.stop.assert_called_once()
            self.assertIs(self.manager.active_profiles['MINIMAL'], factory.return_value)

    def test_stop_error_record(self):
        old = Mock()
        old.stop.return_value = True
        self.manager.active_profiles['MINIMAL'] = old
        result = QboBringupManager._handle_stop(self.manager, 'MINIMAL', self.response())
        self.assertTrue(result.success)
        self.assertEqual(result.profile_state, STATE_STOPPED)
        self.assertFalse(self.manager.active_profiles)

    def test_shutdown_order_and_failure_reporting(self):
        order = []
        for name, result in [('VISION', False), ('MINIMAL', True), ('VOICE_INPUT', True)]:
            proc = Mock()
            proc.stop.side_effect = lambda name=name, result=result: (order.append(name), result)[1]
            self.manager.active_profiles[name] = proc
        self.assertFalse(QboBringupManager.shutdown_all_profiles(self.manager))
        self.assertEqual(order, ['VOICE_INPUT', 'VISION', 'MINIMAL'])
        self.assertEqual(list(self.manager.active_profiles), ['VISION'])


if __name__ == '__main__':
    unittest.main()
