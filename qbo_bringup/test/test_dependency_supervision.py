"""Dependency fault policy and diagnostics; no ROS graph or hardware."""

import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from qbo_msgs.srv import ManageProfile
from qbo_bringup.qbo_bringup_manager import (
    STATE_ERROR, STATE_RUNNING, STATE_STARTING, STATE_STOPPED,
)
from test_manager_process_policy import ManagerHarness
from test_profile_process import FixtureProcess


class DependencyTests(unittest.TestCase):
    def setUp(self):
        self.manager = ManagerHarness()
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.manager.launch_dir = temp.name
        for filename in ('profile_minimal.launch.py', 'profile_vision.launch.py'):
            (Path(temp.name) / filename).touch()
        self.manager.diagnostics_pub = Mock()
        self.manager.get_clock = Mock()
        self.manager.get_clock.return_value.now.return_value.to_msg.return_value = (
            DiagnosticArray().header.stamp
        )

    def add_profile(self, name, state=STATE_RUNNING, cleanup_success=True):
        proc = Mock()
        proc.get_state.return_value = state
        proc.process = None
        proc.launch_file_path = f'/test/{name}.launch.py'

        def stop():
            proc.get_state.return_value = STATE_STOPPED if cleanup_success else STATE_ERROR
            return cleanup_success

        proc.stop.side_effect = stop
        self.manager.active_profiles[name] = proc
        return proc

    def request(self, name, action):
        req = ManageProfile.Request()
        req.profile_name = name
        req.action = action
        return self.manager._handle_manage_profile(req, ManageProfile.Response())

    def diagnostics(self):
        self.manager._publish_diagnostics()
        message = self.manager.diagnostics_pub.publish.call_args[0][0]
        self.assertEqual(message.status[0].name, 'qbo_bringup/manager')
        self.assertEqual(message.status[0].hardware_id, 'qbo_bringup_manager')
        values = {kv.key: kv.value for kv in message.status[0].values}
        return message, values

    def test_idle_compatibility_and_new_keys(self):
        msg, values = self.diagnostics()
        self.assertEqual(msg.status[0].level, DiagnosticStatus.OK)
        self.assertEqual(msg.status[0].message, 'No active profiles (IDLE)')
        self.assertEqual(values['active_profiles_count'], '0')
        for key in ('active_profiles', 'tracked_profiles', 'error_profiles'):
            self.assertEqual(values[key], 'none')
        self.assertEqual(values['disabled_profiles'], 'NAVIGATION')

    def test_nominal_running_profiles(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION')
        msg, values = self.diagnostics()
        self.assertEqual(msg.status[0].level, DiagnosticStatus.OK)
        self.assertEqual(values['active_profiles_count'], '2')
        self.assertEqual(values['active_profiles'], 'MINIMAL, VISION')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL, VISION')
        self.assertEqual(values['error_profiles'], 'none')
        minimal.stop.assert_not_called()
        vision.stop.assert_not_called()

    def test_independent_failure_visible_not_active(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION', STATE_ERROR)
        voice = self.add_profile('VOICE_OUTPUT')
        msg, values = self.diagnostics()
        self.assertEqual(msg.status[0].level, DiagnosticStatus.ERROR)
        self.assertEqual(values['active_profiles_count'], '2')
        self.assertEqual(values['active_profiles'], 'MINIMAL, VOICE_OUTPUT')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL, VISION, VOICE_OUTPUT')
        self.assertEqual(values['error_profiles'], 'VISION')
        self.assertEqual(msg.status[2].name, 'qbo_bringup/profile/VISION')
        self.assertEqual(msg.status[2].level, DiagnosticStatus.ERROR)
        status = self.request('VISION', 'STATUS')
        self.assertTrue(status.success)
        self.assertEqual(status.profile_state, STATE_ERROR)
        # Keep the service's historical tracked-profile list semantics.
        self.assertEqual(list(status.active_nodes), ['MINIMAL', 'VISION', 'VOICE_OUTPUT'])
        minimal.stop.assert_not_called()
        vision.stop.assert_not_called()
        voice.stop.assert_not_called()

    def test_transition_warn_without_cascade(self):
        minimal = self.add_profile('MINIMAL', STATE_STARTING)
        msg, values = self.diagnostics()
        self.assertEqual(msg.status[0].level, DiagnosticStatus.WARN)
        self.assertEqual(values['active_profiles_count'], '0')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL')
        self.assertEqual(values['error_profiles'], 'none')
        minimal.stop.assert_not_called()

    def test_lost_minimal_stops_all_dependents_and_retains_root(self):
        minimal = self.add_profile('MINIMAL', STATE_ERROR)
        dependents = [
            self.add_profile(name, STATE_ERROR if name == 'VOICE_INPUT' else STATE_RUNNING)
            for name in ('VISION', 'VOICE_OUTPUT', 'VOICE_INPUT', 'CONVERSATION_ENGINE')
        ]
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            msg, values = self.diagnostics()
            self.diagnostics()
            factory.assert_not_called()
        self.assertEqual(list(self.manager.active_profiles), ['MINIMAL'])
        self.assertEqual(msg.status[0].level, DiagnosticStatus.ERROR)
        self.assertEqual(values['active_profiles_count'], '0')
        self.assertEqual(values['active_profiles'], 'none')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL')
        self.assertEqual(values['error_profiles'], 'MINIMAL')
        minimal.stop.assert_not_called()
        for proc in dependents:
            proc.stop.assert_called_once()

    def test_failed_cascade_not_repeated_and_blocks_recovery(self):
        minimal = self.add_profile('MINIMAL', STATE_ERROR)
        vision = self.add_profile('VISION', cleanup_success=False)
        voice = self.add_profile('VOICE_OUTPUT')
        self.diagnostics()
        msg, values = self.diagnostics()
        self.assertEqual(values['active_profiles'], 'none')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL, VISION')
        self.assertEqual(values['error_profiles'], 'MINIMAL, VISION')
        self.assertIn('dependency cleanup failed', msg.status[2].message)
        self.assertEqual(self.manager._failed_dependency_stops, {'VISION'})
        voice.stop.assert_called_once()
        vision.stop.assert_called_once()
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertFalse(self.request('MINIMAL', 'RESTART').success)
            factory.assert_not_called()
        minimal.stop.assert_not_called()

        # An explicit successful STOP is allowed to retry the failed cleanup.
        vision.stop.side_effect = None
        vision.stop.return_value = True
        self.assertTrue(self.request('VISION', 'STOP').success)
        self.assertFalse(self.manager._failed_dependency_stops)
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            self.assertTrue(self.request('MINIMAL', 'RESTART').success)
            factory.assert_called_once()
        self.assertEqual(list(self.manager.active_profiles), ['MINIMAL'])

    def test_fault_recovery_never_starts_dependents(self):
        minimal = self.add_profile('MINIMAL', STATE_ERROR)
        vision = self.add_profile('VISION')
        self.diagnostics()
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertEqual(self.request('MINIMAL', 'START').profile_state, STATE_ERROR)
            self.assertFalse(self.request('VISION', 'START').success)
            factory.assert_not_called()
            factory.return_value.start.return_value = True
            self.assertTrue(self.request('MINIMAL', 'RESTART').success)
            factory.assert_called_once()
        self.assertEqual(list(self.manager.active_profiles), ['MINIMAL'])
        minimal.stop.assert_called_once()
        vision.stop.assert_called_once()

    def test_stop_then_start_explicit_recovery(self):
        self.add_profile('MINIMAL', STATE_ERROR)
        self.assertTrue(self.request('MINIMAL', 'STOP').success)
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            self.assertTrue(self.request('MINIMAL', 'START').success)
            factory.assert_called_once()

    def test_missing_prerequisite_defensive_cleanup(self):
        vision = self.add_profile('VISION')
        _, values = self.diagnostics()
        vision.stop.assert_called_once()
        self.assertEqual(values['tracked_profiles'], 'none')

    def test_transitive_leaf_first(self):
        # A hypothetical deeper graph; production dependency map is unchanged.
        graph = {'MINIMAL': [], 'VISION': ['MINIMAL'], 'VOICE_INPUT': ['VISION']}
        self.add_profile('MINIMAL', STATE_ERROR)
        vision = self.add_profile('VISION')
        voice = self.add_profile('VOICE_INPUT')
        order = []
        voice.stop.side_effect = lambda: (order.append('VOICE_INPUT'), True)[1]
        vision.stop.side_effect = lambda: (order.append('VISION'), True)[1]
        with patch('qbo_bringup.qbo_bringup_manager.PROFILE_DEPENDENCIES', graph):
            self.diagnostics()
        self.assertEqual(order, ['VOICE_INPUT', 'VISION'])
        self.assertEqual(list(self.manager.active_profiles), ['MINIMAL'])

    def test_real_process_cascade(self):
        source = (
            'import signal,time; '
            'signal.signal(signal.SIGINT, lambda *_: exit(0)); time.sleep(60)'
        )
        minimal = FixtureProcess(source)
        vision = FixtureProcess(source)
        for name, proc in [('MINIMAL', minimal), ('VISION', vision)]:
            proc.profile_name = name
            self.addCleanup(proc.stop)
            self.assertTrue(proc.start())
            self.manager.active_profiles[name] = proc
        # Kill only the Python test fixture (not the actual manager or a ROS node).
        minimal.process.kill()
        minimal.process.wait(timeout=2)
        msg, values = self.diagnostics()
        self.assertEqual(msg.status[0].level, DiagnosticStatus.ERROR)
        self.assertEqual(values['active_profiles'], 'none')
        self.assertEqual(values['tracked_profiles'], 'MINIMAL')
        self.assertEqual(values['error_profiles'], 'MINIMAL')
        self.assertEqual(minimal.get_state(), STATE_ERROR)
        self.assertEqual(vision.get_state(), STATE_STOPPED)
        self.assertFalse(vision._group_alive())
        self.assertFalse(minimal._group_alive())


if __name__ == '__main__':
    unittest.main()
