"""Manager policy tests: fake processes, no ROS graph or hardware."""
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from qbo_msgs.srv import ManageProfile
from qbo_bringup.qbo_bringup_manager import (
    QboBringupManager, STATE_ERROR, STATE_RUNNING, STATE_STOPPED,
    STATE_STARTING, STATE_STOPPING, main,
)

from qbo_bringup.manager_lock import ManagerLockError
from qbo_bringup.bootstrap_gate import BootstrapGate


class ManagerHarness:
    """Bind real policy methods without constructing a ROS Node."""
    _handle_manage_profile = QboBringupManager._handle_manage_profile
    _handle_status = QboBringupManager._handle_status
    _handle_start = QboBringupManager._handle_start
    _handle_stop = QboBringupManager._handle_stop
    _handle_restart = QboBringupManager._handle_restart
    _refuse_if_dependents = QboBringupManager._refuse_if_dependents
    _refuse_operation = QboBringupManager._refuse_operation
    _state_name = QboBringupManager._state_name
    _supervise_dependencies = QboBringupManager._supervise_dependencies
    _publish_diagnostics = QboBringupManager._publish_diagnostics
    _dependent_ready = QboBringupManager._dependent_ready

    def __init__(self):
        self.active_profiles = {}
        self._failed_dependency_stops = set()
        self.bootstrap_gate = BootstrapGate()
        self.profile_bootstrap_gates = {p: BootstrapGate() for p in ('VOICE_OUTPUT', 'VOICE_INPUT', 'CONVERSATION_ENGINE')}
        self.profile_readiness = Mock()
        self._functional_status = Mock(return_value=(True, 'READY'))
        self.boot_bootstrap_policy = 'DISABLED_THIS_BOOT'
        self.get_logger = Mock(return_value=Mock())


class ManagerPolicyTests(unittest.TestCase):
    def setUp(self):
        self.manager = ManagerHarness()
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.manager.launch_dir = temp.name
        for filename in ('profile_minimal.launch.py', 'profile_vision.launch.py'):
            (Path(temp.name) / filename).touch()
        self.response = ManageProfile.Response

    def test_voice_bootstrap_waits_for_minimal_and_cannot_repeat(self):
        gate = self.manager.profile_bootstrap_gates['VOICE_OUTPUT']
        gate.arm(True, origin='BOOT', ttl_s=300)
        token = gate.snapshot()[1]
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertFalse(self.request('VOICE_OUTPUT', 'BOOTSTRAP_PROFILE:' + token).success)
            factory.assert_not_called()
        # A request without its prerequisite cancels admission.
        self.assertEqual(gate.snapshot()[0], 'CANCELED')

    def test_voice_bootstrap_after_minimal_and_manual_stop_revokes(self):
        self.add_profile('MINIMAL')
        gate = self.manager.profile_bootstrap_gates['VOICE_OUTPUT']
        gate.arm(True, origin='BOOT', ttl_s=300)
        token = gate.snapshot()[1]
        (Path(self.manager.launch_dir) / 'voice_output.launch.py').touch()
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            factory.return_value.get_state.return_value = STATE_RUNNING
            factory.return_value.stop.return_value = True
            self.assertTrue(self.request('VOICE_OUTPUT', 'BOOTSTRAP_PROFILE:' + token).success)
            self.assertTrue(self.request('VOICE_OUTPUT', 'STOP').success)
            self.assertFalse(self.request('VOICE_OUTPUT', 'BOOTSTRAP_PROFILE:' + token).success)
            factory.assert_called_once()

    def test_voice_gate_cancelled_by_manual_mutation_and_other_profile_denied(self):
        self.add_profile('MINIMAL')
        gate = self.manager.profile_bootstrap_gates['VOICE_OUTPUT']
        gate.arm(True, origin='BOOT', ttl_s=300)
        token = gate.snapshot()[1]
        self.assertFalse(self.request('VISION', 'BOOTSTRAP_PROFILE:' + token).success)
        self.request('VOICE_OUTPUT', 'STOP')
        self.assertFalse(self.request('VOICE_OUTPUT', 'BOOTSTRAP_PROFILE:' + token).success)
        self.assertEqual(gate.snapshot()[0], 'CANCELED')

    def test_d6_chain_waits_for_functional_and_exact_prefix(self):
        self.add_profile('MINIMAL')
        self.add_profile('VOICE_OUTPUT')
        gate = self.manager.profile_bootstrap_gates['VOICE_INPUT']
        gate.arm(True, origin='BOOT', ttl_s=300)
        token = gate.snapshot()[1]
        (Path(self.manager.launch_dir) / 'voice_input.launch.py').touch()
        self.manager._functional_status.return_value = (False, 'DIAGNOSTIC_STALE')
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertFalse(self.request('VOICE_INPUT', 'BOOTSTRAP_PROFILE:' + token).success)
            factory.assert_not_called()
        self.assertEqual(gate.snapshot()[0], 'CANCELED')

    def test_d6_chain_then_manual_stop_cancels_pending_aiml(self):
        self.add_profile('MINIMAL')
        self.add_profile('VOICE_OUTPUT')
        gate = self.manager.profile_bootstrap_gates['VOICE_INPUT']
        gate.arm(True, origin='BOOT', ttl_s=300)
        aiml = self.manager.profile_bootstrap_gates['CONVERSATION_ENGINE']
        aiml.arm(True, origin='BOOT', ttl_s=420)
        token, aiml_token = gate.snapshot()[1], aiml.snapshot()[1]
        (Path(self.manager.launch_dir) / 'voice_input.launch.py').touch()
        (Path(self.manager.launch_dir) / 'conversation_engine.launch.py').touch()
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            factory.return_value.get_state.return_value = STATE_RUNNING
            factory.return_value.stop.return_value = True
            self.assertTrue(self.request('VOICE_INPUT', 'BOOTSTRAP_PROFILE:' + token).success)
            self.assertTrue(self.request('VOICE_INPUT', 'STOP').success)
            self.assertFalse(self.request('CONVERSATION_ENGINE', 'BOOTSTRAP_PROFILE:' + aiml_token).success)
            factory.assert_called_once()
        self.assertEqual(aiml.snapshot()[0], 'CANCELED')

    def test_boot_origin_uses_same_manual_priority(self):
        self.assertTrue(self.manager.bootstrap_gate.arm(True, origin='BOOT', ttl_s=180))
        token = self.manager.bootstrap_gate.snapshot()[1]
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.request('MINIMAL', 'STOP')
            self.assertFalse(self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token).success)
            factory.assert_not_called()

    def test_bootstrap_exactly_once_and_no_retry_on_failure(self):
        arm = self.request('MINIMAL', 'ARM_MINIMAL_BOOTSTRAP')
        self.assertTrue(arm.success)
        token = self.manager.bootstrap_gate.snapshot()[1]
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            proc = factory.return_value
            proc.start.return_value = False
            proc.get_state.return_value = STATE_ERROR
            first = self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token)
            self.assertFalse(first.success)
            self.assertEqual(first.profile_state, STATE_ERROR)
            refused = self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token)
            self.assertFalse(refused.success)
            self.assertEqual(refused.profile_state, STATE_ERROR)
            self.assertIs(self.manager.active_profiles['MINIMAL'], proc)
            factory.assert_called_once()
            proc.start.assert_called_once()
            proc.stop.assert_not_called()

    def test_bootstrap_rejected_without_arm_or_manual_stop_first(self):
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertFalse(self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + 'a'*32).success)
            self.assertTrue(self.request('MINIMAL', 'ARM_MINIMAL_BOOTSTRAP').success)
            token = self.manager.bootstrap_gate.snapshot()[1]
            self.request('MINIMAL', 'STOP')
            self.assertFalse(self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token).success)
            factory.assert_not_called()

    def test_bootstrap_never_other_profile_and_manual_start_revokes(self):
        self.assertFalse(self.request('VISION', 'ARM_MINIMAL_BOOTSTRAP').success)
        self.assertTrue(self.request('MINIMAL', 'ARM_MINIMAL_BOOTSTRAP').success)
        token = self.manager.bootstrap_gate.snapshot()[1]
        self.assertFalse(self.request('VISION', 'BOOTSTRAP_MINIMAL:' + token).success)
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            proc = factory.return_value
            proc.start.return_value = True
            proc.get_state.return_value = STATE_RUNNING
            manual = self.request('MINIMAL', 'START')
            self.assertTrue(manual.success)
            self.assertEqual(manual.profile_state, STATE_RUNNING)
            refused = self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token)
            self.assertFalse(refused.success)
            self.assertEqual(refused.profile_state, STATE_RUNNING)
            self.assertIs(self.manager.active_profiles['MINIMAL'], proc)
            factory.assert_called_once()
            proc.start.assert_called_once()
            proc.stop.assert_not_called()

    def test_bootstrap_success_and_manual_stop_no_restart(self):
        self.assertTrue(self.request('MINIMAL', 'ARM_MINIMAL_BOOTSTRAP').success)
        token = self.manager.bootstrap_gate.snapshot()[1]
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            proc = factory.return_value
            proc.start.return_value = proc.stop.return_value = True
            proc.get_state.return_value = STATE_RUNNING
            self.assertTrue(self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token).success)
            self.assertTrue(self.request('MINIMAL', 'STOP').success)
            self.assertFalse(self.request('MINIMAL', 'BOOTSTRAP_MINIMAL:' + token).success)
            factory.assert_called_once()

    def test_failed_spawn_kept_for_diagnostics(self):
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = False
            result = QboBringupManager._handle_start(self.manager, 'MINIMAL', self.response())
            self.assertFalse(result.success)
            self.assertEqual(result.profile_state, STATE_ERROR)
            self.assertIs(self.manager.active_profiles['MINIMAL'], factory.return_value)

    def test_start_error_never_cleans_or_replaces(self):
        old = Mock()
        old.get_state.return_value = STATE_ERROR
        old.stop.return_value = False
        self.manager.active_profiles['MINIMAL'] = old
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            # Repeated START requests (e.g. SBE watchdog) do not retry.
            for _ in range(3):
                result = self.request('MINIMAL', 'START')
                self.assertFalse(result.success)
                self.assertEqual(result.profile_state, STATE_ERROR)
                self.assertIn('Use RESTART or STOP then START', result.message)
            old.stop.assert_not_called()
            factory.assert_not_called()
            self.assertIs(self.manager.active_profiles['MINIMAL'], old)

    def test_explicit_restart_can_recover_error(self):
        old = Mock()
        old.get_state.return_value = STATE_ERROR
        old.stop.return_value = True
        self.manager.active_profiles['MINIMAL'] = old
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            result = self.request('MINIMAL', 'RESTART')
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

    def add_profile(self, name, state=STATE_RUNNING, stop_success=True):
        proc = Mock()
        proc.get_state.return_value = state
        proc.stop.return_value = stop_success
        self.manager.active_profiles[name] = proc
        return proc

    def request(self, name, action):
        req = ManageProfile.Request()
        req.profile_name = name
        req.action = action
        return self.manager._handle_manage_profile(req, self.response())

    def test_stop_minimal_refused_with_dependents(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION')
        result = self.request('MINIMAL', 'STOP')
        self.assertFalse(result.success)
        self.assertEqual(result.profile_state, STATE_RUNNING)
        self.assertIn('VISION', result.message)
        minimal.stop.assert_not_called()
        vision.stop.assert_not_called()

    def test_restart_minimal_refused_with_dependents(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION')
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            result = self.request('MINIMAL', 'RESTART')
            self.assertFalse(result.success)
            self.assertEqual(result.profile_state, STATE_RUNNING)
            factory.assert_not_called()
        minimal.stop.assert_not_called()
        vision.stop.assert_not_called()

    def test_all_tracked_dependent_states_block(self):
        for state in (STATE_STARTING, STATE_RUNNING, STATE_STOPPING, STATE_ERROR, STATE_STOPPED):
            with self.subTest(state=state):
                self.manager.active_profiles.clear()
                minimal = self.add_profile('MINIMAL')
                dependent = self.add_profile('VISION', state)
                for action in ('STOP', 'RESTART'):
                    self.assertFalse(self.request('MINIMAL', action).success)
                minimal.stop.assert_not_called()
                dependent.stop.assert_not_called()

    def test_stop_dependents_then_minimal(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION', STATE_ERROR)
        self.assertTrue(self.request('VISION', 'STOP').success)
        self.assertTrue(self.request('MINIMAL', 'STOP').success)
        vision.stop.assert_called_once()
        minimal.stop.assert_called_once()
        self.assertFalse(self.manager.active_profiles)

    def test_restart_dependent_requires_running_minimal_before_stop(self):
        vision = self.add_profile('VISION')
        for state in (None, STATE_ERROR, STATE_STARTING, STATE_STOPPING, STATE_STOPPED):
            with self.subTest(state=state):
                self.manager.active_profiles.pop('MINIMAL', None)
                if state is not None:
                    self.add_profile('MINIMAL', state)
                with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
                    result = self.request('VISION', 'RESTART')
                    self.assertFalse(result.success)
                    self.assertEqual(result.profile_state, STATE_RUNNING)
                    self.assertIn('MINIMAL', result.message)
                    factory.assert_not_called()
                vision.stop.assert_not_called()

    def test_restart_missing_file_does_not_stop_existing_profile(self):
        minimal = self.add_profile('MINIMAL')
        (Path(self.manager.launch_dir) / 'profile_minimal.launch.py').unlink()
        result = self.request('MINIMAL', 'RESTART')
        self.assertFalse(result.success)
        self.assertEqual(result.profile_state, STATE_RUNNING)
        minimal.stop.assert_not_called()

    def test_restart_clean_profile(self):
        minimal = self.add_profile('MINIMAL')
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            result = self.request('MINIMAL', 'RESTART')
            self.assertTrue(result.success)
            self.assertIs(self.manager.active_profiles['MINIMAL'], factory.return_value)
        minimal.stop.assert_called_once()

    def test_restart_dependent_when_minimal_running(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION')
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            factory.return_value.start.return_value = True
            result = self.request('VISION', 'RESTART')
            self.assertTrue(result.success)
            self.assertIs(self.manager.active_profiles['VISION'], factory.return_value)
        minimal.stop.assert_not_called()
        vision.stop.assert_called_once()

    def test_failed_restart_cleanup_does_not_spawn(self):
        minimal = self.add_profile('MINIMAL', STATE_ERROR, stop_success=False)
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            result = self.request('MINIMAL', 'RESTART')
            self.assertFalse(result.success)
            factory.assert_not_called()
        self.assertIs(self.manager.active_profiles['MINIMAL'], minimal)

    def test_restart_error_blocked_by_tracked_dependent(self):
        minimal = self.add_profile('MINIMAL', STATE_ERROR)
        self.add_profile('VISION', STATE_ERROR)
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            result = self.request('MINIMAL', 'RESTART')
            self.assertFalse(result.success)
            self.assertEqual(result.profile_state, STATE_ERROR)
            self.assertIn('VISION', result.message)
            factory.assert_not_called()
        minimal.stop.assert_not_called()

    def test_restart_rechecks_dependencies_after_stop(self):
        minimal = self.add_profile('MINIMAL')
        vision = self.add_profile('VISION')
        def lose_minimal():
            minimal.get_state.return_value = STATE_ERROR
            return True
        vision.stop.side_effect = lose_minimal
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            self.assertFalse(self.request('VISION', 'RESTART').success)
            factory.assert_not_called()
        self.assertNotIn('VISION', self.manager.active_profiles)

    def test_disabled_navigation_refused_before_any_operation(self):
        self.add_profile('MINIMAL')
        with patch('qbo_bringup.qbo_bringup_manager.ProfileProcess') as factory:
            for action in ('START', 'RESTART'):
                result = self.request('NAVIGATION', action)
                self.assertFalse(result.success)
                self.assertEqual(result.profile_state, STATE_STOPPED)
            factory.assert_not_called()

    def test_lock_failure_refuses_before_ros_init(self):
        with patch('qbo_bringup.qbo_bringup_manager.manager_lock',
                   side_effect=ManagerLockError('lock busy')), \
             patch('qbo_bringup.qbo_bringup_manager.rclpy.init') as init:
            with self.assertRaises(SystemExit) as exc:
                main()
            self.assertEqual(exc.exception.code, 1)
            init.assert_not_called()


if __name__ == '__main__':
    unittest.main()
