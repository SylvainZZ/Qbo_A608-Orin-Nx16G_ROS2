"""Contract tests against the native Bringup diagnostic shape, without ROS."""
import unittest
from pathlib import Path

from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.diagnostics import DiagnosticCache
from qbo_interface.web_server import DashboardWeb

from test_phase2a_diagnostics import Clock, status


AVAILABLE = 'MINIMAL, VISION, VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE'


def manager(level=0, running='none', tracked='none', errors='none', count='0', **overrides):
    values = {
        'available_profiles': AVAILABLE, 'disabled_profiles': 'NAVIGATION',
        'active_profiles': running, 'tracked_profiles': tracked,
        'error_profiles': errors, 'active_profiles_count': count,
    }
    values.update(overrides)
    return status('qbo_bringup_manager', 'qbo_bringup/manager', level, 'Manager message', **values)


def profile(name='MINIMAL', state='RUNNING', level=0, alive='true'):
    return status(name.lower(), 'qbo_bringup/profile/' + name,
                  level, 'Profile message', state=state, alive=alive, pid='123')


def running_manager():
    return manager(running='MINIMAL', tracked='MINIMAL', count='1')


class BringupTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.cache = DiagnosticCache(clock=self.clock)

    def view(self):
        return self.cache.snapshot()['bringup']

    def row(self, name='MINIMAL'):
        return next(r for r in self.view()['profiles'] if r['name'] == name)

    def test_absence_is_not_idle(self):
        self.cache.ingest([profile()])
        self.assertEqual(self.view()['state'], 'MISSING')
        self.assertEqual(self.view()['profiles'], [])
        self.assertIsNone(self.view()['running_count'])

    def test_idle_uses_announced_inventory(self):
        self.cache.ingest([manager()])
        self.assertEqual(self.view()['state'], 'IDLE')
        self.assertEqual(self.view()['running_count'], 0)
        self.assertEqual(self.view()['available_count'], 5)
        self.assertEqual(self.row()['state'], 'NOT_TRACKED')
        self.assertEqual(self.row('NAVIGATION')['state'], 'DISABLED')
        self.cache.ingest([manager(available_profiles='MINIMAL, NEW_PROFILE', disabled_profiles='')])
        self.assertEqual(self.view()['available_count'], 2)
        self.assertEqual(self.row('NEW_PROFILE')['state'], 'NOT_TRACKED')

    def test_same_batch_running_and_technical_health_independent(self):
        self.cache.ingest([running_manager(), profile()])
        self.cache.ingest([status('Qboard_1', 'Base Status', 2)])
        self.assertEqual(self.view()['state'], 'ACTIVE')
        self.assertEqual(self.view()['running_count'], 1)
        self.assertEqual(self.row()['state'], 'RUNNING')
        self.assertEqual(self.cache.snapshot()['nodes']['Qboard_1'], 2)
        self.assertEqual(self.view()['native_state'], 'OK')

    def test_error_tracked_not_running(self):
        self.cache.ingest([manager(level=2, tracked='MINIMAL', errors='MINIMAL'),
                           profile(state='ERROR', level=2, alive='false')])
        self.assertEqual(self.view()['state'], 'ERROR')
        self.assertEqual(self.view()['running_count'], 0)
        self.assertEqual(self.row()['state'], 'ERROR')

    def test_stop_start_transitions(self):
        for state in ('STARTING', 'STOPPING'):
            with self.subTest(state=state):
                self.cache.ingest([manager(level=1, tracked='MINIMAL'), profile(state=state, level=1)])
                self.assertEqual(self.view()['state'], 'TRANSITION')
                self.assertEqual(self.row()['state'], state)

    def test_stop_and_restart_never_reuse_old_profile(self):
        self.cache.ingest([running_manager(), profile()])
        # Identical monotonic time deliberately: rounded ages cannot prove co-reception.
        self.cache.ingest([manager()])
        self.assertEqual(self.row()['state'], 'NOT_TRACKED')
        self.assertEqual(len(self.cache.snapshot()['diagnostics']['entries']), 2)
        self.cache.ingest([running_manager()])
        self.assertEqual(self.row()['state'], 'UNKNOWN')
        self.cache.ingest([profile()])
        self.assertEqual(self.row()['state'], 'UNKNOWN')
        self.cache.ingest([running_manager(), profile()])
        self.assertEqual(self.row()['state'], 'RUNNING')

    def test_manager_expiry_and_recovery(self):
        self.cache.ingest([running_manager(), profile()])
        self.clock.now += 10
        self.assertEqual(self.view()['state'], 'STALE')
        self.assertIsNone(self.view()['running_count'])
        self.assertIsNone(self.view()['available_count'])
        self.assertTrue(all(r['state'] == 'UNKNOWN' for r in self.view()['profiles']))
        self.cache.ingest([manager()])
        self.assertEqual(self.view()['state'], 'IDLE')
        self.assertEqual(self.row()['state'], 'NOT_TRACKED')

    def test_incomplete_or_conflicting_lists(self):
        for candidate in (
            manager(tracked_profiles=''), manager(active_profiles_count='1'),
            manager(available_profiles='MINIMAL, MINIMAL'),
            manager(available_profiles='MINIMAL, NAVIGATION'),
            manager(tracked='NAVIGATION'), manager(running='MINIMAL', count='1'),
            manager(running='MINIMAL', tracked='MINIMAL', errors='MINIMAL', count='1', level=2),
            manager(level=2), manager(level=3),
        ):
            with self.subTest(values=candidate.values):
                self.cache.ingest([candidate])
                self.assertEqual(self.view()['state'], 'INVALID')
                self.assertIsNone(self.view()['running_count'])

    def test_missing_and_duplicate_keys(self):
        entry = manager()
        entry.values = [pair for pair in entry.values if pair.key != 'tracked_profiles']
        self.cache.ingest([entry])
        self.assertEqual(self.view()['state'], 'INVALID')
        entry = manager()
        entry.values.append(entry.values[0])
        self.cache.ingest([entry])
        self.assertEqual(self.view()['state'], 'INVALID')

    def test_duplicate_manager_or_profile_in_one_array(self):
        self.cache.ingest([manager(), manager()])
        self.assertEqual(self.view()['state'], 'INVALID')
        self.cache.ingest([running_manager(), profile(), profile()])
        self.assertEqual(self.row()['state'], 'UNKNOWN')
        self.cache.ingest([running_manager(), profile()])
        self.assertEqual(self.row()['state'], 'RUNNING')

    def test_individual_incoherence_and_wrong_identity(self):
        for item in (profile(alive='false'), profile(state='ERROR', level=2),
                     profile(state='RUNNING', level=1), profile(name='VISION')):
            with self.subTest(item=item):
                self.cache.ingest([running_manager(), item])
                self.assertEqual(self.row()['state'], 'UNKNOWN')
        wrong = profile()
        wrong.hardware_id = 'wrong'
        self.cache.ingest([running_manager(), wrong])
        self.assertEqual(self.row()['state'], 'UNKNOWN')
        self.cache.ingest([manager(), profile()])
        self.assertEqual(self.view()['state'], 'INVALID')

    def test_native_error_remains_visible_with_invalid_data(self):
        self.cache.ingest([manager(level=2, errors='MINIMAL')])
        self.assertEqual(self.view()['state'], 'INVALID')
        self.assertEqual(self.view()['native_state'], 'ERROR')


class BringupWebTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_transport_keeps_socket_across_manager_changes(self):
        cache = DiagnosticCache(clock=Clock())
        static = Path(__file__).resolve().parents[1] / 'static'

        def snap(timestamp):
            return {'type': 'snapshot', 'read_only': True, 'timestamp': timestamp,
                    'social_received': False, **cache.snapshot()}

        dashboard = DashboardWeb(static, snap('1'))
        async with TestClient(TestServer(dashboard.app)) as client:
            async with client.ws_connect('/ws') as ws:
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['state'], 'MISSING')
                cache.ingest([manager()])
                dashboard.set_snapshot(snap('2'))
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['state'], 'IDLE')
                cache.ingest([running_manager(), profile()])
                dashboard.set_snapshot(snap('3'))
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['state'], 'ACTIVE')
                cache.ingest([manager()])
                dashboard.set_snapshot(snap('4'))
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['profiles'][0]['state'],
                                 'NOT_TRACKED')
                cache.clock.now += 11
                dashboard.set_snapshot(snap('5'))
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['state'], 'STALE')
                cache.ingest([manager()])
                dashboard.set_snapshot(snap('6'))
                self.assertEqual((await ws.receive_json(timeout=3))['bringup']['state'], 'IDLE')
                # Only a synthetic, non-operational message to verify rejection.
                await ws.send_json({'command': 'phase2c_probe'})
                while True:
                    data = await ws.receive_json(timeout=3)
                    if data['type'] == 'command_result':
                        self.assertEqual(data['status'], 'error')
                        break


class BringupProbeTests(unittest.TestCase):
    def test_operator_stages(self):
        import sys
        from importlib.util import module_from_spec, spec_from_file_location
        scripts = Path(__file__).resolve().parents[1] / 'scripts'
        sys.path.insert(0, str(scripts))
        try:
            spec = spec_from_file_location('probe_phase2c_tested', scripts / 'probe_phase2c.py')
            probe = module_from_spec(spec)
            spec.loader.exec_module(probe)
        finally:
            sys.path.remove(str(scripts))
        clock = Clock()
        cache = DiagnosticCache(clock=clock)

        def verify(stage, after_stop=False):
            checks = list(probe.stage_checks(cache.snapshot(), stage, after_stop))
            self.assertTrue(all(result for _, result in checks), checks)

        verify('absent')
        cache.ingest([manager()])
        verify('idle')
        cache.ingest([running_manager(), profile()])
        cache.ingest([status(hw, 'Test') for hw in probe.MINIMAL_PRODUCERS - {'qbo_bringup_manager'}])
        verify('minimal')
        cache.ingest([manager()])
        clock.now += 11
        cache.ingest([manager()])
        verify('idle', after_stop=True)
        clock.now += 11
        verify('stale')
        cache.ingest([manager()])
        verify('idle')

    def test_probe_rejects_reuse_of_old_profile_detail(self):
        import sys
        scripts = Path(__file__).resolve().parents[1] / 'scripts'
        sys.path.insert(0, str(scripts))
        try:
            import probe_phase2c
        finally:
            sys.path.remove(str(scripts))
        cache = DiagnosticCache(clock=Clock())
        cache.ingest([running_manager(), profile()])
        cache.ingest([running_manager()])
        results = dict(probe_phase2c.stage_checks(cache.snapshot(), 'minimal'))
        self.assertFalse(results['expected per-profile states and disabled NAVIGATION'])
