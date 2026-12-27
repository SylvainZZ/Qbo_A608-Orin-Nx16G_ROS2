"""Diagnostic contracts with a deterministic clock; no ROS or hardware."""

from pathlib import Path
from types import SimpleNamespace
import json
import unittest

from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.diagnostics import DiagnosticCache, MAX_ENTRIES, number
from qbo_interface.web_server import DashboardWeb


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


def status(hw, name, level=0, message='test', **values):
    return SimpleNamespace(
        hardware_id=hw, name=name, level=level, message=message,
        values=[SimpleNamespace(key=k, value=v) for k, v in values.items()],
    )


class DiagnosticTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.cache = DiagnosticCache(clock=self.clock)

    def test_initial_state_unknown(self):
        snapshot = self.cache.snapshot()
        self.assertEqual(snapshot['diagnostics']['entries'], [])
        self.assertEqual(snapshot['nodes'], {})
        for domain in ('battery', 'thermal'):
            self.assertTrue(all(v is None for v in snapshot[domain].values()))
        json.dumps(snapshot, allow_nan=False)

    def test_shared_id_does_not_overwrite_error(self):
        self.cache.ingest([
            status('Qboard_1', 'Base Status', 2, 'Motor fault'),
            status('Qboard_1', 'Sensors Status', 0),
        ])
        snapshot = self.cache.snapshot()
        self.assertEqual(snapshot['nodes'], {'Qboard_1': 2})
        self.assertEqual(len(snapshot['diagnostics']['entries']), 2)
        self.assertEqual(snapshot['diagnostics']['entries'][0]['message'], 'Motor fault')
        self.cache.ingest([status('Qboard_1', 'Base Status', 1)])
        self.assertEqual(self.cache.snapshot()['nodes']['Qboard_1'], 1)
        self.cache.ingest([status('Qboard_1', 'Base Status', 0)])
        self.assertEqual(self.cache.snapshot()['nodes']['Qboard_1'], 0)

    def test_independent_expiration_and_recovery(self):
        self.cache.ingest([status('Qboard_5', 'Nose Status', 2)])
        self.clock.now += 9
        self.cache.ingest([status('Qboard_5', 'Mouth Status', 0)])
        self.clock.now += 1
        snapshot = self.cache.snapshot()
        first, second = snapshot['diagnostics']['entries']
        self.assertEqual((first['level'], first['state']), (2, 'STALE'))
        self.assertEqual((first['age_s'], first['expired']), (10, True))
        self.assertEqual((second['age_s'], second['state']), (1, 'OK'))
        self.assertEqual(snapshot['nodes']['Qboard_5'], 3)
        self.cache.ingest([status('Qboard_5', 'Nose Status', 0)])
        self.assertEqual(self.cache.snapshot()['nodes']['Qboard_5'], 0)

    def test_fresh_fault_takes_precedence_over_expired(self):
        self.cache.ingest([status('orin', 'Temperature', 0)])
        self.clock.now += 10
        self.cache.ingest([status('orin', 'Network', 1)])
        self.assertEqual(self.cache.snapshot()['nodes']['orin'], 1)
        self.cache.ingest([status('orin', 'Storage', 2)])
        self.assertEqual(self.cache.snapshot()['nodes']['orin'], 2)

    def test_native_stale_not_mistaken_for_expiration(self):
        self.cache.ingest([status('Qboard_3', 'Battery Status', b'\x03', Voltage='13')])
        snapshot = self.cache.snapshot()
        entry = snapshot['diagnostics']['entries'][0]
        self.assertEqual(entry['state'], 'STALE')
        self.assertFalse(entry['expired'])
        self.assertEqual(entry['level'], 3)
        self.assertIsNone(snapshot['battery']['voltage'])

    def test_unknown_level_and_byte_encoding(self):
        for raw, level, summary in [(b'\x01', 1, 1), (b'\x07', 7, None),
                                    (99, 99, None), (b'', None, None),
                                    (True, None, None), ('0', None, None)]:
            with self.subTest(raw=raw):
                self.cache.ingest([status('x', 'one', raw)])
                snap = self.cache.snapshot()
                self.assertEqual(snap['diagnostics']['entries'][0]['level'], level)
                self.assertEqual(snap['nodes']['x'], summary)

    def test_same_task_on_different_hardware_and_empty_id(self):
        self.cache.ingest([status('a', 'Status'), status('b', 'Status', 1),
                           status('', 'Status', 2)])
        snapshot = self.cache.snapshot()
        self.assertEqual(len(snapshot['diagnostics']['entries']), 3)
        self.assertEqual(snapshot['nodes'], {'a': 0, 'b': 1})

    def test_snapshot_and_source_are_detached(self):
        incoming = status('Qboard_3', 'Battery Status', Voltage='12.7')
        self.cache.ingest([incoming])
        incoming.values[0].value = '99'
        snapshot = self.cache.snapshot()
        snapshot['diagnostics']['entries'][0]['values'][0]['value'] = '0'
        self.assertEqual(self.cache.snapshot()['battery']['voltage'], 12.7)

    def test_correct_native_telemetry_and_bool_values(self):
        self.cache.ingest([
            status('Qboard_3', 'qbo_arduqbo: Battery Status', 1, **{
                'Voltage': '12,74', 'Charge Mode': '4', 'Charge Mode Description': 'Battery operation',
                'External Power': 'False', 'Power PC': 'True', 'Power Qboard': 'True'}),
            status('orin-nx-16g', 'orin: A608 Temp', **{'CPU °C': '43.1', 'GPU °C': '40.2'}),
            status('orin-nx-16g', 'orin: A608 Fan/RAM/CPU', **{'RAM %': '25 %', 'CPU %': '9 %'}),
            status('orin-nx-16g', 'orin: A608 Power', **{'VDD_IN W': '8.5 W'}),
        ])
        snap = self.cache.snapshot()
        self.assertEqual(snap['battery'], {
            'voltage': 12.74, 'runtime_min': None, 'charging': 'Battery operation',
            'external_power': False, 'power_pc': True, 'power_qboard': True,
        })
        self.assertEqual(snap['thermal'], {
            'cpu_temp': 43.1, 'gpu_temp': 40.2, 'ram_pct': 25.0, 'cpu_pct': 9.0, 'power_w': 8.5,
        })

    def test_voltage_key_not_confused_with_servo_or_other_task(self):
        self.cache.ingest([
            status('qbo_dynamixel', 'Battery Status', Voltage='99'),
            status('Qboard_3', 'Other Battery Status', Voltage='99'),
        ])
        self.assertIsNone(self.cache.snapshot()['battery']['voltage'])

    def test_missing_and_invalid_values_replace_previous_values(self):
        self.cache.ingest([status('Qboard_3', 'Battery Status', Voltage='12.7')])
        self.assertEqual(self.cache.snapshot()['battery']['voltage'], 12.7)
        for values in ({}, {'Voltage': 'n/a'}, {'Voltage': 'NaN'},
                       {'Voltage': '13 invalid'}, {'Voltage': 'inf'}):
            self.cache.ingest([status('Qboard_3', 'Battery Status', **values)])
            self.assertIsNone(self.cache.snapshot()['battery']['voltage'])

    def test_duplicate_keys_preserved_but_measurement_unknown(self):
        incoming = status('Qboard_3', 'Battery Status', Voltage='12.7')
        incoming.values.append(SimpleNamespace(key='Voltage', value='13.2'))
        self.cache.ingest([incoming])
        snapshot = self.cache.snapshot()
        self.assertEqual(len(snapshot['diagnostics']['entries'][0]['values']), 2)
        self.assertIsNone(snapshot['battery']['voltage'])

    def test_ambiguous_producer_tasks_do_not_select_arbitrarily(self):
        self.cache.ingest([
            status('Qboard_3', 'a: Battery Status', Voltage='12.7'),
            status('Qboard_3', 'b: Battery Status', Voltage='13.2'),
        ])
        self.assertIsNone(self.cache.snapshot()['battery']['voltage'])

    def test_measurement_expires_without_another_message(self):
        self.cache.ingest([status('Qboard_3', 'Battery Status', Voltage='12.7')])
        self.clock.now += 10
        self.assertIsNone(self.cache.snapshot()['battery']['voltage'])
        self.cache.ingest([status('Qboard_3', 'Battery Status', Voltage='12.8')])
        self.assertEqual(self.cache.snapshot()['battery']['voltage'], 12.8)

    def test_configurable_threshold_and_invalid_config(self):
        cache = DiagnosticCache(2.5, self.clock)
        cache.ingest([status('x', 'one')])
        self.clock.now += 2.49
        self.assertEqual(cache.snapshot()['nodes']['x'], 0)
        self.clock.now += .011
        self.assertEqual(cache.snapshot()['nodes']['x'], 3)
        for invalid in (0, -1, float('nan'), float('inf'), True, '10'):
            with self.assertRaises(ValueError):
                DiagnosticCache(invalid)

    def test_bounded_identity_cache_and_eviction_count(self):
        for i in range(MAX_ENTRIES + 1):
            self.cache.ingest([status('x', str(i))])
        snapshot = self.cache.snapshot()
        self.assertEqual(len(snapshot['diagnostics']['entries']), MAX_ENTRIES)
        self.assertEqual(snapshot['diagnostics']['evictions'], 1)
        self.assertEqual(snapshot['diagnostics']['entries'][0]['name'], '1')

    def test_numeric_formats(self):
        for raw, expected in [('12,7 V', 12.7), ('12.7V', 12.7), ('1e1', 10.0),
                              ('-4', -4.0), ('12 W', None), ('12junk', None),
                              ('NaN', None), ('inf', None), ('1_2', None)]:
            with self.subTest(raw=raw):
                self.assertEqual(number(raw, 'V'), expected)


class DiagnosticWebTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_snapshot_transport_and_expiration(self):
        clock = Clock()
        cache = DiagnosticCache(clock=clock)
        cache.ingest([status('Qboard_3', 'Battery Status', Voltage='12.7')])
        dashboard = DashboardWeb(
            Path(__file__).resolve().parents[1] / 'static',
            {'type': 'snapshot', 'read_only': True, **cache.snapshot()},
        )
        async with TestClient(TestServer(dashboard.app)) as client:
            async with client.ws_connect('/ws') as ws:
                first = await ws.receive_json(timeout=3)
                self.assertEqual(first['battery']['voltage'], 12.7)
                clock.now += 10
                dashboard.set_snapshot({'type': 'snapshot', 'read_only': True, **cache.snapshot()})
                second = await ws.receive_json(timeout=3)
                self.assertEqual(second['diagnostics']['entries'][0]['state'], 'STALE')
                self.assertIsNone(second['battery']['voltage'])


if __name__ == '__main__':
    unittest.main()
