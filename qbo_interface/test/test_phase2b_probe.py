"""Real local HTTP/WS transport + read-only probe, with synthetic fixtures."""

import asyncio
from contextlib import redirect_stdout, suppress
from io import StringIO
from pathlib import Path
from types import SimpleNamespace
import unittest

from aiohttp.test_utils import TestServer

from qbo_interface.diagnostics import DiagnosticCache
from qbo_interface.web_server import DashboardWeb

# Import the read-only script without changing the installed package.
from importlib.util import module_from_spec, spec_from_file_location

ROOT = Path(__file__).resolve().parents[1]
spec = spec_from_file_location('probe_phase2b_tested', ROOT / 'scripts/probe_phase2b.py')
probe = module_from_spec(spec)
spec.loader.exec_module(probe)


def fixture_status(hw, name, level=0):
    return SimpleNamespace(
        hardware_id=hw, name=name, level=level,
        message='Synthetic fixture', values=[SimpleNamespace(key='Test', value='Value')],
    )


class Phase2bProbeTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self, missing=None, startup=False):
        cache = DiagnosticCache()
        cache.ingest([fixture_status(hw, 'Test', 1) for hw in probe.MINIMAL_PRODUCERS
                      if hw != missing])
        if startup:
            cache.ingest([SimpleNamespace(hardware_id='', name='base_ctrl: Base Status',
                                         level=0, message='Node starting up', values=[])])
        state = {'type':'snapshot', 'read_only':True, 'social_received':False,
                 'timestamp':'1', **cache.snapshot()}
        dashboard = DashboardWeb(ROOT / 'static', state)
        async with TestServer(dashboard.app) as server:
            # Periodically refresh as the real ROS collector does.
            async def refresh():
                tick = 1
                while True:
                    tick += 1
                    dashboard.set_snapshot({**state, 'timestamp':str(tick), **cache.snapshot()})
                    await asyncio.sleep(.2)
            task = asyncio.create_task(refresh())
            try:
                output = StringIO()
                with redirect_stdout(output):
                    code = await probe.run(str(server.make_url('/')).rstrip('/'))
                return code, output.getvalue()
            finally:
                task.cancel()
                with suppress(asyncio.CancelledError):
                    await task

    async def test_complete_native_coverage_with_warn_still_passes(self):
        code, output = await self.execute()
        self.assertEqual(code, 0)
        self.assertIn('SUMMARY: 8/8 checks passed', output)
        self.assertIn('WARN (native=1', output)

    async def test_missing_producer_reports_incomplete_coverage_not_health(self):
        code, output = await self.execute('2886:001a')
        self.assertEqual(code, 1)
        self.assertIn('Not recently observed: 2886:001a', output)
        self.assertIn('SUMMARY: 7/8 checks passed', output)

    async def test_empty_hardware_id_logs_message_and_value_count(self):
        code, output = await self.execute(startup=True)
        self.assertEqual(code, 0)
        self.assertIn("message='Node starting up', values=0", output)
        self.assertIn('SUMMARY: 8/8 checks passed', output)

    def test_invalid_record_not_counted_as_valid_native_data(self):
        cache = DiagnosticCache()
        cache.ingest([fixture_status('a', 'status', 3)])
        record = cache.snapshot()['diagnostics']['entries'][0]
        self.assertTrue(probe.valid_record(record))
        self.assertFalse(probe.valid_record({**record, 'state':'OK'}))
        self.assertFalse(probe.valid_record({**record, 'values':[{'key':'x', 'value':42}]}))


if __name__ == '__main__':
    unittest.main()
