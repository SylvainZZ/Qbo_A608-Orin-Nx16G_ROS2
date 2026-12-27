"""HTTP/WebSocket regression tests using real aiohttp and synthetic data.

No ROS runtime or physical robot is needed (or started).
"""

from html.parser import HTMLParser
from pathlib import Path
import unittest

from aiohttp import WSMsgType, WSServerHandshakeError
from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.web_server import DashboardWeb


STATIC = Path(__file__).resolve().parents[1] / 'static'


class ActionControls(HTMLParser):
    def __init__(self):
        super().__init__()
        self.in_actions = False
        self.controls = []

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if attrs.get('id') == 'tab-actions':
            self.in_actions = True
        if self.in_actions and tag in ('button', 'input'):
            self.controls.append(attrs)


class Phase1WebTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.snapshot = {
            'type': 'snapshot', 'read_only': True, 'timestamp': 'test-1',
            'battery': {'voltage': None}, 'nodes': {},
        }
        self.dashboard = DashboardWeb(STATIC, self.snapshot)
        self.client = TestClient(TestServer(self.dashboard.app))
        await self.client.start_server()

    async def asyncTearDown(self):
        await self.client.close()

    async def test_index_and_disabled_actions(self):
        response = await self.client.get('/')
        self.assertEqual(response.status, 200)
        html = await response.text()
        self.assertIn('Lecture seule', html)
        self.assertIn('En cours de développement', html)
        self.assertNotIn('Phase 3B', html)
        self.assertIn('Dashboard', html)
        parser = ActionControls()
        parser.feed(html)
        self.assertGreater(len(parser.controls), 40)
        self.assertTrue(all('disabled' in attrs for attrs in parser.controls))

    async def test_static_assets_exact(self):
        for path in STATIC.rglob('*'):
            if path.is_file():
                relative = path.relative_to(STATIC).as_posix()
                response = await self.client.get('/static/' + relative)
                self.assertEqual(response.status, 200, relative)
                self.assertEqual(await response.read(), path.read_bytes(), relative)

    async def test_snapshot_without_ros(self):
        async with self.client.ws_connect('/ws') as ws:
            data = await ws.receive_json(timeout=3)
            self.assertEqual(data, self.snapshot)

    async def test_all_commands_rejected(self):
        async with self.client.ws_connect('/ws') as ws:
            await ws.receive_json(timeout=3)
            for message in [
                '{"command":"phase1_probe"}',
                '{"command":"send_intent","intent_type":"SYNTHETIC_PROBE"}',
                '{"command":"set_goal"}',
                'not json',
                '[]',
            ]:
                await ws.send_str(message)
                while True:
                    data = await ws.receive_json(timeout=3)
                    if data['type'] == 'command_result':
                        break
                self.assertEqual(data['status'], 'error')
            await ws.send_bytes(b'probe')
            while True:
                data = await ws.receive_json(timeout=3)
                if data['type'] == 'command_result':
                    break
            self.assertEqual(data['status'], 'error')

    async def test_multiple_clients_and_reconnection(self):
        async with self.client.ws_connect('/ws') as first:
            async with self.client.ws_connect('/ws') as second:
                await first.receive_json(timeout=3)
                await second.receive_json(timeout=3)
                updated = {**self.snapshot, 'timestamp': 'test-2'}
                self.dashboard.set_snapshot(updated)
                for ws in (first, second):
                    data = await ws.receive_json(timeout=3)
                    self.assertEqual(data, updated)
        async with self.client.ws_connect('/ws') as reconnected:
            self.assertEqual(await reconnected.receive_json(timeout=3), updated)

    async def test_origin_and_host_restrictions(self):
        for headers in [
            {'Origin': 'http://foreign.invalid'},
            {'Host': 'foreign.invalid'},
        ]:
            response = await self.client.get('/', headers=headers)
            self.assertEqual(response.status, 403)
        with self.assertRaises(WSServerHandshakeError) as rejected:
            await self.client.ws_connect('/ws', headers={'Origin': 'http://foreign.invalid'})
        self.assertEqual(rejected.exception.status, 403)
        origin = str(self.client.make_url('/')).rstrip('/')
        async with self.client.ws_connect('/ws', headers={'Origin': origin}) as ws:
            self.assertEqual(await ws.receive_json(timeout=3), self.snapshot)

    async def test_cleanup_closes_clients(self):
        ws = await self.client.ws_connect('/ws')
        await ws.receive_json(timeout=3)
        await self.client.server.close()
        msg = await ws.receive(timeout=3)
        self.assertIn(msg.type, (WSMsgType.CLOSE, WSMsgType.CLOSED))
        self.assertEqual(self.dashboard.clients, set())
        self.assertIsNone(self.dashboard.task)


if __name__ == '__main__':
    unittest.main()
