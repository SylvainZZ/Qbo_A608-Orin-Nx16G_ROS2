"""STATUS bridge and HTTP protection tests, without a ROS or hardware runtime."""
import asyncio
from concurrent.futures import Future
from pathlib import Path
from threading import Event, Thread, get_ident
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.profile_status import ProfileStatusBridge
from qbo_interface.web_server import DashboardWeb


class FakeClock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now


class FakeClient:
    def __init__(self):
        self.ready = True
        self.calls = []
        self.pending = []
        self.removed = []
        self.discovery_error = False

    def service_is_ready(self):
        if self.discovery_error:
            raise RuntimeError('Test discovery failure')
        return self.ready

    def call_async(self, request):
        self.calls.append(request)
        future = Future()
        self.pending.append(future)
        return future

    def remove_pending_request(self, future):
        self.removed.append(future)


def reply(success=True, state=0, message='Profile MINIMAL is not running (STOPPED)',
          active=(), failed=()):
    return SimpleNamespace(success=success, profile_state=state, message=message,
                           active_nodes=list(active), failed_nodes=list(failed))


class ProfileStatusTests(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.client = FakeClient()
        self.bridge = ProfileStatusBridge(self.client, SimpleNamespace, self.clock)

    def test_discovery_does_not_send_requests(self):
        self.client.ready = False
        self.assertEqual(self.bridge.snapshot(), {'available': False, 'busy': False})
        self.bridge.tick()
        self.client.ready = True
        self.assertTrue(self.bridge.snapshot()['available'])
        self.bridge.tick()
        self.assertEqual(self.client.calls, [])

    def test_discovery_exception_is_unknown(self):
        self.client.discovery_error = True
        self.assertIsNone(self.bridge.snapshot()['available'])
        pending = self.bridge.submit('MINIMAL')
        self.bridge.tick()
        self.assertEqual(pending.result()[0], 503)
        self.assertEqual(self.client.calls, [])

    def test_unavailable_at_dispatch(self):
        pending = self.bridge.submit('MINIMAL')
        self.client.ready = False
        self.bridge.tick()
        self.assertEqual(pending.result()[0], 503)
        self.assertFalse(self.bridge.snapshot()['busy'])
        self.assertEqual(self.client.calls, [])

    def test_valid_call_hardcodes_status_and_keeps_native_response(self):
        pending = self.bridge.submit('MINIMAL')
        self.assertEqual(self.client.calls, [])
        self.bridge.tick()
        request = self.client.calls[0]
        self.assertEqual(vars(request), {'profile_name': 'MINIMAL', 'action': 'STATUS', 'target_nodes': []})
        self.client.pending[0].set_result(reply(state=2, message='running', active=['MINIMAL']))
        self.bridge.tick()
        self.assertEqual(pending.result(), (200, {
            'profile': 'MINIMAL', 'action': 'STATUS', 'outcome': 'response',
            'success': True, 'message': 'running', 'profile_state': 2,
            'active_nodes': ['MINIMAL'], 'failed_nodes': [],
        }))

    def test_manager_refusal_is_native_response(self):
        pending = self.bridge.submit('VISION')
        self.bridge.tick()
        self.client.pending[0].set_result(reply(False, 4, 'refused', ['MINIMAL'], ['VISION']))
        self.bridge.tick()
        code, result = pending.result()
        self.assertEqual(code, 200)
        self.assertFalse(result['success'])
        self.assertEqual(result['failed_nodes'], ['VISION'])
        self.assertEqual(result['profile_state'], 4)

    def test_invalid_profiles_are_never_sent(self):
        for profile in ('NAVIGATION', 'FULL', 'minimal', 'MINIMAL ', '', [], None, 2):
            self.assertEqual(self.bridge.submit(profile).result()[0], 400)
        self.bridge.tick()
        self.assertEqual(self.client.calls, [])

    def test_global_single_slot_no_backlog(self):
        pending = self.bridge.submit('MINIMAL')
        self.assertEqual(self.bridge.submit('VISION').result()[0], 409)
        self.bridge.tick()
        self.assertTrue(self.bridge.snapshot()['busy'])
        self.assertEqual(self.bridge.submit('VISION').result()[0], 409)
        self.bridge.tick()
        self.assertEqual(len(self.client.calls), 1)
        self.client.pending[0].set_result(reply())
        self.bridge.tick()
        self.assertFalse(self.bridge.snapshot()['busy'])
        self.assertTrue(pending.done())
        self.bridge.tick()
        self.assertEqual(len(self.client.calls), 1)

    def test_queued_timeout_never_dispatches_late(self):
        pending = self.bridge.submit('MINIMAL')
        self.clock.now += 3
        self.bridge.tick()
        self.assertEqual(pending.result()[0], 504)
        self.assertEqual(self.client.calls, [])

    def test_inflight_timeout_detaches_late_reply(self):
        old = self.bridge.submit('MINIMAL')
        self.bridge.tick()
        ros_old = self.client.pending[0]
        self.clock.now += 3
        self.bridge.tick()
        self.assertEqual(old.result()[0], 504)
        self.assertEqual(self.client.removed, [ros_old])
        new = self.bridge.submit('VISION')
        self.bridge.tick()
        ros_old.set_result(reply(state=2))
        self.bridge.tick()
        self.assertFalse(new.done())
        self.client.pending[1].set_result(reply())
        self.bridge.tick()
        self.assertEqual(new.result()[1]['profile'], 'VISION')
        self.assertEqual(new.result()[1]['profile_state'], 0)

    def test_transport_exception_is_not_a_native_refusal(self):
        pending = self.bridge.submit('MINIMAL')
        self.bridge.tick()
        self.client.pending[0].set_exception(RuntimeError('transport failure'))
        self.bridge.tick()
        self.assertEqual(pending.result()[0], 502)
        self.assertEqual(pending.result()[1]['outcome'], 'error')

    def test_shutdown_resolves_outstanding_request(self):
        pending = self.bridge.submit('MINIMAL')
        self.bridge.tick()
        self.bridge.close()
        self.assertEqual(pending.result()[0], 503)
        self.assertEqual(self.client.removed, self.client.pending)
        self.assertEqual(self.bridge.submit('MINIMAL').result()[0], 503)
        self.bridge.tick()
        self.assertEqual(len(self.client.calls), 1)


class ProfileStatusWebTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.clock = FakeClock()
        self.ros = FakeClient()
        self.bridge = ProfileStatusBridge(self.ros, SimpleNamespace, self.clock)
        static = Path(__file__).resolve().parents[1] / 'static'
        self.web = DashboardWeb(static, {'type': 'snapshot', 'read_only': True}, self.bridge)
        self.client = TestClient(TestServer(self.web.app))
        await self.client.start_server()
        self.origin = str(self.client.make_url('/')).rstrip('/')
        self.headers = {'Origin': self.origin}
        self.url = '/api/profiles/status'

    async def asyncTearDown(self):
        self.bridge.close()
        await self.client.close()

    async def wait_for_call(self):
        for _ in range(100):
            self.bridge.tick()
            if self.ros.calls:
                return
            await asyncio.sleep(.01)
        self.fail('No STATUS submitted')

    async def test_post_response_with_native_fields_and_ws_read_only(self):
        task = asyncio.create_task(self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers))
        await self.wait_for_call()
        self.ros.pending[0].set_result(reply())
        self.bridge.tick()
        response = await task
        self.assertEqual(response.status, 200)
        self.assertEqual(response.headers['Cache-Control'], 'no-store')
        self.assertTrue((await response.json())['success'])
        async with self.client.ws_connect('/ws') as ws:
            self.assertTrue((await ws.receive_json(timeout=3))['read_only'])
            await ws.send_json({'command': 'phase3a_probe'})
            while True:
                data = await ws.receive_json(timeout=3)
                if data['type'] == 'command_result':
                    self.assertEqual(data['status'], 'error')
                    break
        self.assertEqual(len(self.ros.calls), 1)

    async def test_origin_and_content_type_required(self):
        for headers in ({}, {'Origin': 'http://foreign.invalid'}):
            response = await self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=headers)
            self.assertEqual(response.status, 403)
        response = await self.client.post(self.url, data='profile=MINIMAL', headers=self.headers)
        self.assertEqual(response.status, 415)
        self.assertEqual(self.ros.calls, [])

    async def test_reject_mutations_and_invalid_shapes_before_ros(self):
        bodies = [
            {'profile': 'MINIMAL', 'action': 'START'},
            {'profile': 'MINIMAL', 'action': 'STOP'},
            {'profile': 'MINIMAL', 'action': 'RESTART'},
            {'profile': 'MINIMAL', 'target_nodes': []},
            {'profile': 'NAVIGATION'}, {'profile': 'FULL'}, {'profile': []},
            {'profile': 'minimal'}, {}, [], {'action': 'STATUS'},
        ]
        for body in bodies:
            response = await self.client.post(self.url, json=body, headers=self.headers)
            self.assertEqual(response.status, 400, body)
        response = await self.client.post(self.url, data='{"profile":"MINIMAL","profile":"VISION"}',
                                          headers={**self.headers, 'Content-Type': 'application/json'})
        self.assertEqual(response.status, 400)
        response = await self.client.post(self.url, json={'profile': 'x' * 2000}, headers=self.headers)
        self.assertEqual(response.status, 413)
        self.assertEqual((await self.client.get(self.url)).status, 405)
        self.assertEqual((await self.client.post('/api/profiles/start', json={'profile': 'MINIMAL'},
                                                headers=self.headers)).status, 404)
        self.bridge.tick()
        self.assertFalse(self.bridge.snapshot()['busy'])
        self.assertEqual(self.ros.calls, [])

    async def test_second_http_client_busy(self):
        task = asyncio.create_task(self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers))
        await self.wait_for_call()
        duplicate = await self.client.post(self.url, json={'profile': 'VISION'}, headers=self.headers)
        self.assertEqual(duplicate.status, 409)
        self.ros.pending[0].set_result(reply())
        self.bridge.tick()
        self.assertEqual((await task).status, 200)
        self.assertEqual(len(self.ros.calls), 1)

    async def test_http_timeout_without_ros_spin_does_not_release_slot(self):
        with patch('qbo_interface.web_server.HTTP_TIMEOUT_S', .05):
            response = await self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers)
            self.assertEqual(response.status, 504)
        self.assertTrue(self.bridge.snapshot()['busy'])
        duplicate = await self.client.post(self.url, json={'profile': 'VISION'}, headers=self.headers)
        self.assertEqual(duplicate.status, 409)
        self.clock.now += 4
        self.bridge.tick()
        self.assertFalse(self.bridge.snapshot()['busy'])
        self.assertEqual(self.ros.calls, [])

    async def test_service_lost_and_recovered_without_web_restart(self):
        self.ros.ready = False
        task = asyncio.create_task(self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers))
        for _ in range(100):
            self.bridge.tick()
            if task.done():
                break
            await asyncio.sleep(.01)
        self.assertEqual((await task).status, 503)
        self.assertEqual(self.ros.calls, [])
        self.ros.ready = True
        task = asyncio.create_task(self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers))
        await self.wait_for_call()
        self.ros.pending[0].set_result(reply())
        self.bridge.tick()
        self.assertEqual((await task).status, 200)

    async def test_real_threaded_bridge_http_future_delivery(self):
        stop = Event()
        worker_ids = []
        main_id = get_ident()

        def run():
            worker_ids.append(get_ident())
            while not stop.is_set():
                self.bridge.tick()
                for future in self.ros.pending:
                    if not future.done():
                        future.set_result(reply())
                self.bridge.tick()
                stop.wait(.01)

        thread = Thread(target=run)
        thread.start()
        try:
            response = await self.client.post(self.url, json={'profile': 'MINIMAL'}, headers=self.headers)
            self.assertEqual(response.status, 200)
            self.assertEqual((await response.json())['profile_state'], 0)
        finally:
            stop.set()
            await asyncio.to_thread(thread.join, 2)
        self.assertFalse(thread.is_alive())
        self.assertNotEqual(worker_ids, [main_id])
        self.assertEqual(len(self.ros.calls), 1)
