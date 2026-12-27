"""Authorization tests, no ROS or hardware."""
import os
from pathlib import Path
import tempfile
import unittest

from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.maintenance import (
    MaintenanceAuthorization, key_digest, read_key_digest, LEASE_SECONDS,
)
from qbo_interface.web_server import DashboardWeb

KEY = 'b' * 64
OTHER = 'c' * 64
STATIC = Path(__file__).resolve().parents[1] / 'static'


class Clock:
    def __init__(self):
        self.now = 10.0

    def __call__(self):
        return self.now


class TestMaintenance(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.auth = MaintenanceAuthorization(key_digest(KEY), self.clock)

    def test_strict_key(self):
        for value in (None, '', 'B' * 64, 'x' * 64, KEY + '\n', 42, [KEY]):
            self.assertIsNone(key_digest(value))
        self.assertEqual(len(key_digest(KEY)), 32)

    def test_file_missing_and_mode(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'key'
            self.assertIsNone(read_key_digest(path))
            path.write_text(KEY + '\n')
            path.chmod(0o644)
            self.assertIsNone(read_key_digest(path))
            path.chmod(0o600)
            self.assertEqual(read_key_digest(path), key_digest(KEY))

    def test_file_invalid_and_symlink(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'key'
            path.write_text(KEY + '\n')
            path.chmod(0o600)
            link = Path(d) / 'link'
            link.symlink_to(path)
            self.assertIsNone(read_key_digest(link))
            for value in ('wrong', KEY + ' ', KEY + '\n\n', 'x' * 2048):
                path.write_text(value)
                self.assertIsNone(read_key_digest(path))
            path.unlink()
            os.mkfifo(path, 0o600)
            self.assertIsNone(read_key_digest(path))

    def test_fail_closed(self):
        auth = MaintenanceAuthorization()
        self.assertEqual(auth.unlock(KEY), (503, 'unconfigured', None))
        self.assertFalse(auth.status()['configured'])

    def test_hard_expiration_no_renewal(self):
        code, _, token = self.auth.unlock(KEY)
        self.assertEqual(code, 200)
        for t in (10, 11, 90, 309.9):
            self.clock.now = t
            self.assertTrue(self.auth.authorized(token))
        self.clock.now = 10 + LEASE_SECONDS
        self.assertFalse(self.auth.authorized(token))
        self.assertFalse(self.auth.status()['lease_active'])

    def test_rate_limit_and_rotation(self):
        self.assertEqual(self.auth.unlock(OTHER)[0], 401)
        self.assertEqual(self.auth.unlock(KEY)[0], 429)
        self.clock.now += 2
        code, _, first = self.auth.unlock(KEY)
        self.assertEqual(code, 200)
        _, _, second = self.auth.unlock(KEY)
        self.assertNotEqual(first, second)
        self.assertFalse(self.auth.authorized(first))
        self.assertTrue(self.auth.authorized(second))
        self.assertFalse(self.auth.lock(first))
        self.assertTrue(self.auth.lock(second))
        self.assertFalse(self.auth.authorized(second))

    def test_status_not_bearer_disclosure(self):
        _, _, token = self.auth.unlock(KEY)
        for state in (self.auth.status(), self.auth.status(token)):
            self.assertNotIn('token', state)
            self.assertFalse(state['commands_enabled'])
        self.assertFalse(self.auth.status()['authorized'])
        self.assertTrue(self.auth.status()['lease_active'])
        self.assertEqual(self.auth.status(token)['expires_in_s'], 300)


class TestMaintenanceHTTP(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.clock = Clock()
        self.auth = MaintenanceAuthorization(key_digest(KEY), self.clock)
        self.dashboard = DashboardWeb(STATIC, {'type': 'snapshot', 'read_only': True},
                                      maintenance=self.auth)
        self.client = TestClient(TestServer(self.dashboard.app))
        await self.client.start_server()
        self.origin = str(self.client.make_url('/')).rstrip('/')

    async def asyncTearDown(self):
        await self.client.close()

    async def post(self, path, payload, token=None, origin=True):
        headers = {'Origin': self.origin} if origin else {}
        if token is not None:
            headers['Authorization'] = 'Bearer ' + token
        return await self.client.post('/api/maintenance/' + path, json=payload, headers=headers)

    async def get_state(self, token=None):
        headers = {'Authorization': 'Bearer ' + token} if token is not None else {}
        res = await self.client.get('/api/maintenance/status', headers=headers)
        self.assertEqual(res.status, 200)
        self.assertEqual(res.headers['Cache-Control'], 'no-store')
        return await res.json()

    async def unlock(self):
        r = await self.post('unlock', {'key': KEY})
        self.assertEqual(r.status, 200)
        self.assertEqual(r.headers['Cache-Control'], 'no-store')
        self.assertNotIn('Set-Cookie', r.headers)
        return (await r.json())['token']

    async def test_locked_default_and_no_secrets(self):
        state = await self.get_state()
        self.assertEqual(state, {'configured': True, 'lease_active': False,
                                 'authorized': False, 'expires_in_s': None,
                                 'commands_enabled': False})
        self.assertEqual((await self.post('lock', {})).status, 401)

    async def test_origin_and_host(self):
        self.assertEqual((await self.post('unlock', {'key': KEY}, origin=False)).status, 403)
        for headers in ({'Origin': 'http://example.test'},
                        {'Origin': self.origin, 'Host': 'example.test'}):
            r = await self.client.post('/api/maintenance/unlock', json={'key': KEY}, headers=headers)
            self.assertEqual(r.status, 403)
        self.assertFalse((await self.get_state())['lease_active'])

    async def test_invalid_payloads_and_size(self):
        for payload in ({}, {'key': KEY, 'action': 'START'}, [], {'key': 1}):
            self.assertEqual((await self.post('unlock', payload)).status, 400)
        for raw in ('{"key":"x","key":"y"}', '{'):
            r = await self.client.post('/api/maintenance/unlock', data=raw,
                                       headers={'Origin': self.origin, 'Content-Type': 'application/json'})
            self.assertEqual(r.status, 400)
        self.assertEqual((await self.post('unlock', {'key': 'x' * 1500})).status, 413)
        self.assertEqual((await self.client.post('/api/maintenance/unlock', data=KEY,
                                                headers={'Origin': self.origin})).status, 415)

    async def test_wrong_key_and_cooldown(self):
        self.assertEqual((await self.post('unlock', {'key': OTHER})).status, 401)
        self.assertEqual((await self.post('unlock', {'key': KEY})).status, 429)
        self.clock.now += 2
        await self.unlock()

    async def test_rotation_and_expiry(self):
        first = await self.unlock()
        self.assertTrue((await self.get_state(first))['authorized'])
        second = await self.unlock()
        self.assertFalse((await self.get_state(first))['authorized'])
        self.assertTrue((await self.get_state(second))['authorized'])
        self.assertEqual((await self.post('lock', {}, first)).status, 401)
        self.clock.now += LEASE_SECONDS
        self.assertFalse((await self.get_state(second))['authorized'])
        self.assertFalse((await self.get_state())['lease_active'])

    async def test_revocation_and_token_transport(self):
        token = await self.unlock()
        self.assertEqual((await self.get_state(token))['expires_in_s'], 300)
        r = await self.client.get('/api/maintenance/status', params={'token': token})
        self.assertFalse((await r.json())['authorized'])
        r = await self.client.get('/api/maintenance/status', headers={'Cookie': 'token=' + token})
        self.assertFalse((await r.json())['authorized'])
        self.assertEqual((await self.post('lock', {}, token, origin=False)).status, 403)
        self.assertEqual((await self.post('lock', {'token': token})).status, 400)
        self.assertEqual((await self.post('lock', {}, token)).status, 200)
        self.assertFalse((await self.get_state(token))['authorized'])

    async def test_authorized_still_no_command_route_or_ws_dispatch(self):
        token = await self.unlock()
        headers = {'Origin': self.origin, 'Authorization': 'Bearer ' + token}
        r = await self.client.post('/api/profiles/command',
                                   json={'profile': 'MINIMAL', 'action': 'START'}, headers=headers)
        self.assertEqual(r.status, 404)
        r = await self.client.post('/api/profiles/status',
                                   json={'profile': 'MINIMAL', 'action': 'START'}, headers=headers)
        self.assertEqual(r.status, 400)
        async with self.client.ws_connect('/ws', headers=headers) as ws:
            data = await ws.receive_json()
            self.assertTrue(data['read_only'])
            self.assertNotIn(token, str(data))
            await ws.send_json({'action': 'START', 'profile': 'MINIMAL'})
            self.assertEqual((await ws.receive_json())['status'], 'error')

    async def test_shutdown_revokes(self):
        token = await self.unlock()
        await self.dashboard.shutdown(self.dashboard.app)
        self.assertFalse(self.auth.authorized(token))
