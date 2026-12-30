"""Mutation gating and real HTTPS session integration, no hardware."""
import asyncio
import ipaddress
from pathlib import Path
import ssl
import subprocess
import tempfile
from types import SimpleNamespace
import unittest

from aiohttp import CookieJar, TCPConnector
from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.command_marker import CommandMarker
from qbo_interface.profile_status import ProfileStatusBridge
from qbo_interface.maintenance import MaintenanceAuthorization
from qbo_interface.network import private_interface, password_hash
from qbo_interface.web_server import DashboardWeb, COOKIE
from test_phase3a_status import FakeClient, FakeClock, reply
from test_journal import make_db, sample, EXCHANGE, PRIVATE

STATIC = Path(__file__).resolve().parents[1] / 'static'


class TestCommands(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / 'pending.json'
        self.clock = FakeClock()
        self.client = FakeClient()
        self.marker = CommandMarker(self.path)
        self.reason = None
        self.auth = True
        self.bridge = ProfileStatusBridge(self.client, SimpleNamespace, self.clock,
                                          self.marker, lambda _: self.reason)

    def send(self, action, profile='MINIMAL'):
        return self.bridge.submit(profile, action, lambda: self.auth)

    def test_native_commands_single_slot_and_marker(self):
        for action, state in [('START', 2), ('RESTART', 2), ('STOP', 0)]:
            f = self.send(action)
            self.assertEqual(self.bridge.submit('VISION').result()[0], 409)
            self.bridge.tick()
            self.assertEqual(vars(self.client.calls[-1]),
                             {'profile_name': 'MINIMAL', 'action': action, 'target_nodes': []})
            self.assertTrue(self.path.exists())
            self.client.pending[-1].set_result(reply(state=state))
            self.bridge.tick()
            self.assertEqual(f.result()[0], 200)
            self.assertFalse(self.path.exists())
        self.assertEqual(len(self.client.calls), 3)

    def test_disabled_unknown_and_revoked(self):
        for profile in ('NAVIGATION', 'FULL'):
            self.assertEqual(self.send('START', profile).result()[0], 400)
        f = self.send('START')
        self.auth = False
        self.bridge.tick()
        self.assertEqual(f.result()[0], 401)
        self.assertEqual(self.client.calls, [])

    def test_guard_and_native_refusal(self):
        self.reason = 'SBE detected'
        f = self.send('STOP')
        self.bridge.tick()
        self.assertEqual(f.result()[0], 409)
        self.assertEqual(self.client.calls, [])
        self.reason = None
        f = self.send('STOP')
        self.bridge.tick()
        self.client.pending[-1].set_result(reply(False, 2, 'dependencies'))
        self.bridge.tick()
        self.assertEqual(f.result()[1]['message'], 'dependencies')
        self.assertFalse(f.result()[1]['success'])
        self.assertFalse(self.path.exists())

    def test_timeout_remains_locked_across_restart_and_explicit_reconcile(self):
        f = self.send('START')
        self.bridge.tick()
        self.clock.now += 25
        self.bridge.tick()
        self.assertEqual(f.result()[1]['outcome'], 'indeterminate')
        self.assertEqual(CommandMarker(self.path).data, {'profile': 'MINIMAL', 'action': 'START'})
        self.bridge = ProfileStatusBridge(self.client, SimpleNamespace, self.clock,
                                          CommandMarker(self.path), lambda _: self.reason)
        blocked = self.send('STOP')
        self.bridge.tick()
        self.assertEqual(blocked.result()[0], 409)
        r = self.send('RECONCILE')
        self.bridge.tick()
        self.assertEqual(r.result()[0], 409)
        status = self.bridge.submit('MINIMAL')
        self.bridge.tick()
        self.client.pending[-1].set_result(reply(state=2))
        self.bridge.tick()
        self.assertEqual(status.result()[0], 200)
        r = self.send('RECONCILE')
        self.bridge.tick()
        self.assertEqual(r.result()[1]['outcome'], 'reconciled')
        self.assertFalse(self.path.exists())
        self.assertEqual([x.action for x in self.client.calls], ['START','STATUS'])

    def test_reconcile_requires_recent_status(self):
        self.marker.mark('MINIMAL', 'STOP')
        self.bridge.submit('MINIMAL')
        self.bridge.tick()
        self.client.pending[-1].set_result(reply())
        self.bridge.tick()
        self.clock.now += 31
        rec = self.send('RECONCILE')
        self.bridge.tick()
        self.assertEqual(rec.result()[0], 409)

    def test_close_leaves_marker_and_queued_timeout_does_not_send(self):
        f = self.send('START')
        self.clock.now += 25
        self.bridge.tick()
        self.assertEqual(f.result()[0], 504)
        self.assertFalse(self.path.exists())
        f = self.send('START')
        self.bridge.tick()
        self.bridge.close()
        self.assertEqual(f.result()[1]['outcome'], 'indeterminate')
        self.assertTrue(self.path.exists())

    def test_private_interface_and_hash(self):
        for value in ('0.0.0.0/0','8.8.8.8/24','127.0.0.1/8','192.168.1.0/24','192.168.1.2/8'):
            with self.assertRaises(ValueError):
                private_interface(value)
        self.assertEqual(str(private_interface('192.168.1.2/24').ip), '192.168.1.2')
        self.assertEqual(password_hash('test password', b'0'*16), password_hash('test password', b'0'*16))
        self.assertNotEqual(password_hash('different password', b'0'*16), password_hash('test password', b'0'*16))


class TestHTTPS(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        d = Path(self.tmp.name)
        subprocess.run(['openssl','req','-x509','-newkey','rsa:2048','-nodes','-days','1',
                        '-subj','/CN=127.0.0.1','-addext','subjectAltName=IP:127.0.0.1',
                        '-keyout', str(d/'key.pem'), '-out', str(d/'cert.pem')],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        tls.load_cert_chain(d/'cert.pem', d/'key.pem')
        trust = ssl.create_default_context(cafile=str(d/'cert.pem'))
        # Loopback only for HTTPS fixture. Production LanConfig excludes it.
        network = SimpleNamespace(host='127.0.0.1',network=ipaddress.ip_network('127.0.0.0/8'))
        self.auth = MaintenanceAuthorization(password_verifier=lambda p: p == 'fixture_password')
        self.ros = FakeClient()
        self.bridge = ProfileStatusBridge(self.ros, SimpleNamespace,
                                          marker=CommandMarker(d/'pending.json'), guard=lambda _: None)
        self.dashboard = DashboardWeb(STATIC, {'type':'snapshot','read_only':True},
                                      self.bridge, self.auth, commands_enabled=True, network=network)
        self.server = TestServer(self.dashboard.app)
        await self.server.start_server(ssl=tls)
        self.client = TestClient(self.server, cookie_jar=CookieJar(unsafe=True),
                                 connector=TCPConnector(ssl=trust))
        await self.client.start_server()
        self.origin = str(self.client.make_url('/')).rstrip('/')

    async def asyncTearDown(self):
        await self.client.close()

    async def login(self):
        r = await self.client.post('/login', data={'password':'fixture_password'},
                                   headers={'Origin':self.origin}, allow_redirects=False)
        self.assertEqual(r.status, 303)
        cookie = r.cookies[COOKIE]
        self.assertTrue(cookie['secure'])
        self.assertTrue(cookie['httponly'])
        self.assertEqual(cookie['samesite'], 'Strict')
        return cookie.value

    async def test_native_login_form_origin_policy(self):
        page = await self.client.get('/login')
        self.assertEqual(page.status, 200)
        self.assertEqual(page.headers['Referrer-Policy'], 'same-origin')
        self.assertIn('method="post" action="/login"', await page.text())
        for origin in ('null', 'https://other.invalid'):
            response = await self.client.post('/login', data={'password': 'fixture_password'},
                                              headers={'Origin': origin}, allow_redirects=False)
            self.assertEqual(response.status, 403)
        token = await self.login()
        self.assertTrue(self.auth.authorized(token))

    async def test_password_gate_and_websocket_revocation(self):
        self.assertEqual((await self.client.get('/', allow_redirects=False)).status, 303)
        self.assertEqual((await self.client.get('/static/dashboard.js')).status, 401)
        self.assertEqual((await self.client.post('/api/profiles/command', json={},
                                                 headers={'Origin':self.origin})).status, 401)
        self.assertEqual((await self.client.post('/login', data={'password':'fixture_password'})).status, 403)
        token = await self.login()
        self.assertTrue(self.auth.authorized(token))
        r = await self.client.get('/api/maintenance/status')
        data = await r.json()
        self.assertTrue(data['authorized'])
        self.assertTrue(data['commands_enabled'])
        self.assertNotIn('token', data)
        self.assertEqual((await self.client.get('/')).status, 200)
        async with self.client.ws_connect('/ws', headers={'Origin':self.origin}) as ws:
            self.assertTrue((await ws.receive_json())['read_only'])
            res = await self.client.post('/api/maintenance/lock', json={}, headers={'Origin':self.origin})
            self.assertEqual(res.status, 200)
            self.assertFalse(self.auth.authorized(token))
            message = await ws.receive(timeout=4)
            self.assertIn(message.type.name, ('CLOSE','CLOSED','CLOSING'))
        self.assertEqual((await self.client.get('/static/dashboard.js')).status, 401)

    async def test_journal_authenticated_metadata_and_explicit_text(self):
        self.dashboard.journal_db = make_db(Path(self.tmp.name) / 'private' / 'dialogue.sqlite3')
        sample(self.dashboard.journal_db)
        url = '/api/journal/read'
        payload = {'exchange_id': EXCHANGE, 'show_text': True}
        h = {'Origin': self.origin}
        self.assertEqual((await self.client.post(url, json=payload, headers=h)).status, 401)
        token = await self.login()
        self.assertEqual((await self.client.post(url, json=payload)).status, 403)
        self.assertEqual((await self.client.post(url, json=payload, headers={'Origin': 'https://other.invalid'})).status, 403)
        for invalid in ({'recent': True, 'show_text': True}, {'exchange_id': '../secret', 'show_text': True},
                        {'exchange_id': EXCHANGE, 'show_text': 'true'}, {'path': '/tmp/test'}):
            self.assertEqual((await self.client.post(url, json=invalid, headers=h)).status, 400)
        for body in ({'recent': True}, {'exchange_id': EXCHANGE, 'show_text': False}):
            r = await self.client.post(url, json=body, headers=h)
            self.assertEqual(r.status, 200)
            self.assertEqual(r.headers['Cache-Control'], 'no-store')
            data = await r.json()
            self.assertTrue(all('text' not in e for e in data['events']))
        r = await self.client.post(url, json=payload, headers=h)
        self.assertEqual(r.status, 200)
        data = await r.json()
        self.assertEqual(data['events'][0]['text'], PRIVATE)
        self.assertNotIn('Different private conversation', str(data))
        async with self.client.ws_connect('/ws', headers=h) as ws:
            self.assertNotIn(PRIVATE, str(await ws.receive_json()))
        self.assertEqual(self.ros.calls, [])
        self.assertTrue(self.auth.lock(token))
        self.assertEqual((await self.client.post(url, json=payload, headers=h)).status, 401)

    async def test_journal_missing_memory_does_not_block_dashboard(self):
        await self.login()
        self.dashboard.journal_db = Path(self.tmp.name) / 'missing.sqlite3'
        r = await self.client.post('/api/journal/read', json={'recent': True}, headers={'Origin': self.origin})
        self.assertEqual(r.status, 503)
        self.assertFalse(self.dashboard.journal_db.exists())
        self.assertEqual((await self.client.get('/')).status, 200)

    async def test_command_http_confirm_and_native_reply(self):
        await self.login()
        h = {'Origin': self.origin}
        url = '/api/profiles/command'
        for payload in ({'profile':'NAVIGATION','action':'START','confirm':True},
                        {'profile':'MINIMAL','action':'START','confirm':False},
                        {'profile':'MINIMAL','action':'START','confirm':True,'target_nodes':[]}):
            self.assertEqual((await self.client.post(url, json=payload, headers=h)).status, 400)
        self.assertEqual((await self.client.post(url, json={'profile':'MINIMAL','action':'START','confirm':True})).status, 403)
        pending = asyncio.create_task(self.client.post(url, json={'profile':'MINIMAL','action':'START','confirm':True}, headers=h))
        for _ in range(100):
            self.bridge.tick()
            if self.ros.calls:
                break
            await asyncio.sleep(.01)
        self.assertEqual(self.ros.calls[0].action, 'START')
        self.assertEqual((await self.client.post(url, json={'profile':'MINIMAL','action':'STOP','confirm':True}, headers=h)).status, 409)
        self.ros.pending[0].set_result(reply(True,2,'native response', ['MINIMAL']))
        self.bridge.tick()
        res = await pending
        self.assertEqual(res.status, 200)
        self.assertEqual((await res.json())['message'], 'native response')
