"""aiohttp telemetry and authenticated technical control, independent of ROS imports."""

import asyncio
from contextlib import suppress
import json
import logging
import ipaddress
import time
from pathlib import Path

from aiohttp import web, WSMsgType, WSCloseCode

from .maintenance import MaintenanceAuthorization
from .profile_status import (HTTP_TIMEOUT_S, COMMAND_HTTP_TIMEOUT_S, MUTATIONS,
                             status_error, valid_profile)
from .network import SESSION_SECONDS
from .journal import DEFAULT_DB, JournalUnavailable, identifier, read_journal


LOG = logging.getLogger(__name__)
COOKIE = "__Host-qbo_session"


@web.middleware
async def local_only(request, handler):
    """Reject non-local Host headers and cross-origin WebSocket requests."""
    host = request.host
    if host.split(':', 1)[0].lower() not in ('127.0.0.1', 'localhost'):
        raise web.HTTPForbidden(text='Accès local uniquement.')
    origin = request.headers.get('Origin')
    if origin is not None and origin != f'http://{host}':
        raise web.HTTPForbidden(text='Origine non autorisée.')
    return await handler(request)


class DashboardWeb:
    """Owns the snapshots and sockets exclusively on the asyncio loop."""

    def __init__(self, static_dir: Path, initial_state: dict, profile_status=None,
                 maintenance=None, commands_enabled=False, network=None, journal_db=DEFAULT_DB):
        self.static_dir = Path(static_dir).resolve()
        self.profile_status = profile_status
        self.maintenance = maintenance if maintenance is not None else MaintenanceAuthorization()
        self.network = network
        self.commands_enabled = commands_enabled
        self.control = None
        self.last_snapshot = 0.0
        self.login_busy = False
        self.journal_db = journal_db
        self.journal_busy = False
        self.ws_tokens = {}
        self.latest = None
        self.set_snapshot(initial_state)
        self.clients = set()
        self.task = None
        self.app = web.Application(middlewares=[self.lan_only if network is not None else local_only], client_max_size=1024)
        self.app.router.add_get('/', self.index)
        self.app.router.add_get('/ws', self.websocket)
        self.app.router.add_post('/api/journal/read', self.journal_read)
        self.app.router.add_post('/api/profiles/status', self.status)
        self.app.router.add_get('/api/maintenance/status', self.maintenance_status, allow_head=False)
        if network is None:
            self.app.router.add_post('/api/maintenance/unlock', self.maintenance_unlock)
        else:
            self.app.router.add_get('/login', self.login_page)
            self.app.router.add_post('/login', self.login)
        self.app.router.add_post('/api/maintenance/lock', self.maintenance_lock)
        if commands_enabled:
            self.app.router.add_post('/api/profiles/command', self.command)
        self.app.router.add_static('/static', self.static_dir)
        self.app.on_startup.append(self.start)
        self.app.on_shutdown.append(self.shutdown)

    def set_snapshot(self, snapshot):
        """Keep exactly one serialized snapshot, never a backlog."""
        try:
            self.latest = json.dumps(snapshot, ensure_ascii=False, allow_nan=False)
            self.control = dict(snapshot.get("profile_control") or {})
            self.control["profiles"] = (snapshot.get("bringup") or {}).get("profiles", [])
            self.last_snapshot = time.monotonic()
        except (ValueError, TypeError):
            LOG.warning('Invalid snapshot skipped')

    def origin(self, request):
        return f'{request.scheme}://{request.host}'

    def session_token(self, request):
        return (request.cookies.get(COOKIE) if self.network is not None
                else self.bearer(request))

    @web.middleware
    async def lan_only(self, request, handler):
        # No proxy headers, no hostnames, no public IP/wildcard binding.
        try:
            peer = ipaddress.IPv4Address(request.remote)
        except (ValueError, TypeError):
            raise web.HTTPForbidden()
        if (not request.secure or peer not in self.network.network
                or request.host.split(':', 1)[0] != self.network.host):
            raise web.HTTPForbidden()
        origins = request.headers.getall('Origin', [])
        if origins and origins != [self.origin(request)]:
            raise web.HTTPForbidden()
        if request.path == '/ws' and origins != [self.origin(request)]:
            raise web.HTTPForbidden()
        if request.path != '/login' and not self.maintenance.authorized(self.session_token(request)):
            if request.path == '/' and request.method == 'GET':
                raise web.HTTPSeeOther('/login', headers={'Cache-Control': 'no-store'})
            raise web.HTTPUnauthorized(headers={'Cache-Control': 'no-store'})
        response = await handler(request)
        if not response.prepared:
            response.headers['Cache-Control'] = 'no-store'
            response.headers['X-Frame-Options'] = 'DENY'
            # Native HTML form POSTs can get Origin: null under no-referrer.
            # same-origin preserves the exact origin for /login while still
            # withholding the referrer on cross-origin requests.
            response.headers['Referrer-Policy'] = 'same-origin'
            response.headers['X-Content-Type-Options'] = 'nosniff'
        return response

    async def login_page(self, request):
        return self.login_html()

    @staticmethod
    def login_html(message='', status=200):
        # All message strings are fixed internal strings, not user input.
        html = """<!doctype html><html lang="fr"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1"><title>Qbo — Connexion</title>
<style>body{background:#0d1226;color:#e2e8f0;font:16px system-ui;display:grid;place-items:center;min-height:90vh}
main{width:min(360px,85vw);background:#1c293b;padding:28px;border-radius:12px;border:1px solid #34445b}
h1{color:#69a9fa}input,button{box-sizing:border-box;width:100%;padding:12px;margin:10px 0;border-radius:6px;border:1px solid #475569}
input{background:#334155;color:white}button{background:#2563b8;color:white;font-weight:bold}p{color:#b6c4d5}</style>
<main><h1>Qbo</h1><p>Connexion à l’interface du robot</p><form method="post" action="/login">
<label for="password">Mot de passe</label><input id="password" name="password" type="password" required
maxlength="128" autocomplete="current-password"><button>Se connecter</button></form><p role="status">""" + message + "</p></main></html>"
        return web.Response(text=html, content_type='text/html', status=status,
                            headers={'Cache-Control': 'no-store', 'X-Frame-Options': 'DENY'})

    async def login(self, request):
        if request.headers.getall('Origin', []) != [self.origin(request)]:
            raise web.HTTPForbidden()
        if request.content_type != 'application/x-www-form-urlencoded':
            raise web.HTTPUnsupportedMediaType()
        payload = await request.post()
        if set(payload) != {'password'} or len(payload.getall('password')) != 1:
            raise web.HTTPBadRequest()
        if self.login_busy:
            return self.login_html('Authentification occupée. Réessayer dans un instant.', 429)
        self.login_busy = True
        try:
            code, _, token = await asyncio.to_thread(self.maintenance.unlock, payload['password'])
        finally:
            self.login_busy = False
        if code != 200:
            return self.login_html('Mot de passe refusé ou délai de sécurité.', code)
        response = web.HTTPSeeOther('/', headers={'Cache-Control': 'no-store'})
        response.set_cookie(COOKIE, token, secure=True, httponly=True, samesite='Strict',
                            path='/', max_age=SESSION_SECONDS)
        raise response

    async def index(self, request):
        return web.FileResponse(self.static_dir / 'index.html')

    async def journal_read(self, request):
        """Read only, single worker; private text only for one explicit exchange."""
        # Keep persisted dialogue behind the existing authenticated HTTPS
        # session; standalone loopback HTTP still provides live metadata.
        token = self.session_token(request)
        if self.network is None or not self.maintenance.authorized(token):
            return self.maintenance_reply({'outcome': 'unauthorized'}, 401)
        payload = await self.maintenance_payload(request)
        if request.query or type(payload) is not dict:
            return self.maintenance_reply({'outcome': 'invalid'}, 400)
        exchange = payload.get('exchange_id')
        reveal = payload.get('show_text', False)
        if (set(payload) not in ({'recent'}, {'exchange_id', 'show_text'})
                or ('recent' in payload and payload['recent'] is not True)
                or ('exchange_id' in payload and (not identifier(exchange) or type(reveal) is not bool))):
            return self.maintenance_reply({'outcome': 'invalid'}, 400)
        if self.journal_busy:
            return self.maintenance_reply({'outcome': 'busy'}, 409)
        self.journal_busy = True
        # Keep the slot until the real worker ends, even on client disconnect.
        worker = asyncio.create_task(asyncio.to_thread(read_journal, self.journal_db, exchange, reveal))
        def release(task):
            self.journal_busy = False
            if not task.cancelled():
                task.exception()
        worker.add_done_callback(release)
        try:
            data = await asyncio.shield(worker)
        except JournalUnavailable:
            return self.maintenance_reply({'outcome': 'unavailable'}, 503)
        except Exception:
            return self.maintenance_reply({'outcome': 'unavailable'}, 503)
        if not self.maintenance.authorized(token):
            return self.maintenance_reply({'outcome': 'unauthorized'}, 401)
        return self.maintenance_reply({'outcome': 'ok', **data})

    async def status(self, request):
        """Read-only POST; no browser-supplied action or target_nodes."""
        def error(code, outcome, message, profile=None):
            _, result = status_error(code, outcome, message, profile)
            return web.json_response(result, status=code, headers={'Cache-Control': 'no-store'})

        if request.headers.getall('Origin', []) != [self.origin(request)]:
            return error(403, 'forbidden', 'Origine exacte requise.')
        if request.content_type != 'application/json':
            return error(415, 'invalid', 'JSON requis.')

        def unique_keys(pairs):
            obj = {}
            for key, value in pairs:
                if key in obj:
                    raise ValueError('Duplicate JSON key')
                obj[key] = value
            return obj

        try:
            payload = json.loads((await request.read()).decode('utf-8'), object_pairs_hook=unique_keys)
        except (ValueError, UnicodeError, RecursionError):
            return error(400, 'invalid', 'JSON invalide.')
        if (type(payload) is not dict or set(payload) != {'profile'}
                or not valid_profile(payload['profile'])):
            return error(400, 'invalid', 'Seul un profil autorisé est accepté.')
        profile = payload['profile']
        if self.profile_status is None:
            return error(503, 'unavailable', 'Client STATUS indisponible.', profile)
        # Keep the single ROS slot reserved even if an HTTP client disconnects.
        # The ROS-side deadline also applies to a job which has not been sent.
        future = self.profile_status.submit(profile)
        try:
            code, result = await asyncio.wait_for(
                asyncio.shield(asyncio.wrap_future(future)), timeout=HTTP_TIMEOUT_S)
        except asyncio.TimeoutError:
            return error(504, 'timeout', 'Délai HTTP STATUS dépassé.', profile)
        return web.json_response(result, status=code, headers={'Cache-Control': 'no-store'})

    @staticmethod
    def maintenance_reply(data, code=200):
        return web.json_response(data, status=code, headers={'Cache-Control': 'no-store'})

    @staticmethod
    def bearer(request):
        # Never accept a token in the URL, cookies or request body.
        headers = request.headers.getall('Authorization', [])
        if len(headers) != 1 or not headers[0].startswith('Bearer '):
            return None
        return headers[0][7:]

    async def maintenance_status(self, request):
        state = self.maintenance.status(self.session_token(request))
        if self.commands_enabled:
            state['commands_enabled'] = True
            state['network_mode'] = 'lan' if self.network else 'local'
            state['control'] = dict(self.control or {})
            if time.monotonic() - self.last_snapshot > 4:
                state['control'].update(allowed=False, reason='Snapshot ROS non actualisé.')
        return self.maintenance_reply(state)

    async def maintenance_payload(self, request):
        if request.headers.getall('Origin', []) != [self.origin(request)]:
            raise web.HTTPForbidden(text='Origine exacte requise.', headers={'Cache-Control': 'no-store'})
        if request.content_type != 'application/json':
            raise web.HTTPUnsupportedMediaType(headers={'Cache-Control': 'no-store'})

        def unique_keys(pairs):
            obj = {}
            for key, value in pairs:
                if key in obj:
                    raise ValueError('Duplicate JSON key')
                obj[key] = value
            return obj

        try:
            return json.loads((await request.read()).decode('utf-8'), object_pairs_hook=unique_keys)
        except (ValueError, UnicodeError, RecursionError):
            raise web.HTTPBadRequest(text='JSON invalide.', headers={'Cache-Control': 'no-store'})

    async def maintenance_unlock(self, request):
        payload = await self.maintenance_payload(request)
        if type(payload) is not dict or set(payload) != {'key'} or type(payload['key']) is not str:
            return self.maintenance_reply({'outcome': 'invalid'}, 400)
        code, outcome, token = self.maintenance.unlock(payload['key'])
        # The token is returned only to this successful HTTP request,
        # never in a snapshot, URL, log or cookie.
        data = {'outcome': outcome, **self.maintenance.status(token)}
        if token is not None:
            data['token'] = token
        return self.maintenance_reply(data, code)

    async def maintenance_lock(self, request):
        payload = await self.maintenance_payload(request)
        if type(payload) is not dict or payload:
            return self.maintenance_reply({'outcome': 'invalid'}, 400)
        if not self.maintenance.lock(self.session_token(request)):
            return self.maintenance_reply({'outcome': 'unauthorized'}, 401)
        response = self.maintenance_reply({'outcome': 'locked', **self.maintenance.status()})
        if self.network is not None:
            response.set_cookie(COOKIE, '', max_age=0, secure=True, httponly=True, samesite='Strict', path='/')
        return response

    async def command(self, request):
        payload = await self.maintenance_payload(request)
        token = self.session_token(request)
        if not self.maintenance.authorized(token):
            return self.maintenance_reply({'outcome': 'unauthorized', 'message': 'Maintenance verrouillée.'}, 401)
        if (type(payload) is not dict or set(payload) != {'profile', 'action', 'confirm'}
                or not valid_profile(payload['profile']) or type(payload['action']) is not str
                or payload['action'] not in MUTATIONS | {'RECONCILE'} or payload['confirm'] is not True):
            return self.maintenance_reply({'outcome': 'invalid', 'message': 'Commande ou confirmation invalide.'}, 400)
        profile, action = payload['profile'], payload['action']
        if self.profile_status is None:
            return self.maintenance_reply({'outcome': 'unavailable', 'message': 'Client ROS indisponible.'}, 503)
        future = self.profile_status.submit(profile, action, lambda: self.maintenance.authorized(token))
        try:
            code, result = await asyncio.wait_for(asyncio.shield(asyncio.wrap_future(future)),
                                                  timeout=COMMAND_HTTP_TIMEOUT_S)
        except asyncio.TimeoutError:
            code, result = status_error(504, 'indeterminate', 'Réponse non confirmée ; ne pas réessayer.', profile, action)
        return self.maintenance_reply(result, code)

    async def websocket(self, request):
        ws = web.WebSocketResponse(heartbeat=20.0, max_msg_size=4096)
        await ws.prepare(request)
        self.clients.add(ws)
        if self.network is not None:
            self.ws_tokens[ws] = self.session_token(request)
        try:
            if self.latest is not None:
                await self.send_snapshot(ws)
            async for msg in ws:
                if self.network is not None and not self.maintenance.authorized(self.ws_tokens.get(ws)):
                    await ws.close(code=WSCloseCode.POLICY_VIOLATION)
                    break
                if msg.type in (WSMsgType.TEXT, WSMsgType.BINARY):
                    # No dispatch, ROS publisher, service or shell action.
                    await asyncio.wait_for(ws.send_json({
                        'type': 'command_result',
                        'status': 'error',
                        'message': 'Interface en lecture seule.',
                    }), timeout=2.0)
                elif msg.type == WSMsgType.ERROR:
                    break
        except (ConnectionError, asyncio.TimeoutError):
            pass
        finally:
            self.clients.discard(ws)
            self.ws_tokens.pop(ws, None)
        return ws

    async def send_snapshot(self, ws):
        if self.network is not None and not self.maintenance.authorized(self.ws_tokens.get(ws)):
            self.clients.discard(ws)
            self.ws_tokens.pop(ws, None)
            with suppress(ConnectionError, RuntimeError, asyncio.TimeoutError):
                await asyncio.wait_for(ws.close(code=WSCloseCode.POLICY_VIOLATION), timeout=1)
            return
        try:
            await asyncio.wait_for(ws.send_str(self.latest), timeout=2.0)
        except (ConnectionError, RuntimeError, asyncio.TimeoutError):
            self.clients.discard(ws)
            with suppress(ConnectionError, RuntimeError, asyncio.TimeoutError):
                await asyncio.wait_for(ws.close(), timeout=1.0)

    async def broadcast(self):
        while True:
            await asyncio.sleep(1.0)
            if self.clients and self.latest is not None:
                await asyncio.gather(
                    *(self.send_snapshot(ws) for ws in tuple(self.clients))
                )

    async def start(self, app):
        self.task = asyncio.create_task(self.broadcast())

    async def shutdown(self, app):
        self.maintenance.clear()
        if self.task is not None:
            self.task.cancel()
            with suppress(asyncio.CancelledError):
                await self.task
            self.task = None

        async def close(ws):
            with suppress(ConnectionError, RuntimeError, asyncio.TimeoutError):
                await asyncio.wait_for(
                    ws.close(code=WSCloseCode.GOING_AWAY, message=b'Server shutdown'),
                    timeout=2.0,
                )

        await asyncio.gather(*(close(ws) for ws in tuple(self.clients)))
        self.clients.clear()
        self.ws_tokens.clear()
