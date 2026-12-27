"""Small, read-only aiohttp transport, independent of ROS imports."""

import asyncio
from contextlib import suppress
import json
import logging
from pathlib import Path

from aiohttp import web, WSMsgType, WSCloseCode

from .profile_status import HTTP_TIMEOUT_S, status_error, valid_profile


LOG = logging.getLogger(__name__)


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

    def __init__(self, static_dir: Path, initial_state: dict, profile_status=None):
        self.static_dir = Path(static_dir).resolve()
        self.profile_status = profile_status
        self.latest = None
        self.set_snapshot(initial_state)
        self.clients = set()
        self.task = None
        self.app = web.Application(middlewares=[local_only], client_max_size=1024)
        self.app.router.add_get('/', self.index)
        self.app.router.add_get('/ws', self.websocket)
        self.app.router.add_post('/api/profiles/status', self.status)
        self.app.router.add_static('/static', self.static_dir)
        self.app.on_startup.append(self.start)
        self.app.on_shutdown.append(self.shutdown)

    def set_snapshot(self, snapshot):
        """Keep exactly one serialized snapshot, never a backlog."""
        try:
            self.latest = json.dumps(snapshot, ensure_ascii=False, allow_nan=False)
        except (ValueError, TypeError):
            LOG.warning('Invalid snapshot skipped')

    async def index(self, request):
        return web.FileResponse(self.static_dir / 'index.html')

    async def status(self, request):
        """Read-only POST; no browser-supplied action or target_nodes."""
        def error(code, outcome, message, profile=None):
            _, result = status_error(code, outcome, message, profile)
            return web.json_response(result, status=code, headers={'Cache-Control': 'no-store'})

        if request.headers.get('Origin') != f'http://{request.host}':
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

    async def websocket(self, request):
        ws = web.WebSocketResponse(heartbeat=20.0, max_msg_size=4096)
        await ws.prepare(request)
        self.clients.add(ws)
        try:
            if self.latest is not None:
                await self.send_snapshot(ws)
            async for msg in ws:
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
        return ws

    async def send_snapshot(self, ws):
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
