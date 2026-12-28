"""Single HA session, built on the bounded transport. No automatic replay."""
from __future__ import annotations

from contextlib import asynccontextmanager

from .ha_websocket import HAError, HAWebSocket, DEFAULT_LIMITS


class HaClient:
    def __init__(self, ws_url, token, limits=DEFAULT_LIMITS):
        self._ws = HAWebSocket(ws_url, token, limits)

    async def connect(self, on_authenticating=None):
        """Return True on success; raise a stable HAError on failure."""
        try:
            await self._ws.connect()
            if on_authenticating is not None:
                on_authenticating()
            await self._ws.authenticate()
        except BaseException:
            await self._ws.disconnect()
            raise
        return True

    async def disconnect(self):
        await self._ws.disconnect()

    @property
    def is_connected(self):
        return self._ws.is_connected

    @property
    def ws(self):
        return self._ws

    async def wait_closed(self):
        return await self._ws.wait_closed()

    async def get_states(self):
        return await self._ws.get_states()

    async def get_state(self, entity_id):
        return await self._ws.get_state(entity_id)

    async def get_entities(self):
        return await self._ws.get_entities()

    async def get_areas(self):
        return await self._ws.get_areas()

    async def get_floors(self):
        return await self._ws.get_floors()

    async def call_service(self, domain, service, entity_id=None, service_data=None):
        raise HAError("READ_ONLY")

    async def subscribe_state_changes(self, callback):
        self._ws.add_event_listener(callback)
        try:
            await self._ws.subscribe_events("state_changed")
        except BaseException:
            self._ws.remove_event_listener(callback)
            raise

    @staticmethod
    async def ping(ws_url, token):
        try:
            async with session(ws_url, token):
                return True
        except HAError:
            return False


@asynccontextmanager
async def session(ws_url, token):
    client = HaClient(ws_url, token)
    await client.connect()
    try:
        yield client
    finally:
        await client.disconnect()
