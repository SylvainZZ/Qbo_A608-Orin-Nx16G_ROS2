"""Bounded Home Assistant WebSocket transport; one reader, no request replay."""
from __future__ import annotations

import asyncio
from dataclasses import dataclass
import inspect
import json
import logging
import math
from urllib.parse import urlsplit

import websockets


class HAError(Exception):
    """Stable public error code; never contains URL, token or server payload."""

    def __init__(self, code: str):
        super().__init__(code)
        self.code = code


@dataclass(frozen=True)
class TransportLimits:
    open_s: float = 5.0
    auth_s: float = 5.0
    request_s: float = 8.0
    close_s: float = 2.0
    ping_interval_s: float = 15.0
    ping_timeout_s: float = 10.0
    max_pending: int = 64
    max_frame_bytes: int = 16 * 1024 * 1024

    def __post_init__(self):
        for value in (self.open_s, self.auth_s, self.request_s, self.close_s,
                      self.ping_interval_s, self.ping_timeout_s):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid transport deadline")
        if self.max_pending < 1 or self.max_frame_bytes < 1:
            raise ValueError("Invalid transport limit")


DEFAULT_LIMITS = TransportLimits()
_READ_TYPES = frozenset({
    "get_states", "config/entity_registry/list", "config/area_registry/list",
    "config/floor_registry/list", "subscribe_events",
})

# websockets DEBUG normally contains wire frames (including auth). Disable
# this dedicated library logger even if the application runs in debug mode.
_WIRE_LOGGER = logging.getLogger("qbo_home_assistant.websocket_wire")
_WIRE_LOGGER.disabled = True


def validate_connection_config(url: str, token: str):
    try:
        parts = urlsplit(url)
        valid = (
            parts.scheme in ("ws", "wss") and bool(parts.hostname)
            and parts.username is None and parts.password is None
            and not parts.fragment and parts.port != 0
            and isinstance(token, str) and bool(token.strip())
        )
    except (ValueError, TypeError):
        valid = False
    if not valid:
        raise HAError("CONFIG_ERROR")


def _unique_pairs(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError("duplicate key")
        obj[key] = value
    return obj


def _bad_constant(_):
    raise ValueError("nonfinite JSON constant")


def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("nonfinite JSON value")
    return number


def _frame(raw):
    try:
        msg = json.loads(raw, object_pairs_hook=_unique_pairs, parse_constant=_bad_constant,
                         parse_float=_finite_float)
    except (ValueError, TypeError, RecursionError):
        raise HAError("PROTOCOL_ERROR") from None
    if not isinstance(msg, dict) or not isinstance(msg.get("type"), str):
        raise HAError("PROTOCOL_ERROR")
    return msg


class HAWebSocket:
    """Single-use transport. A reconnect always creates a new instance."""

    def __init__(self, url: str, token: str, limits: TransportLimits = DEFAULT_LIMITS):
        validate_connection_config(url, token)
        self.url = url
        self.token = token
        self.limits = limits
        self._ws = None
        self._used = False
        self._msg_id = 0
        self._pending = {}
        self._event_ids = set()
        self._event_listeners = []
        self._recv_task = None
        self._authenticated = False
        self._closing = False
        self.close_reason = "DISCONNECTED"

    @property
    def is_connected(self):
        return (
            self._authenticated and not self._closing and self._ws is not None
            and self._recv_task is not None and not self._recv_task.done()
        )

    @property
    def pending_count(self):
        return len(self._pending)

    async def connect(self) -> bool:
        if self._used:
            raise HAError("TRANSPORT_ALREADY_USED")
        self._used = True
        try:
            self._ws = await asyncio.wait_for(
                websockets.connect(
                    self.url,
                    open_timeout=self.limits.open_s,
                    close_timeout=self.limits.close_s,
                    ping_interval=self.limits.ping_interval_s,
                    ping_timeout=self.limits.ping_timeout_s,
                    max_size=self.limits.max_frame_bytes,
                    logger=_WIRE_LOGGER,
                ),
                timeout=self.limits.open_s,
            )
        except asyncio.TimeoutError:
            raise HAError("CONNECT_TIMEOUT") from None
        except Exception:
            raise HAError("CONNECT_FAILED") from None
        return True

    async def authenticate(self):
        if self._ws is None or self._closing or self._recv_task is not None:
            raise HAError("NOT_CONNECTED")

        async def handshake():
            first = _frame(await self._ws.recv())
            if first["type"] != "auth_required":
                raise HAError("PROTOCOL_ERROR")
            await self._ws.send(json.dumps({"type": "auth", "access_token": self.token}))
            result = _frame(await self._ws.recv())
            if result["type"] == "auth_invalid":
                raise HAError("AUTH_REJECTED")
            if result["type"] != "auth_ok":
                raise HAError("PROTOCOL_ERROR")
            return result

        try:
            result = await asyncio.wait_for(handshake(), timeout=self.limits.auth_s)
        except asyncio.TimeoutError:
            await self.disconnect()
            raise HAError("AUTH_TIMEOUT") from None
        except HAError:
            await self.disconnect()
            raise
        except asyncio.CancelledError:
            await self.disconnect()
            raise
        except Exception:
            await self.disconnect()
            raise HAError("AUTH_CONNECTION_LOST") from None
        self._authenticated = True
        self._recv_task = asyncio.create_task(self._recv_loop(), name="ha-recv")
        return result

    def _fail_pending(self, code):
        for future in self._pending.values():
            if not future.done():
                future.set_exception(HAError(code))
        self._pending.clear()

    async def disconnect(self):
        self._closing = True
        self._authenticated = False
        task, self._recv_task = self._recv_task, None
        try:
            if task is not None:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
        finally:
            self._fail_pending("DISCONNECTED")
            self._event_ids.clear()
            self._event_listeners.clear()
            ws, self._ws = self._ws, None
            if ws is not None:
                try:
                    await asyncio.wait_for(ws.close(), timeout=self.limits.close_s)
                except Exception:
                    transport = getattr(ws, "transport", None)
                    if transport is not None:
                        transport.abort()
                except asyncio.CancelledError:
                    transport = getattr(ws, "transport", None)
                    if transport is not None:
                        transport.abort()
                    raise

    async def wait_closed(self):
        if self._recv_task is not None:
            # A periodic snapshot deadline must not cancel the sole reader.
            await asyncio.shield(self._recv_task)
        return self.close_reason

    async def _recv_loop(self):
        reason = "DISCONNECTED"
        try:
            async for raw in self._ws:
                msg = _frame(raw)
                msg_id = msg.get("id")
                if msg["type"] == "event":
                    if type(msg_id) is int and msg_id in self._event_ids:
                        # Callbacks are serialized and bounded. They must not
                        # themselves request HA data from this sole reader.
                        for callback in tuple(self._event_listeners):
                            result = callback(msg)
                            if inspect.isawaitable(result):
                                await asyncio.wait_for(result, timeout=self.limits.request_s)
                elif type(msg_id) is int and msg_id in self._pending:
                    future = self._pending.pop(msg_id)
                    if not future.done():
                        future.set_result(msg)
                # Unknown or late IDs are ignored, never applied to a new request.
        except asyncio.CancelledError:
            raise
        except HAError as exc:
            reason = exc.code
        except Exception:
            reason = "RECEIVE_FAILED"
        finally:
            self._authenticated = False
            self.close_reason = reason
            self._fail_pending(reason)

    async def _request(self, payload, *, subscription=False):
        # Defense in depth: no future caller may accidentally forward an
        # arbitrary HA command through this internal request helper in B2.
        if payload.get("type") not in _READ_TYPES:
            raise HAError("READ_ONLY")
        if not self.is_connected:
            raise HAError("NOT_CONNECTED")
        if len(self._pending) >= self.limits.max_pending:
            raise HAError("BUSY")
        self._msg_id += 1
        msg_id = self._msg_id
        message = {**payload, "id": msg_id}
        future = asyncio.get_running_loop().create_future()
        self._pending[msg_id] = future
        if subscription:
            self._event_ids.add(msg_id)
        succeeded = False
        sent = False

        async def exchange():
            nonlocal sent
            await self._ws.send(json.dumps(message, allow_nan=False))
            sent = True
            return await future

        def abort_incomplete_send():
            if not sent and self._ws is not None:
                self._authenticated = False
                transport = getattr(self._ws, "transport", None)
                if transport is not None:
                    transport.abort()

        try:
            response = await asyncio.wait_for(exchange(), timeout=self.limits.request_s)
            if response.get("type") != "result":
                raise HAError("PROTOCOL_ERROR")
            if response.get("success") is False:
                raise HAError("REQUEST_REJECTED")
            if response.get("success") is not True:
                raise HAError("PROTOCOL_ERROR")
            succeeded = True
            return response
        except asyncio.TimeoutError:
            abort_incomplete_send()
            raise HAError("REQUEST_TIMEOUT") from None
        except HAError:
            raise
        except asyncio.CancelledError:
            abort_incomplete_send()
            raise
        except Exception:
            abort_incomplete_send()
            raise HAError("REQUEST_FAILED") from None
        finally:
            self._pending.pop(msg_id, None)
            if subscription and not succeeded:
                self._event_ids.discard(msg_id)
            if not future.done():
                future.cancel()
            elif not future.cancelled():
                # Consume exceptions even if send failed before the wait.
                future.exception()

    async def _get_list(self, kind):
        resp = await self._request({"type": kind})
        result = resp.get("result")
        if not isinstance(result, list) or not all(isinstance(item, dict) for item in result):
            raise HAError("PROTOCOL_ERROR")
        return result

    async def get_states(self):
        states = await self._get_list("get_states")
        seen = set()
        for state in states:
            entity = state.get("entity_id")
            if (not isinstance(entity, str) or not entity or entity in seen
                    or not isinstance(state.get("state"), str)
                    or not isinstance(state.get("attributes"), dict)):
                raise HAError("PROTOCOL_ERROR")
            seen.add(entity)
        return states

    async def get_state(self, entity_id):
        return next((state for state in await self.get_states() if state["entity_id"] == entity_id), None)

    async def get_entities(self):
        return await self._get_list("config/entity_registry/list")

    async def get_areas(self):
        return await self._get_list("config/area_registry/list")

    async def get_floors(self):
        return await self._get_list("config/floor_registry/list")

    async def call_service(self, domain, service, service_data=None, target=None):
        # Defense in depth: B1 write interlock also applies to the low-level API.
        raise HAError("READ_ONLY")

    async def subscribe_events(self, event_type=None):
        payload = {"type": "subscribe_events"}
        if event_type:
            payload["event_type"] = event_type
        return await self._request(payload, subscription=True)

    def add_event_listener(self, callback):
        if callback not in self._event_listeners:
            self._event_listeners.append(callback)

    def remove_event_listener(self, callback):
        if callback in self._event_listeners:
            self._event_listeners.remove(callback)

    async def __aenter__(self):
        await self.connect()
        try:
            await self.authenticate()
        except BaseException:
            await self.disconnect()
            raise
        return self

    async def __aexit__(self, *_):
        await self.disconnect()
