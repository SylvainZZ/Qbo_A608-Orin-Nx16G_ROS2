"""HA session supervision independent of ROS. A transport is never reused."""
from __future__ import annotations

import asyncio
from dataclasses import dataclass
from datetime import datetime
import math

from .ha_client import HaClient
from .ha_websocket import HAError, DEFAULT_LIMITS, validate_connection_config


@dataclass(frozen=True)
class ConnectionStatus:
    state: str
    reason: str = ""

    @property
    def ready(self):
        return self.state == "READY"


def _timestamp(value):
    if not isinstance(value, str):
        raise HAError("SYNC_ORDER_UNKNOWN")
    try:
        dt = datetime.fromisoformat(value.replace("Z", "+00:00"))
        if dt.tzinfo is None:
            raise ValueError()
        return dt
    except (ValueError, OverflowError):
        raise HAError("SYNC_ORDER_UNKNOWN") from None


def _event_data(frame):
    event = frame.get("event")
    if not isinstance(event, dict) or event.get("event_type") != "state_changed":
        raise HAError("PROTOCOL_ERROR")
    data = event.get("data")
    if not isinstance(data, dict):
        raise HAError("PROTOCOL_ERROR")
    entity = data.get("entity_id")
    new = data.get("new_state")
    if not isinstance(entity, str) or not entity or "new_state" not in data:
        raise HAError("PROTOCOL_ERROR")
    if new is not None and (
        not isinstance(new, dict) or new.get("entity_id") != entity
        or not isinstance(new.get("state"), str) or not isinstance(new.get("attributes"), dict)
    ):
        raise HAError("PROTOCOL_ERROR")
    return entity, new, event


def _event_stamp(new, event):
    return _timestamp(new.get("last_updated") if new is not None else event.get("time_fired"))


def reconcile_snapshot(states, buffered):
    """Merge snapshot and buffered events with HA source timestamps.

    Return the snapshot plus per-entity watermarks (including removals).
    Keep no measurement cache here; B4 will qualify the read policy.
    """
    latest = {state["entity_id"]: state for state in states}
    watermarks = {entity: _timestamp(state.get("last_updated"))
                  for entity, state in latest.items()}
    for frame in buffered:
        entity, new, event = _event_data(frame)
        event_time = _event_stamp(new, event)
        current_time = watermarks.get(entity)
        if current_time is not None:
            if event_time < current_time:
                continue
            if event_time == current_time:
                # A duplicate update is fine; conflicting equal timestamps
                # cannot establish which state is authoritative.
                current = latest.get(entity)
                if new is None and current is None:
                    continue
                if current is not None and new is not None and (
                    current["state"] == new["state"] and current["attributes"] == new["attributes"]
                ):
                    continue
                raise HAError("SYNC_ORDER_UNKNOWN")
        watermarks[entity] = event_time
        if new is None:
            latest.pop(entity, None)
        else:
            latest[entity] = new
    return list(latest.values()), watermarks


class ConnectionSupervisor:
    """One loop owns session, readiness, synchronization and reads."""

    def __init__(
        self, url, token, *, on_status, on_snapshot, on_event,
        reconnect_delay_s=5.0, snapshot_period_s=0.0, retry_max_s=60.0,
        limits=DEFAULT_LIMITS, max_buffered_events=4096,
    ):
        validate_connection_config(url, token)
        if (not math.isfinite(reconnect_delay_s) or reconnect_delay_s <= 0
                or not math.isfinite(retry_max_s) or retry_max_s <= 0
                or not math.isfinite(snapshot_period_s)
                or max_buffered_events < 1):
            raise HAError("CONFIG_ERROR")
        self._url, self._token, self._limits = url, token, limits
        self._on_status, self._on_snapshot, self._on_event = on_status, on_snapshot, on_event
        self._base_delay = reconnect_delay_s
        self._max_delay = max(retry_max_s, reconnect_delay_s)
        self._period = max(0.0, snapshot_period_s)
        self._max_buffer = max_buffered_events
        self._client = None
        self._buffer = None
        self._watermarks = {}
        self.status = ConnectionStatus("DISCONNECTED")
        self.generation = 0

    def _set(self, state, reason=""):
        self.status = ConnectionStatus(state, reason)
        self._on_status(self.status)

    def _receive(self, frame):
        entity, new, event = _event_data(frame)
        if self._buffer is not None:
            if len(self._buffer) >= self._max_buffer:
                raise HAError("SYNC_BUFFER_OVERFLOW")
            self._buffer.append(frame)
        elif self.status.ready:
            event_time = _event_stamp(new, event)
            previous = self._watermarks.get(entity)
            if previous is not None and event_time <= previous:
                return
            self._watermarks[entity] = event_time
            self._on_event(frame)

    async def _synchronize(self, client, *, initial):
        self._buffer = []
        self._set("SYNCHRONIZING", "INITIAL" if initial else "PERIODIC")
        try:
            if initial:
                await client.subscribe_state_changes(self._receive)
            states = await client.get_states()
            if not client.is_connected:
                raise HAError("DISCONNECTED")
            merged, watermarks = reconcile_snapshot(states, self._buffer)
            # No await between merging, publication and readiness: the reader
            # cannot interleave another event with the end of synchronization.
            self._on_snapshot(merged)
            self._watermarks = watermarks
            self._buffer = None
            self._set("READY")
        finally:
            self._buffer = None

    def _ready_client(self):
        if not self.status.ready or self._client is None or not self._client.is_connected:
            raise HAError("NOT_READY")
        return self._client

    async def get_states(self):
        client = self._ready_client()
        states = await client.get_states()
        if client is not self._ready_client():
            raise HAError("SESSION_CHANGED")
        return states

    async def get_state(self, entity_id):
        return next((state for state in await self.get_states() if state["entity_id"] == entity_id), None)

    async def run(self):
        """Own one connection at a time; stop permanently on auth rejection."""
        delay = self._base_delay
        self._set("DISCONNECTED")
        try:
            while True:
                client = HaClient(self._url, self._token, self._limits)
                self._client = client
                self.generation += 1
                authenticated = False
                try:
                    self._set("CONNECTING")
                    await client.connect(lambda: self._set("AUTHENTICATING"))
                    authenticated = True
                    await self._synchronize(client, initial=True)
                    delay = self._base_delay
                    while True:
                        if self._period <= 0:
                            reason = await client.wait_closed()
                            raise HAError(reason)
                        try:
                            reason = await asyncio.wait_for(client.wait_closed(), timeout=self._period)
                            raise HAError(reason)
                        except asyncio.TimeoutError:
                            await self._synchronize(client, initial=False)
                except asyncio.CancelledError:
                    raise
                except HAError as exc:
                    if exc.code == "AUTH_REJECTED":
                        self._set("AUTH_ERROR", exc.code)
                    else:
                        state = "DEGRADED" if authenticated and not self.status.ready else "DISCONNECTED"
                        self._set(state, exc.code)
                except Exception:
                    # No exception text or raw HA frame crosses the boundary.
                    self._set("DEGRADED" if authenticated else "DISCONNECTED", "INTERNAL_ERROR")
                finally:
                    self._buffer = None
                    self._watermarks = {}
                    self._client = None
                    await client.disconnect()
                if self.status.state == "AUTH_ERROR":
                    # Operator must correct the private credentials and restart.
                    # No retry storm against a rejected token.
                    await asyncio.Future()
                await asyncio.sleep(delay)
                delay = min(self._max_delay, delay * 2)
        finally:
            self._client = None
            self._buffer = None
            self._watermarks = {}
            self._set("DISCONNECTED", "STOPPED")
