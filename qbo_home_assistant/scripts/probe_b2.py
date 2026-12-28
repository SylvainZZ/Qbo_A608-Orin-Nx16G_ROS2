#!/usr/bin/env python3
"""B2 offline probe: actual WebSocket server/client on localhost, no HA or ROS."""
from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import AsyncMock, Mock

import websockets

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from qbo_home_assistant.ha_client import HaClient
from qbo_home_assistant.ha_runtime import AsyncRuntime
from qbo_home_assistant.ha_session import ConnectionSupervisor, reconcile_snapshot
from qbo_home_assistant.ha_websocket import HAError, HAWebSocket, TransportLimits


TOKEN = "B2-synthetic-token"
LIMITS = TransportLimits(open_s=0.8, auth_s=0.25, request_s=0.25, close_s=0.25)
TIMES = [f"2026-01-01T00:00:0{i}+00:00" for i in range(9)]


def state(value="off", stamp=1, entity="light.exemple"):
    return {"entity_id": entity, "state": value, "attributes": {}, "last_updated": TIMES[stamp]}


def event(sub_id, value, stamp, entity="light.exemple"):
    return {
        "type": "event", "id": sub_id,
        "event": {"event_type": "state_changed", "time_fired": TIMES[stamp], "data": {
            "entity_id": entity, "new_state": None if value is None else state(value, stamp, entity),
        }},
    }


async def send(ws, data):
    await ws.send(json.dumps(data))


async def recv(ws):
    return json.loads(await ws.recv())


async def auth(ws, *, accept=True):
    await send(ws, {"type": "auth_required", "ha_version": "synthetic"})
    msg = await recv(ws)
    assert msg == {"type": "auth", "access_token": TOKEN}
    await send(ws, {"type": "auth_ok" if accept else "auth_invalid", "message": "synthetic"})


async def reply(ws, req, data=None, success=True):
    await send(ws, {"type": "result", "id": req["id"], "success": success, "result": data})


class FakeServer:
    def __init__(self, handler):
        self.handler = handler
        self.connections = 0
        self.requests = []
        self.errors = []

    async def __aenter__(self):
        async def wrapper(ws, *_):
            self.connections += 1
            index = self.connections
            try:
                await self.handler(ws, index, self)
            except websockets.exceptions.ConnectionClosed:
                pass
            except Exception as exc:
                self.errors.append(type(exc).__name__)
        self.server = await websockets.serve(wrapper, "127.0.0.1", 0)
        port = self.server.sockets[0].getsockname()[1]
        self.url = f"ws://127.0.0.1:{port}/api/websocket"
        return self

    async def __aexit__(self, *_):
        self.server.close()
        await asyncio.wait_for(self.server.wait_closed(), 4)
        if self.errors:
            raise AssertionError(f"Fake server failures: {self.errors}")

    async def read(self, ws):
        req = await recv(ws)
        self.requests.append(req["type"])
        return req


@asynccontextmanager
async def connected(server, limits=LIMITS):
    client = HaClient(server.url, TOKEN, limits)
    await client.connect()
    try:
        yield client
    finally:
        await client.disconnect()


async def wait_for(predicate, timeout=3.0):
    async def wait():
        while not predicate():
            await asyncio.sleep(.01)
    await asyncio.wait_for(wait(), timeout)


def make_supervisor(server, statuses, snapshots, events, **kwargs):
    return ConnectionSupervisor(
        server.url, TOKEN, limits=LIMITS,
        reconnect_delay_s=.06, retry_max_s=.24,
        on_status=statuses.append, on_snapshot=snapshots.append, on_event=events.append,
        **kwargs,
    )


@asynccontextmanager
async def running(supervisor):
    task = asyncio.create_task(supervisor.run())
    try:
        yield task
    finally:
        task.cancel()
        results = await asyncio.gather(task, return_exceptions=True)
        if not isinstance(results[0], asyncio.CancelledError):
            raise AssertionError(f"Supervisor terminated early: {type(results[0]).__name__}")


class B2Tests(unittest.IsolatedAsyncioTestCase):
    async def assert_code(self, code, awaitable):
        with self.assertRaises(HAError) as ctx:
            await awaitable
        self.assertEqual(ctx.exception.code, code)

    async def test_authentication_and_read(self):
        async def handler(ws, _, server):
            await auth(ws)
            req = await server.read(ws)
            await reply(ws, req, [state()])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                self.assertTrue(client.is_connected)
                self.assertEqual(await client.get_state("light.exemple"), state())
                self.assertEqual(client.ws.pending_count, 0)
            self.assertFalse(client.is_connected)
            self.assertEqual(server.requests, ["get_states"])

    async def test_no_read_before_authentication(self):
        async def handler(ws, _, server):
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            wire = HAWebSocket(server.url, TOKEN, LIMITS)
            await wire.connect()
            try:
                await self.assert_code("NOT_CONNECTED", wire.get_states())
            finally:
                await wire.disconnect()
            self.assertEqual(server.requests, [])

    async def test_first_auth_frame_timeout(self):
        async def handler(ws, _, server):
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            client = HaClient(server.url, TOKEN, LIMITS)
            await self.assert_code("AUTH_TIMEOUT", client.connect())
            self.assertFalse(client.is_connected)
            self.assertIsNone(client.ws._ws)

    async def test_auth_response_timeout(self):
        async def handler(ws, _, server):
            await send(ws, {"type": "auth_required"})
            await recv(ws)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            client = HaClient(server.url, TOKEN, LIMITS)
            await self.assert_code("AUTH_TIMEOUT", client.connect())
            self.assertFalse(client.is_connected)

    async def test_auth_invalid_no_reader(self):
        async def handler(ws, _, server):
            await auth(ws, accept=False)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            client = HaClient(server.url, TOKEN, LIMITS)
            await self.assert_code("AUTH_REJECTED", client.connect())
            self.assertIsNone(client.ws._recv_task)
            self.assertFalse(client.is_connected)

    async def test_invalid_handshake(self):
        async def handler(ws, _, server):
            await send(ws, {"type": "result"})
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            await self.assert_code("PROTOCOL_ERROR", HaClient(server.url, TOKEN, LIMITS).connect())

    async def test_concurrent_replies_and_events_are_demultiplexed(self):
        observed = []
        async def handler(ws, _, server):
            await auth(ws)
            sub = await server.read(ws)
            # Event before ack and unknown subscription ID: only first delivered.
            await send(ws, event(sub["id"], "on", 2))
            await send(ws, event(sub["id"] + 999, "off", 3))
            await reply(ws, sub)
            a, b = await server.read(ws), await server.read(ws)
            values = {"get_states": [state()], "config/area_registry/list": [{"area_id": "exemple"}]}
            await reply(ws, b, values[b["type"]])
            await send(ws, event(sub["id"], "off", 4))
            await reply(ws, a, values[a["type"]])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await client.subscribe_state_changes(observed.append)
                states, areas = await asyncio.gather(client.get_states(), client.get_areas())
                self.assertEqual(states, [state()])
                self.assertEqual(areas, [{"area_id": "exemple"}])
                self.assertEqual([x["event"]["time_fired"] for x in observed], [TIMES[2], TIMES[4]])
                self.assertEqual(client.ws.pending_count, 0)

    async def test_negative_read_is_not_empty_success(self):
        async def handler(ws, _, server):
            await auth(ws)
            req = await server.read(ws)
            await reply(ws, req, None, success=False)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("REQUEST_REJECTED", client.get_states())
                self.assertEqual(client.ws.pending_count, 0)

    async def test_missing_success_is_protocol_error(self):
        async def handler(ws, _, server):
            await auth(ws)
            req = await server.read(ws)
            await send(ws, {"type": "result", "id": req["id"], "result": []})
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("PROTOCOL_ERROR", client.get_states())

    async def test_malformed_snapshot_is_not_empty_success(self):
        async def handler(ws, _, server):
            await auth(ws)
            req = await server.read(ws)
            await reply(ws, req, [state(), state()])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("PROTOCOL_ERROR", client.get_states())

    async def test_valid_empty_and_missing_entity(self):
        async def handler(ws, _, server):
            await auth(ws)
            for _ in range(2):
                await reply(ws, await server.read(ws), [])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                self.assertEqual(await client.get_states(), [])
                self.assertIsNone(await client.get_state("sensor.exemple"))

    async def test_late_response_ignored_request_not_replayed(self):
        async def handler(ws, _, server):
            await auth(ws)
            first = await server.read(ws)
            second = await server.read(ws)
            await reply(ws, first, [state("old", 1)])
            await reply(ws, second, [state("new", 2)])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("REQUEST_TIMEOUT", client.get_states())
                self.assertEqual(client.ws.pending_count, 0)
                self.assertEqual(await client.get_states(), [state("new", 2)])
                self.assertEqual(client.ws.pending_count, 0)
                self.assertEqual(server.requests, ["get_states", "get_states"])

    async def test_cancellation_releases_pending(self):
        async def handler(ws, _, server):
            await auth(ws)
            await server.read(ws)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                task = asyncio.create_task(client.get_states())
                await wait_for(lambda: len(server.requests) == 1)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
                self.assertEqual(client.ws.pending_count, 0)

    async def test_disconnect_releases_all_pending(self):
        async def handler(ws, _, server):
            await auth(ws)
            await server.read(ws)
            await server.read(ws)
            await ws.close()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                results = await asyncio.gather(client.get_states(), client.get_areas(), return_exceptions=True)
                self.assertTrue(all(isinstance(x, HAError) for x in results))
                self.assertEqual(client.ws.pending_count, 0)
                self.assertFalse(client.is_connected)

    async def test_malformed_frame_releases_waiters(self):
        async def handler(ws, _, server):
            await auth(ws)
            await server.read(ws)
            await ws.send('{"type":"result","type":"event"}')
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("PROTOCOL_ERROR", client.get_states())
                self.assertFalse(client.is_connected)
                self.assertEqual(client.ws.pending_count, 0)

    async def test_pending_limit(self):
        async def handler(ws, _, server):
            await auth(ws)
            await server.read(ws)
            await ws.wait_closed()
        limits = TransportLimits(open_s=.8, auth_s=.25, request_s=.5, close_s=.25, max_pending=1)
        async with FakeServer(handler) as server:
            async with connected(server, limits=limits) as client:
                first = asyncio.create_task(client.get_states())
                await wait_for(lambda: len(server.requests) == 1)
                await self.assert_code("BUSY", client.get_states())
                first.cancel()
                await asyncio.gather(first, return_exceptions=True)
                self.assertEqual(client.ws.pending_count, 0)
                self.assertEqual(len(server.requests), 1)

    async def test_write_refused_at_both_transport_layers(self):
        async def handler(ws, _, server):
            await auth(ws)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            async with connected(server) as client:
                await self.assert_code("READ_ONLY", client.call_service("light", "turn_on", "light.exemple"))
                await self.assert_code("READ_ONLY", client.ws.call_service("light", "turn_on"))
                await self.assert_code("READ_ONLY", client.ws._request({"type": "call_service"}))
                await self.assert_code("READ_ONLY", client.ws._request({"type": "unknown_command"}))
                self.assertEqual(client.ws.pending_count, 0)
                self.assertEqual(server.requests, [])

    async def test_send_failure_sanitized_and_pending_cleaned(self):
        wire = HAWebSocket("ws://127.0.0.1:1", TOKEN, LIMITS)
        wire._ws = Mock(send=AsyncMock(side_effect=RuntimeError(TOKEN)), transport=Mock())
        wire._authenticated = True
        wire._recv_task = asyncio.create_task(asyncio.sleep(10))
        try:
            await self.assert_code("REQUEST_FAILED", wire.get_states())
            self.assertEqual(wire.pending_count, 0)
            wire._ws.transport.abort.assert_called_once()
        finally:
            wire._ws = None
            await wire.disconnect()

    async def test_connect_failed_has_no_private_details(self):
        # A local port is allocated and then released; no external endpoint.
        async with FakeServer(lambda ws, i, s: ws.wait_closed()) as server:
            url = server.url
        client = HaClient(url, TOKEN, LIMITS)
        await self.assert_code("CONNECT_FAILED", client.connect())

    async def test_supervisor_initial_buffer_ready_and_read(self):
        statuses, snapshots, events = [], [], []
        allow_snapshot = asyncio.Event()
        allow_live_events = asyncio.Event()
        async def handler(ws, _, server):
            await auth(ws)
            sub = await server.read(ws)
            self.assertEqual(sub["type"], "subscribe_events")
            await reply(ws, sub)
            req = await server.read(ws)
            await send(ws, event(sub["id"], "older", 1))
            await send(ws, event(sub["id"], "newer", 3))
            await asyncio.wait_for(allow_snapshot.wait(), 2)
            await reply(ws, req, [state("snapshot", 2)])
            # Test the *live* path deterministically after READY, not a race
            # with the snapshot buffer's last few frames.
            await asyncio.wait_for(allow_live_events.wait(), 2)
            # A late event older than the merged snapshot must not regress it.
            await send(ws, event(sub["id"], "stale", 2))
            await send(ws, event(sub["id"], "latest", 4))
            read = await server.read(ws)
            await reply(ws, read, [state("latest", 4)])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: len(server.requests) >= 2)
                self.assertEqual(supervisor.status.state, "SYNCHRONIZING")
                await self.assert_code("NOT_READY", supervisor.get_states())
                allow_snapshot.set()
                await wait_for(lambda: supervisor.status.ready)
                self.assertEqual(snapshots, [[state("newer", 3)]])
                self.assertEqual([x.state for x in statuses[:5]],
                                 ["DISCONNECTED", "CONNECTING", "AUTHENTICATING", "SYNCHRONIZING", "READY"])
                allow_live_events.set()
                await wait_for(lambda: len(events) == 1)
                self.assertEqual(events[0]["event"]["data"]["new_state"], state("latest", 4))
                self.assertEqual(await supervisor.get_state("light.exemple"), state("latest", 4))

    async def test_subscription_refused_never_ready(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws)
            req = await server.read(ws)
            await reply(ws, req, success=False)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: any(x.state == "DEGRADED" for x in statuses))
                self.assertFalse(any(x.ready for x in statuses))
                self.assertEqual(snapshots, [])
                self.assertEqual(server.requests[0], "subscribe_events")

    async def test_initial_snapshot_refused_never_ready(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws)
            await reply(ws, await server.read(ws))
            await reply(ws, await server.read(ws), success=False)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: any(x.state == "DEGRADED" for x in statuses))
                self.assertFalse(any(x.ready for x in statuses))
                self.assertEqual(snapshots, [])

    async def test_buffer_overflow_invalidates_sync(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws)
            sub = await server.read(ws)
            await reply(ws, sub)
            await server.read(ws)
            for i in (1, 2, 3):
                await send(ws, event(sub["id"], "on", i))
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events, max_buffered_events=2)
            async with running(supervisor):
                await wait_for(lambda: any(x.reason == "SYNC_BUFFER_OVERFLOW" for x in statuses))
                self.assertEqual(snapshots, [])
                self.assertFalse(any(x.ready for x in statuses))

    async def test_sync_failure_recovers_on_new_session(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, generation, server):
            await auth(ws)
            sub = await server.read(ws)
            await reply(ws, sub)
            req = await server.read(ws)
            if generation == 1:
                await reply(ws, req, success=False)
            else:
                await reply(ws, req, [state("recovered", 2)])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: supervisor.status.ready)
                self.assertEqual(snapshots, [[state("recovered", 2)]])
                self.assertTrue(any(x.state == "DEGRADED" for x in statuses))
                self.assertEqual(server.connections, 2)

    async def test_auth_reject_is_sticky_no_retry(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws, accept=False)
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: supervisor.status.state == "AUTH_ERROR")
                await asyncio.sleep(.25)  # several retry intervals
                self.assertEqual(server.connections, 1)
                self.assertFalse(supervisor.status.ready)
                await self.assert_code("NOT_READY", supervisor.get_states())
            self.assertEqual(supervisor.status.reason, "STOPPED")

    async def test_reconnect_resynchronizes_without_replaying_interrupted_read(self):
        statuses, snapshots, events = [], [], []
        read_received = asyncio.Event()
        async def handler(ws, generation, server):
            await auth(ws)
            sub = await server.read(ws)
            await reply(ws, sub)
            req = await server.read(ws)
            await reply(ws, req, [state("first" if generation == 1 else "second", generation)])
            if generation == 1:
                await server.read(ws)
                read_received.set()
                await ws.close()
            else:
                await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            async with running(supervisor):
                await wait_for(lambda: supervisor.status.ready)
                with self.assertRaises(HAError):
                    await supervisor.get_states()
                self.assertTrue(read_received.is_set())
                await wait_for(lambda: len(snapshots) == 2 and supervisor.status.ready)
                self.assertEqual(snapshots, [[state("first", 1)], [state("second", 2)]])
                self.assertEqual(server.requests, ["subscribe_events", "get_states", "get_states",
                                                    "subscribe_events", "get_states"])
                self.assertEqual(supervisor.generation, 2)
                self.assertIn("DISCONNECTED", [x.state for x in statuses])

    async def test_periodic_snapshot_does_not_cancel_reader_or_overlap(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws)
            sub = await server.read(ws)
            await reply(ws, sub)
            await reply(ws, await server.read(ws), [state("initial", 1)])
            req = await server.read(ws)
            await send(ws, event(sub["id"], "new", 3))
            await reply(ws, req, [state("periodic", 2)])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events, snapshot_period_s=.08)
            async with running(supervisor):
                await wait_for(lambda: len(snapshots) == 2 and supervisor.status.ready)
                self.assertEqual(snapshots, [[state("initial", 1)], [state("new", 3)]])
                self.assertEqual(server.connections, 1)
                self.assertEqual(server.requests, ["subscribe_events", "get_states", "get_states"])

    async def test_snapshot_reconcile_removal_and_conflicting_order(self):
        merged, watermarks = reconcile_snapshot([state("off", 1)], [event(1, None, 2)])
        self.assertEqual(merged, [])
        self.assertIn("light.exemple", watermarks)
        with self.assertRaises(HAError) as exc:
            reconcile_snapshot([state("off", 1)], [event(1, "on", 1)])
        self.assertEqual(exc.exception.code, "SYNC_ORDER_UNKNOWN")

    async def test_runtime_thread_timeout_cancels_then_stops(self):
        class FakeSupervisor:
            def __init__(self):
                self.cancelled = False
                self.stopped = False
            async def run(self):
                try:
                    await asyncio.Future()
                finally:
                    self.stopped = True
            async def read(self):
                try:
                    await asyncio.Future()
                finally:
                    self.cancelled = True

        fake = FakeSupervisor()
        runtime = AsyncRuntime(fake)
        try:
            with self.assertRaises(HAError) as ctx:
                await asyncio.to_thread(runtime.read, fake.read, timeout=.07)
            self.assertEqual(ctx.exception.code, "ROS_TIMEOUT")
            await wait_for(lambda: fake.cancelled)
        finally:
            self.assertTrue(await asyncio.to_thread(runtime.stop))
        self.assertTrue(fake.stopped)
        self.assertFalse(runtime._thread.is_alive())

    async def test_runtime_stop_during_real_session(self):
        statuses, snapshots, events = [], [], []
        async def handler(ws, _, server):
            await auth(ws)
            await reply(ws, await server.read(ws))
            await reply(ws, await server.read(ws), [state()])
            await reply(ws, await server.read(ws), [state("on", 2)])
            await ws.wait_closed()
        async with FakeServer(handler) as server:
            supervisor = make_supervisor(server, statuses, snapshots, events)
            runtime = AsyncRuntime(supervisor)
            try:
                await wait_for(lambda: supervisor.status.ready)
                actual = await asyncio.to_thread(runtime.read, supervisor.get_state, "light.exemple")
                self.assertEqual(actual, state("on", 2))
            finally:
                self.assertTrue(await asyncio.to_thread(runtime.stop))
            self.assertEqual(supervisor.status.reason, "STOPPED")
            self.assertFalse(runtime._thread.is_alive())

    async def test_invalid_config_no_connection(self):
        for url, token in (("", TOKEN), ("http://example.invalid", TOKEN),
                           ("ws://example.invalid", ""), ("ws://user:pass@example.invalid", TOKEN)):
            with self.assertRaises(HAError) as ctx:
                HAWebSocket(url, token, LIMITS)
            self.assertEqual(str(ctx.exception), "CONFIG_ERROR")


def ros_adapter_tests():
    """Optional actual generated ROS classes; never initialize ROS or a node."""
    from types import SimpleNamespace
    from qbo_ha_interfaces.srv import GetEntityState, GetAllStates, CallHaService
    from qbo_home_assistant.ha_bridge_node import HaBridgeNode
    from qbo_home_assistant.ha_session import ConnectionStatus

    class ROSAdapterTests(unittest.TestCase):
        def setUp(self):
            self.node = SimpleNamespace(
                _pub_conn=Mock(), _pub_state=Mock(), _runtime=Mock(), _supervisor=Mock(),
                get_clock=lambda: SimpleNamespace(
                    now=lambda: SimpleNamespace(seconds_nanoseconds=lambda: (1, 2))),
                get_logger=lambda: Mock(),
            )

        def test_connection_status_redacted_and_ready_only(self):
            for status, expected in ((ConnectionStatus("AUTHENTICATING"), False),
                                     (ConnectionStatus("SYNCHRONIZING", "INITIAL"), False),
                                     (ConnectionStatus("AUTH_ERROR", "AUTH_REJECTED"), False),
                                     (ConnectionStatus("READY"), True)):
                HaBridgeNode._publish_conn_status(self.node, status)
                msg = self.node._pub_conn.publish.call_args.args[0]
                self.assertEqual(msg.connected, expected)
                self.assertEqual(msg.ha_url, "")
                self.assertTrue(msg.message.startswith(status.state))

        def test_read_conversion_and_stable_error(self):
            self.node._runtime.read.return_value = state()
            req = GetEntityState.Request(entity_id="light.exemple")
            response = HaBridgeNode._srv_get_entity_state(self.node, req, GetEntityState.Response())
            self.assertTrue(response.success)
            self.assertEqual(response.entity_state.entity_id, "light.exemple")
            self.assertEqual(response.entity_state.state, "off")
            self.node._runtime.read.side_effect = HAError("NOT_READY")
            response = HaBridgeNode._srv_get_entity_state(self.node, req, GetEntityState.Response())
            self.assertFalse(response.success)
            self.assertEqual(response.error_message, "NOT_READY")

        def test_get_all_filter_and_failure(self):
            self.node._runtime.read.return_value = [state(), state("42", 1, "sensor.exemple")]
            req = GetAllStates.Request(domain_filter="sensor")
            resp = HaBridgeNode._srv_get_all_states(self.node, req, GetAllStates.Response())
            self.assertTrue(resp.success)
            self.assertEqual([x.entity_id for x in resp.states], ["sensor.exemple"])
            self.node._runtime.read.side_effect = HAError("REQUEST_TIMEOUT")
            resp = HaBridgeNode._srv_get_all_states(self.node, req, GetAllStates.Response())
            self.assertFalse(resp.success)
            self.assertEqual(resp.states, [])
            self.assertEqual(resp.error_message, "REQUEST_TIMEOUT")

        def test_removed_event_and_write_interlock(self):
            HaBridgeNode._on_state_changed(self.node, event(1, None, 2))
            msg = self.node._pub_state.publish.call_args.args[0]
            self.assertEqual(msg.state, "removed")
            resp = HaBridgeNode._srv_call_service(self.node,
                CallHaService.Request(domain="light", service="turn_on", entity_id="light.exemple"),
                CallHaService.Response())
            self.assertFalse(resp.success)
            self.assertTrue(resp.error_message.startswith("READ_ONLY"))
            self.node._runtime.read.assert_not_called()

    return unittest.defaultTestLoader.loadTestsFromTestCase(ROSAdapterTests)


if __name__ == "__main__":
    with_ros = "--ros" in sys.argv
    if with_ros:
        sys.argv.remove("--ros")
    print(f"B2 — offline localhost WebSocket probe | websockets {websockets.__version__}", flush=True)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(B2Tests)
    if with_ros:
        suite.addTests(ros_adapter_tests())
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    print(f"B2 {'PASS' if result.wasSuccessful() else 'FAIL'}: "
          f"{result.testsRun - len(result.failures) - len(result.errors)}/{result.testsRun}")
    sys.exit(0 if result.wasSuccessful() and result.testsRun else 1)
