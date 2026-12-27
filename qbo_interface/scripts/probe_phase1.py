#!/usr/bin/env python3
"""Read-only acceptance probe for the installed phase-1 Qbo dashboard."""

import asyncio
import sys
import time

from aiohttp import ClientSession, ClientTimeout, WSMsgType


BASE = 'http://127.0.0.1:8080'


async def receive(ws, kind, timeout=5.0):
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f'No {kind} received')
        message = await asyncio.wait_for(ws.receive(), timeout=remaining)
        if message.type != WSMsgType.TEXT:
            raise RuntimeError(f'Unexpected WebSocket message: {message.type}')
        payload = message.json()
        if payload.get('type') == kind:
            return payload


async def run():
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)

    async with ClientSession(timeout=ClientTimeout(total=10.0)) as client:
        for path in [
            '/', '/static/style.css', '/static/dashboard.js',
            '/static/img/QboAvatar.png', '/static/img/QboAvatar2.png',
            '/static/img/faceRecog.png', '/static/img/objRecog.png',
            '/static/img/qbo_webi.png',
        ]:
            async with client.get(BASE + path) as response:
                body = await response.read()
                check(f'HTTP {path}', response.status == 200 and bool(body))
                if path == '/':
                    check('read-only banner', b'Lecture seule' in body)

        async with client.ws_connect(BASE + '/ws') as first:
            initial = await receive(first, 'snapshot')
            check('read-only snapshot', initial.get('read_only') is True)
            if initial.get('read_only') is not True:
                raise RuntimeError('Not the expected phase-1 server; stopping probe')
            check('no SBE data', initial.get('social_received') is False)
            check('no hardware diagnoses', initial.get('nodes') == {})
            check('unknown battery voltage', initial['battery']['voltage'] is None)
            check('no fabricated CPU temperature', initial['thermal']['cpu_temp'] is None)

            async with client.ws_connect(BASE + '/ws') as second:
                other = await receive(second, 'snapshot')
                check('second client', other.get('read_only') is True)
                update = await receive(first, 'snapshot')
                if update.get('timestamp') == initial.get('timestamp'):
                    update = await receive(first, 'snapshot')
                check('ROS snapshot refresh', update.get('timestamp') != initial.get('timestamp'))

                # Deliberately non-operational probe, never a physical intent.
                await first.send_json({'command': 'phase1_probe'})
                refused = await receive(first, 'command_result')
                check('server rejects commands', refused.get('status') == 'error')

        async with client.ws_connect(BASE + '/ws') as reconnected:
            payload = await receive(reconnected, 'snapshot')
            check('reconnection', payload.get('read_only') is True)

    print(f'SUMMARY: {sum(checks)}/{len(checks)} checks passed', flush=True)
    return 0 if all(checks) else 1


if __name__ == '__main__':
    try:
        sys.exit(asyncio.run(run()))
    except Exception as exc:
        print(f'PROBE FAILED: {exc}', file=sys.stderr)
        sys.exit(1)
