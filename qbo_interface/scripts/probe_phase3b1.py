#!/usr/bin/env python3
"""Qualification of temporary maintenance authorization, never ROS commands."""
import argparse
import asyncio
import re
import secrets
import sys
from pathlib import Path

from aiohttp import ClientSession, ClientTimeout
from probe_phase2b import BASE, snapshot

PREFIX = '/api/maintenance/'


async def run(stage, base=BASE, key=None):
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)

    def done():
        print(f'SUMMARY ({stage}): {sum(checks)}/{len(checks)} checks passed', flush=True)
        return 0 if all(checks) else 1

    configured = stage == 'configured'
    origin = {'Origin': base}
    async with ClientSession(timeout=ClientTimeout(total=10)) as client:
        async def post(path, body, token=None, headers=origin):
            h = dict(headers)
            if token is not None:
                h['Authorization'] = 'Bearer ' + token
            async with client.post(base + PREFIX + path, json=body, headers=h) as res:
                # Read only status for error responses (no raw keys/tokens in logs).
                return res.status, (await res.json() if res.status == 200 else {}), res.headers.get('Cache-Control')

        async def state(token=None):
            h = {'Authorization': 'Bearer ' + token} if token is not None else {}
            async with client.get(base + PREFIX + 'status', headers=h) as res:
                return res.status, await res.json(), res.headers.get('Cache-Control')

        def locked(s):
            return (s.get('configured') is configured and s.get('lease_active') is False
                    and s.get('authorized') is False and s.get('commands_enabled') is False)

        async with client.get(base + '/') as res:
            html = await res.text()
            check('HTTP maintenance panel and read-only banner', res.status == 200
                  and 'id="maintenanceUnlock"' in html and 'Lecture seule' in html)
        async with client.get(base + '/static/maintenance.js') as res:
            check('HTTP maintenance renderer', res.status == 200 and bool(await res.read()))

        async with client.ws_connect(base + '/ws') as ws:
            first = await snapshot(ws)
            check('interface alone, no SBE, no hardware command', first.get('read_only') is True
                  and first.get('social_received') is False
                  and (first.get('bringup') or {}).get('state') == 'MISSING'
                  and (first.get('manage_profile_service') or {}).get('available') is False)
            code, data, cache = await state()
            check('default locked state and expected key configuration', code == 200
                  and cache == 'no-store' and locked(data) and 'token' not in data)
            if not all(checks):
                print('Preconditions not met; no authentication attempted.')
                return done()

            # All negative tests are maintenance metadata operations, or an
            # empty request to a route which must not exist. No action/profile
            # fields, no actual ROS or shell command is sent.
            check('missing Origin rejected', (await post('unlock', {'key': ''}, headers={}))[0] == 403)
            check('foreign Origin rejected', (await post('unlock', {'key': ''},
                                                          headers={'Origin': 'http://example.invalid'}))[0] == 403)
            check('invalid payload rejected', (await post('unlock', {}))[0] == 400)
            check('unauthenticated lock rejected', (await post('lock', {}))[0] == 401)
            async with client.post(base + '/api/profiles/command', json={}, headers=origin) as res:
                check('no mutation route', res.status == 404)

            fake = secrets.token_hex(32)
            if not configured:
                check('missing key fails closed', (await post('unlock', {'key': fake}))[0] == 503)
            else:
                check('wrong key rejected', (await post('unlock', {'key': fake}))[0] == 401)
                check('retry cooldown active', (await post('unlock', {'key': fake}))[0] == 429)
                await asyncio.sleep(2.2)
                code, data, cache = await post('unlock', {'key': key})
                token = data.get('token')
                valid = (code == 200 and data.get('authorized') is True
                         and data.get('commands_enabled') is False and cache == 'no-store'
                         and type(token) is str and re.fullmatch('[0-9a-f]{64}', token)
                         and 0 < data.get('expires_in_s', 0) <= 300)
                check('valid key earns temporary lease only', valid)
                if not valid:
                    return done()
                try:
                    code, anonymous, _ = await state()
                    check('anonymous client cannot use lease', code == 200
                          and anonymous.get('lease_active') is True
                          and anonymous.get('authorized') is False and 'token' not in anonymous)
                    check('bearer is recognized', (await state(token))[1].get('authorized') is True)
                    check('lock without Origin rejected', (await post('lock', {}, token, headers={}))[0] == 403)
                    async with client.post(base + '/api/profiles/command', json={},
                                           headers={**origin, 'Authorization': 'Bearer ' + token}) as res:
                        check('authenticated client still has no mutation route', res.status == 404)
                    code, new, _ = await post('unlock', {'key': key})
                    rotated = new.get('token')
                    good = code == 200 and type(rotated) is str and rotated != token
                    check('second authentication rotates lease', good)
                    if good:
                        previous, token = token, rotated
                        check('old token rejected', (await state(previous))[1].get('authorized') is False
                              and (await post('lock', {}, previous))[0] == 401)
                    check('explicit lock revokes current lease', (await post('lock', {}, token))[0] == 200
                          and (await state(token))[1].get('authorized') is False)
                finally:
                    # Best-effort revoke on failure as well; expiry remains bounded.
                    await post('lock', {}, token)

            code, data, _ = await state()
            check('final locked state', code == 200 and locked(data))
            second = await snapshot(ws, previous=first.get('timestamp'))
            check('passive observation still accessible, no SBE', second.get('read_only') is True
                  and second.get('social_received') is False
                  and (second.get('bringup') or {}).get('state') == 'MISSING')
            await ws.send_json({'type': 'probe'})
            for _ in range(5):
                reply = await ws.receive_json(timeout=4)
                if reply.get('type') == 'command_result':
                    break
            check('WebSocket still rejects incoming messages', reply.get('status') == 'error')
    return done()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('unconfigured', 'configured'))
    args = parser.parse_args()
    try:
        key = None
        if args.stage == 'configured':
            # Same operator on Qbo; do not print the key, even on failure.
            key = (Path.home() / '.config/qbo_interface/maintenance.key').read_text().removesuffix('\n')
            if not re.fullmatch('[0-9a-f]{64}', key):
                raise ValueError('invalid key format')
        sys.exit(asyncio.run(run(args.stage, key=key)))
    except Exception as exc:
        # Never include raw HTTP responses, secret values or URL parameters.
        print(f'PROBE FAILED: {type(exc).__name__}', file=sys.stderr)
        sys.exit(1)
