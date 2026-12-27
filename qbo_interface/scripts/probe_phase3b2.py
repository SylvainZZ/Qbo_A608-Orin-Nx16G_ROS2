#!/usr/bin/env python3
"""Grouped HTTPS + profile-control qualification. Real mutations only with --exercise."""
import argparse
import asyncio
import getpass
import ipaddress
import json
from pathlib import Path
import secrets
import ssl
import sys
import time

from aiohttp import ClientSession, ClientTimeout, CookieJar, TCPConnector, WSServerHandshakeError

PROFILES = ('MINIMAL', 'VOICE_OUTPUT', 'VOICE_INPUT', 'CONVERSATION_ENGINE', 'VISION')


async def run(base, trust, password, exercise=False):
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)
        if not condition:
            raise RuntimeError(label)

    async def newest(ws, previous=None, timeout=20):
        end = time.monotonic() + timeout
        while True:
            data = await ws.receive_json(timeout=max(.01, end-time.monotonic()))
            if data.get('type') == 'snapshot' and data.get('timestamp') != previous:
                return data

    origin = {'Origin': base}
    # unsafe=True only permits cookies on numeric IP addresses. TLS trust
    # remains verified with the dedicated public CA.
    async with ClientSession(timeout=ClientTimeout(total=32), cookie_jar=CookieJar(unsafe=True),
                             connector=TCPConnector(ssl=trust)) as client:
        async def post(path, body):
            async with client.post(base + path, json=body, headers=origin) as response:
                return response.status, await response.json()

        async def login(value):
            async with client.post(base + '/login', data={'password': value},
                                   headers=origin, allow_redirects=False) as response:
                await response.read()
                return response.status

        try:
            async with client.get(base + '/', allow_redirects=False) as r:
                check('anonymous dashboard redirects to login', r.status == 303)
            async with client.get(base + '/static/dashboard.js') as r:
                check('anonymous static assets blocked', r.status == 401)
            async with client.post(base + '/api/profiles/command', json={}, headers=origin) as r:
                check('anonymous command blocked', r.status == 401)
            try:
                ws = await client.ws_connect(base + '/ws', headers=origin)
                await ws.close()
                blocked = False
            except WSServerHandshakeError as exc:
                blocked = exc.status == 401
            check('anonymous WebSocket blocked', blocked)
            async with client.post(base + '/login', data={'password': 'invalid'}) as r:
                check('login requires same Origin', r.status == 403)
            check('incorrect password rejected', await login(secrets.token_hex(16)) == 401)
            await asyncio.sleep(2.2)
            check('password login accepted over verified HTTPS', await login(password) == 303)
            async with client.get(base + '/') as r:
                html = await r.text()
                check('authenticated dashboard and command buttons', r.status == 200 and 'id="profileStart"' in html)
            async with client.get(base + '/api/maintenance/status') as r:
                data = await r.json()
                check('authenticated single session, no token in metadata',
                      r.status == 200 and data.get('authorized') is True
                      and data.get('commands_enabled') is True and 'token' not in data)

            async with client.ws_connect(base + '/ws', headers=origin) as ws:
                first = await newest(ws)
                snap = await newest(ws, first.get('timestamp'))
                check('fresh snapshots and passive WebSocket', snap.get('read_only') is True
                      and snap.get('social_received') is False)
                await ws.send_json({'type':'probe'})
                for _ in range(5):
                    msg = await ws.receive_json(timeout=4)
                    if msg.get('type') == 'command_result':
                        break
                check('WebSocket still rejects commands', msg.get('status') == 'error')
                check('missing confirmation blocked', (await post('/api/profiles/command',
                      {'profile':'MINIMAL','action':'START','confirm':False}))[0] == 400)
                check('NAVIGATION blocked', (await post('/api/profiles/command',
                      {'profile':'NAVIGATION','action':'START','confirm':True}))[0] == 400)
                check('unexpected fields blocked', (await post('/api/profiles/command',
                      {'profile':'MINIMAL','action':'START','confirm':True,'target_nodes':[]}))[0] == 400)

                manager = snap.get('bringup') or {}
                control = snap.get('profile_control') or {}
                check('manager IDLE, profiles stopped, command interlocks ready',
                      manager.get('state') == 'IDLE' and manager.get('running_count') == 0
                      and control.get('allowed') is True and control.get('uncertain') is None
                      and {p.get('name') for p in manager.get('profiles', [])} == set(PROFILES) | {'NAVIGATION'}
                      and all(p.get('state') == ('DISABLED' if p.get('name') == 'NAVIGATION'
                                                else 'NOT_TRACKED') for p in manager.get('profiles', [])))
                for profile in PROFILES:
                    code, response = await post('/api/profiles/status', {'profile': profile})
                    check('STATUS ' + profile, code == 200 and response.get('success') is True
                          and response.get('profile_state') == 0)

                def profile_pid(data, profile):
                    for entry in (data.get('diagnostics') or {}).get('entries', []):
                        if (entry.get('name') == 'qbo_bringup/profile/' + profile
                                and not entry.get('expired')):
                            return next((v['value'] for v in entry.get('values', [])
                                         if v.get('key') == 'pid'), None)
                    return None

                async def wait_manager(profile, expected, old_pid=None):
                    nonlocal snap
                    deadline = time.monotonic() + 20
                    while time.monotonic() < deadline:
                        snap = await newest(ws, snap.get('timestamp'), max(.01, deadline-time.monotonic()))
                        view = snap.get('bringup') or {}
                        states = {p['name']:p['state'] for p in view.get('profiles', [])}
                        if (states.get(profile) == expected and (snap.get('profile_control') or {}).get('allowed') is True
                                and (old_pid is None or profile_pid(snap, profile) not in (None, old_pid))):
                            return True
                    return False

                async def command(profile, action, expected_state, expected_diag, success=True):
                    old_pid = profile_pid(snap, profile) if action == 'RESTART' else None
                    if action == 'RESTART' and old_pid is None:
                        raise RuntimeError('PID initial non reçu ; redémarrage non demandé')
                    code, data = await post('/api/profiles/command',
                                            {'profile': profile, 'action': action, 'confirm': True})
                    # Only native fields are printed; never credentials or headers.
                    print(f'{action} {profile}: HTTP {code}, {data.get("message")}', flush=True)
                    check(action + ' ' + profile + (' (expected refusal)' if not success else ''),
                          code == 200 and data.get('outcome') == 'response'
                          and data.get('success') is success
                          and (expected_state is None or data.get('profile_state') == expected_state))
                    check('fresh diagnostic ' + profile + ' ' + expected_diag,
                          await wait_manager(profile, expected_diag, old_pid))

                if exercise:
                    for profile in PROFILES:
                        await command(profile, 'START', 2, 'RUNNING')
                    await command('MINIMAL', 'STOP', 2, 'RUNNING', success=False)
                    for profile in reversed(PROFILES[1:]):
                        await command(profile, 'STOP', 0, 'NOT_TRACKED')
                    await command('MINIMAL', 'RESTART', 2, 'RUNNING')
                    await command('MINIMAL', 'STOP', 0, 'NOT_TRACKED')
                    check('manager returned to IDLE 0/5', (snap.get('bringup') or {}).get('state') == 'IDLE'
                          and (snap.get('bringup') or {}).get('running_count') == 0)
                else:
                    print('Lecture seule : aucune mutation valide envoyée.', flush=True)
                # Revoke the active session and verify no more access.
                code, result = await post('/api/maintenance/lock', {})
                check('explicit logout confirmed', code == 200 and result.get('outcome') == 'locked')
            async with client.get(base + '/static/dashboard.js') as r:
                check('access revoked after logout', r.status == 401)
        except Exception as exc:
            print(f'PROBE INTERROMPU: {type(exc).__name__}. Aucun réessai ni arrêt automatique. '
                  'Vérifier l’état réel dans le manager et arrêter proprement les profils si nécessaire.', file=sys.stderr)
            print(f'SUMMARY: {sum(checks)}/{len(checks)} checks passed', flush=True)
            return 1
    print(f'SUMMARY: {sum(checks)}/{len(checks)} checks passed', flush=True)
    return 0


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exercise', action='store_true', help='Exercise START/STOP/RESTART on Qbo.')
    args = parser.parse_args()
    directory = Path.home() / '.config/qbo_interface/lan'
    configuration = json.loads((directory / 'config.json').read_text())
    base = f"https://{ipaddress.IPv4Interface(configuration['address']).ip}:8080"
    trust = ssl.create_default_context(cafile=str(directory / 'ca.crt'))
    if args.exercise:
        print('Essai RÉEL des cinq profils : Qbo maintenu en position stable, roues dégagées, zone libre, '
              'SBE arrêté, aucun autre opérateur, aucun follower. Rester présent et prêt à arrêter le robot.')
        if input('Confirmer les conditions et le démarrage des profils en tapant OUI : ') != 'OUI':
            sys.exit('Essai annulé.')
    password = getpass.getpass('Mot de passe Qbo : ')
    sys.exit(asyncio.run(run(base, trust, password, args.exercise)))
