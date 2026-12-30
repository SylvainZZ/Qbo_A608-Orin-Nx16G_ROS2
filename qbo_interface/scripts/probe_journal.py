#!/usr/bin/env python3
"""Real HTTPS qualification of the read-only journal. No private text requested/printed."""
import asyncio
import getpass
import ipaddress
import json
from pathlib import Path
import ssl
import sys
import time

from aiohttp import ClientSession, ClientTimeout, CookieJar, TCPConnector


def no_text(rows):
    return isinstance(rows, list) and all(isinstance(row, dict) and 'text' not in row for row in rows)


async def run(base, trust, password):
    count = 0

    def check(label, condition):
        nonlocal count
        print(('PASS: ' if condition else 'FAIL: ') + label, flush=True)
        if not condition:
            raise RuntimeError(label)
        count += 1

    headers = {'Origin': base}
    async with ClientSession(timeout=ClientTimeout(total=15), cookie_jar=CookieJar(unsafe=True),
                             connector=TCPConnector(ssl=trust)) as client:
        authenticated = False
        try:
            async with client.post(base + '/api/journal/read', json={'recent': True}, headers=headers) as r:
                check('Anonymous journal blocked', r.status == 401)
            async with client.post(base + '/login', data={'password': password}, headers=headers,
                                   allow_redirects=False) as r:
                check('Existing HTTPS login accepted', r.status == 303)
                authenticated = True
            async with client.get(base + '/') as r:
                page = await r.text()
                check('Existing dashboard and journal controls', r.status == 200 and
                      all(f'id="{i}"' in page for i in ('profileStart', 'logContainer', 'journalFilter',
                                                       'journalExchange', 'journalReveal', 'journalCopy')))
            async with client.post(base + '/api/journal/read', json={'recent': True}) as r:
                check('Origin required', r.status == 403)
            async with client.post(base + '/api/journal/read', json={'recent': True, 'show_text': True},
                                   headers=headers) as r:
                check('Bulk text request refused', r.status == 400)
            async with client.ws_connect(base + '/ws', headers=headers) as ws:
                deadline = time.monotonic() + 15
                while True:
                    data = await ws.receive_json(timeout=max(.1, deadline - time.monotonic()))
                    live = data.get('journal_live')
                    if (data.get('type') == 'snapshot' and live) or time.monotonic() >= deadline:
                        break
                check('Live journal only on passive snapshot', data.get('read_only') is True and
                      no_text(live) and bool(live) and
                      all(e.get('exchange_id') is None and e.get('has_text') is False for e in live))
                print('Observed technical categories:', ', '.join(sorted({e['category'] for e in live})))
                check('Native diagnostics and Bringup still present',
                      isinstance(data.get('diagnostics'), dict) and isinstance(data.get('bringup'), dict))
            async with client.post(base + '/api/journal/read', json={'recent': True}, headers=headers) as r:
                recent = await r.json()
                events = recent.get('events')
                check('Existing dialogue memory read only, no text',
                      r.status == 200 and r.headers.get('Cache-Control') == 'no-store'
                      and recent.get('text_revealed') is False and no_text(events))
            candidates = [e for e in events if e.get('has_text') and e.get('exchange_id')]
            check('At least one recorded exchange available', bool(candidates))
            ident = candidates[-1]['exchange_id']
            async with client.post(base + '/api/journal/read',
                                   json={'exchange_id': ident, 'show_text': False}, headers=headers) as r:
                detail = await r.json()
                rows = detail.get('events')
                check('Correlated exchange metadata only', r.status == 200 and no_text(rows) and bool(rows)
                      and all(e.get('exchange_id') == ident for e in rows))
            print('Exchange events:', len(rows), 'categories:', ', '.join(sorted({e['category'] for e in rows})))
        except Exception as exc:
            print('INCOMPLETE:', type(exc).__name__, '— no retry, no profile command.')
            print(f'===== RESULT =====\nFAIL ({count} checks passed)')
            return 1
        finally:
            if authenticated:
                try:
                    async with client.post(base + '/api/maintenance/lock', json={}, headers=headers) as r:
                        await r.read()
                        logged_out = r.status == 200
                except Exception:
                    logged_out = False
        try:
            check('Session revoked', logged_out)
            async with client.post(base + '/api/journal/read', json={'recent': True}, headers=headers) as r:
                check('Journal access revoked after logout', r.status == 401)
        except Exception:
            print(f'===== RESULT =====\nFAIL ({count} checks passed)')
            return 1
    print(f'===== RESULT =====\nPASS ({count} checks)\nPrivate text display and clipboard: validate manually in browser.')
    return 0


if __name__ == '__main__':
    directory = Path.home() / '.config/qbo_interface/lan'
    configuration = json.loads((directory / 'config.json').read_text())
    base = f"https://{ipaddress.IPv4Interface(configuration['address']).ip}:8080"
    trust = ssl.create_default_context(cafile=str(directory / 'ca.crt'))
    print('===== QBO JOURNAL — REAL HTTPS / PASSIVE =====')
    print('The login replaces the current web session; no profile command or private text request.')
    sys.exit(asyncio.run(run(base, trust, getpass.getpass('Mot de passe Qbo : '))))
