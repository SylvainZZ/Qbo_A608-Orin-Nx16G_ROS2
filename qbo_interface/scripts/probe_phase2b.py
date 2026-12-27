#!/usr/bin/env python3
"""Read-only live diagnostic presentation probe with Bringup + MINIMAL.

Run after operator-controlled startup; no ROS imports, publications or
commands. This checks received data coverage, not physical availability.
"""

import asyncio
import math
import sys
import time

from aiohttp import ClientSession, ClientTimeout

BASE = 'http://127.0.0.1:8080'
MINIMAL_PRODUCERS = {
    'qbo_bringup_manager', 'System', 'qbo_dynamixel', 'orin-nx-16g', '2886:001a',
}
LEVELS = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}


async def snapshot(ws, previous=None, timeout=6.0):
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('No fresh snapshot received')
        data = await ws.receive_json(timeout=remaining)
        if data.get('type') == 'snapshot' and data.get('timestamp') != previous:
            return data


def valid_record(entry):
    if not isinstance(entry, dict):
        return False
    if not all(isinstance(entry.get(k), str) for k in ('hardware_id', 'name', 'message')):
        return False
    level = entry.get('level')
    if 'level' not in entry or (level is not None and type(level) is not int):
        return False
    age = entry.get('age_s')
    if (type(age) not in (int, float) or not math.isfinite(age) or age < 0
            or type(entry.get('expired')) is not bool):
        return False
    expected = 'STALE' if entry['expired'] else LEVELS.get(level, 'INVALID')
    if entry.get('state') != expected:
        return False
    values = entry.get('values')
    return isinstance(values, list) and all(
        isinstance(pair, dict) and isinstance(pair.get('key'), str)
        and isinstance(pair.get('value'), str) for pair in values
    )


async def run(base=BASE):
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)

    async with ClientSession(timeout=ClientTimeout(total=10)) as client:
        async with client.get(base + '/') as response:
            html = await response.text()
            check('HTTP diagnostic panels and read-only banner',
                  response.status == 200 and 'id="diagnosticPanels"' in html
                  and 'Lecture seule' in html and '/static/diagnostic_panels.js' in html)
        async with client.get(base + '/static/diagnostic_panels.js') as response:
            check('HTTP native diagnostic renderer', response.status == 200 and bool(await response.read()))
        async with client.ws_connect(base + '/ws') as ws:
            first = await snapshot(ws)
            data = await snapshot(ws, previous=first.get('timestamp'))
            check('read-only snapshots and no SBE data', first.get('read_only') is True
                  and data.get('read_only') is True and data.get('social_received') is False)
            check('periodic snapshot refresh', data['timestamp'] != first['timestamp'])
            diagnostics = data.get('diagnostics', {})
            entries = diagnostics.get('entries', [])
            records_valid = isinstance(entries, list) and bool(entries) and all(map(valid_record, entries))
            check('native names, values, levels and ages', records_valid)
            if not records_valid:
                raise RuntimeError('No valid diagnostic inventory; verify MINIMAL and the snapshot contract')
            identities = {(entry['hardware_id'], entry['name']) for entry in entries}
            check('independent diagnostic identities', len(identities) == len(entries))
            fresh = {entry['hardware_id'] for entry in entries if not entry['expired']}
            missing = sorted(MINIMAL_PRODUCERS - fresh)
            check('manager and four MINIMAL diagnostic sources recently observed', not missing)
            if missing:
                print('Not recently observed:', ', '.join(missing), flush=True)
            check('no diagnostic identity eviction', diagnostics.get('evictions') == 0)

            print('\nOBSERVED DIAGNOSTICS (receipt and native level, not readiness):')
            for entry in sorted(entries, key=lambda e: (e['hardware_id'], e['name'])):
                print(f"  {entry['hardware_id'] or '(no hardware_id)'} | {entry['name']} | "
                      f"{entry['state']} (native={entry['level']}, age={entry['age_s']:.1f}s)")
                if not entry['hardware_id']:
                    # Evidence for classifying initial announcements in the UI.
                    # Never infer the message from a matching name alone.
                    print(f"    message={entry['message']!r}, values={len(entry['values'])}")
            print(f"BATTERY: {data.get('battery')}")
            print(f"THERMAL: {data.get('thermal')}")
    print(f'SUMMARY: {sum(checks)}/{len(checks)} checks passed', flush=True)
    return 0 if all(checks) else 1


if __name__ == '__main__':
    try:
        sys.exit(asyncio.run(run()))
    except Exception as exc:
        print(f'PROBE FAILED: {exc}', file=sys.stderr)
        sys.exit(1)
