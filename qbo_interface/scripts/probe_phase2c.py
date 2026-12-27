#!/usr/bin/env python3
"""Read-only acceptance probe for each operator-selected Bringup stage.

No ROS imports, publishing, service calls or WebSocket sends.
"""
import argparse
import asyncio
import json
import sys

from aiohttp import ClientSession, ClientTimeout

from probe_phase2b import BASE, MINIMAL_PRODUCERS, snapshot, valid_record

AVAILABLE = {'MINIMAL', 'VISION', 'VOICE_INPUT', 'VOICE_OUTPUT', 'CONVERSATION_ENGINE'}
DISABLED = {'NAVIGATION'}
EXPECTED = {'absent': 'MISSING', 'idle': 'IDLE', 'minimal': 'ACTIVE', 'stale': 'STALE'}


def stage_checks(data, stage, after_stop=False):
    """Explicit assertions for the current hardware qualification protocol."""
    view = data.get('bringup') or {}
    entries = data.get('diagnostics', {}).get('entries', [])
    rows = view.get('profiles', [])
    profiles = {row['name']: row['state'] for row in rows}
    manager = next((e for e in entries if e['hardware_id'] == 'qbo_bringup_manager'
                    and e['name'] == 'qbo_bringup/manager'), None)
    minimal = next((e for e in entries if e['hardware_id'] == 'minimal'
                    and e['name'] == 'qbo_bringup/profile/MINIMAL'), None)
    yield 'expected manager observation', view.get('state') == EXPECTED[stage] and (
        manager is None if stage == 'absent' else manager is not None
        and (manager['expired'] if stage == 'stale' else
             not manager['expired'] and manager['level'] == 0))

    inventory = len(profiles) == len(rows) and set(profiles) == AVAILABLE | DISABLED
    yield 'inventory and announced RUNNING count', (
        len(rows) == 0 and view.get('running_count') is None
        and view.get('available_count') is None if stage == 'absent' else
        inventory and view.get('available_count') == (None if stage == 'stale' else 5)
        and view.get('running_count') == {'idle': 0, 'minimal': 1, 'stale': None}[stage])

    states = {name: 'NOT_TRACKED' for name in AVAILABLE}
    states.update({name: 'DISABLED' for name in DISABLED})
    if stage == 'minimal':
        states['MINIMAL'] = 'RUNNING'
    elif stage == 'stale':
        states = dict.fromkeys(AVAILABLE | DISABLED, 'UNKNOWN')
    elif stage == 'absent':
        states = {}
    yield 'expected per-profile states and disabled NAVIGATION', profiles == states

    co_received = (manager is not None and minimal is not None
                   and isinstance(manager.get('batch_id'), int)
                   and minimal.get('batch_id') == manager['batch_id'])
    if stage == 'minimal':
        native_values = minimal['values'] if minimal is not None else []
        native_running = [v['value'] for v in native_values if v['key'] == 'state'] == ['RUNNING']
        consistent = (co_received and not minimal['expired'] and native_running
                      and minimal['level'] == 0)
    elif stage == 'idle':
        consistent = not co_received
    else:
        consistent = True  # inactive or expired manager is never used for current profile states
    yield 'native detail coherence and no diagnostic eviction', (
        consistent and all(map(valid_record, entries)) and data['diagnostics'].get('evictions') == 0)

    if after_stop:
        hardware = MINIMAL_PRODUCERS - {'qbo_bringup_manager'}
        expired = {e['hardware_id'] for e in entries if e['expired']}
        fresh = {e['hardware_id'] for e in entries if not e['expired']}
        telemetry_unknown = all(data.get(k) and all(v is None for v in data[k].values())
                                for k in ('battery', 'thermal'))
        yield 'STOP retains expired diagnostics, clears telemetry, MINIMAL not tracked', (
            minimal is not None and minimal['expired'] and hardware <= expired
            and not hardware.intersection(fresh) and telemetry_unknown)


async def run(stage, after_stop=False, base=BASE):
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)

    async with ClientSession(timeout=ClientTimeout(total=10)) as client:
        async with client.get(base + '/') as response:
            html = await response.text()
            check('HTTP Bringup panel and optional SBE', response.status == 200
                  and 'id="bringupPanel"' in html and 'id="sbePanel"' in html and 'Lecture seule' in html)
        async with client.get(base + '/static/bringup_panel.js') as response:
            check('HTTP Bringup renderer', response.status == 200 and bool(await response.read()))
        async with client.ws_connect(base + '/ws') as ws:
            first = await snapshot(ws)
            data = await snapshot(ws, previous=first.get('timestamp'))
            check('read-only snapshots without SBE', all(
                s.get('read_only') is True and s.get('social_received') is False for s in (first, data)))
            check('periodic snapshot refresh', data['timestamp'] != first['timestamp'])
            for label, condition in stage_checks(data, stage, after_stop):
                check(label, condition)
            print('BRINGUP:', json.dumps(data.get('bringup'), ensure_ascii=False))
            for entry in data.get('diagnostics', {}).get('entries', []):
                if entry['name'] == 'qbo_bringup/manager' or entry['name'].startswith('qbo_bringup/profile/'):
                    print('NATIVE:', json.dumps(entry, ensure_ascii=False))
            if after_stop:
                print('BATTERY:', data.get('battery'))
                print('THERMAL:', data.get('thermal'))
    print(f'SUMMARY ({stage}): {sum(checks)}/{len(checks)} checks passed', flush=True)
    return 0 if all(checks) else 1


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=EXPECTED)
    parser.add_argument('--after-stop', action='store_true', help='also verify expired MINIMAL data in idle')
    args = parser.parse_args()
    if args.after_stop and args.stage != 'idle':
        parser.error('--after-stop requires idle')
    try:
        sys.exit(asyncio.run(run(args.stage, args.after_stop)))
    except Exception as exc:
        print(f'PROBE FAILED: {exc}', file=sys.stderr)
        sys.exit(1)
