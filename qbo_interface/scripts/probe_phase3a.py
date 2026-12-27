#!/usr/bin/env python3
"""Qualification of service discovery and read-only STATUS, with no active profiles.

Never send a mutating action or publish ROS messages. Use the ordinary DDS domain.
"""
import argparse
import asyncio
import json
import sys

from aiohttp import ClientSession, ClientTimeout

from probe_phase2b import BASE, snapshot

PROFILES = ('MINIMAL', 'VISION', 'VOICE_INPUT', 'VOICE_OUTPUT', 'CONVERSATION_ENGINE')
EXPECTED = {'absent': 'MISSING', 'idle': 'IDLE', 'stale': 'STALE'}


def expected_observation(data, stage):
    service = data.get('manage_profile_service') or {}
    bringup = data.get('bringup') or {}
    return (service.get('available') is (stage == 'idle')
            and service.get('busy') is False
            and bringup.get('state') == EXPECTED[stage]
            and bringup.get('running_count') == (0 if stage == 'idle' else None))


async def run(stage, base=BASE):
    checks = []

    def check(label, condition):
        checks.append(bool(condition))
        print(f'{"OK" if condition else "FAIL"}: {label}', flush=True)

    def done():
        print(f'SUMMARY ({stage}): {sum(checks)}/{len(checks)} checks passed', flush=True)
        return 0 if all(checks) else 1

    origin = {'Origin': base}
    url = base + '/api/profiles/status'
    async with ClientSession(timeout=ClientTimeout(total=10)) as client:
        async with client.get(base + '/') as response:
            html = await response.text()
            check('HTTP STATUS consultation and read-only banner', response.status == 200
                  and 'id="statusQueryButton"' in html and 'Lecture seule' in html)
        async with client.get(base + '/static/bringup_panel.js') as response:
            check('HTTP Bringup renderer', response.status == 200 and bool(await response.read()))

        async with client.ws_connect(base + '/ws') as ws:
            first = await snapshot(ws)
            data = await snapshot(ws, previous=first.get('timestamp'))
            check('read-only snapshots and no SBE data', all(
                s.get('read_only') is True and s.get('social_received') is False for s in (first, data)))
            check('periodic snapshot refresh', data['timestamp'] != first['timestamp'])
            check('expected discovery and manager state (no profile started)', expected_observation(data, stage))
            print('DISCOVERY:', json.dumps(data.get('manage_profile_service'), ensure_ascii=False))
            print('BRINGUP:', json.dumps(data.get('bringup'), ensure_ascii=False))
            if not all(checks):
                print('Preconditions not met; no HTTP STATUS consultation sent.')
                return done()

            # These negative probes contain only a STATUS query or a harmless
            # invalid profile name, NEVER an operation-bearing action field.
            async with client.post(url, json={'profile': 'MINIMAL'}) as response:
                check('missing Origin rejected', response.status == 403)
            async with client.post(url, json={'profile': '__QBO_STATUS_PROBE__'}, headers=origin) as response:
                check('unknown profile rejected', response.status == 400)

            results = []
            for name in PROFILES if stage == 'idle' else ('MINIMAL',):
                async with client.post(url, json={'profile': name}, headers=origin) as response:
                    result = await response.json()
                    print(f'STATUS {name} HTTP {response.status}:', json.dumps(result, ensure_ascii=False))
                    common = result.get('profile') == name and result.get('action') == 'STATUS'
                    if stage == 'idle':
                        results.append(common and response.status == 200
                                       and result.get('outcome') == 'response'
                                       and result.get('success') is True
                                       and result.get('profile_state') == 0
                                       and result.get('active_nodes') == []
                                       and result.get('failed_nodes') == [])
                    else:
                        results.append(common and response.status == 503
                                       and result.get('outcome') == 'unavailable'
                                       and result.get('success') is False
                                       and result.get('profile_state') is None)
            check('native STATUS responses or explicit unavailable result', all(results))

            # A queued frame may have been produced during STATUS. Allow
            # a few real snapshot periods for the busy flag to clear.
            for _ in range(5):
                data = await snapshot(ws, previous=data.get('timestamp'))
                if expected_observation(data, stage):
                    break
            check('passive observation unchanged and HTTP/WS still available',
                  data.get('read_only') is True and data.get('social_received') is False
                  and expected_observation(data, stage))

    return done()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=EXPECTED)
    args = parser.parse_args()
    try:
        sys.exit(asyncio.run(run(args.stage)))
    except Exception as exc:
        print(f'PROBE FAILED: {exc}', file=sys.stderr)
        sys.exit(1)
