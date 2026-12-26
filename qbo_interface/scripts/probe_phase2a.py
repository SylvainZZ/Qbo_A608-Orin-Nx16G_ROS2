#!/usr/bin/env python3
"""Exercise the actual ROS diagnostic subscription and read-only WebSocket.

Synthetic data ONLY. Run exclusively with the standalone interface in
ROS_DOMAIN_ID=77 and ROS_LOCALHOST_ONLY=1, on Qbo. Never start a profile.
"""

import asyncio
import os
import sys
import time

from aiohttp import ClientSession, ClientTimeout
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node


BASE = 'http://127.0.0.1:8080'
TOPIC = '/diagnostics'
INTERFACE = ('qbo_interface_web', '/')
PROBE = ('qbo_interface_phase2a_probe', '/')
EXPECTED = {INTERFACE, PROBE}


def guard_environment():
    if os.environ.get('ROS_DOMAIN_ID') != '77' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise RuntimeError('Use ROS_DOMAIN_ID=77 and ROS_LOCALHOST_ONLY=1, standalone interface only')


def graph_ready(node):
    # Reject any unexpected participant, not just known SBE node names.
    found = node.get_node_names_and_namespaces()
    nodes = set(found)
    if len(found) != len(nodes):
        raise RuntimeError('Duplicate ROS node names; refusing synthetic publication')
    if nodes - EXPECTED:
        raise RuntimeError(f'Unexpected ROS nodes: {nodes - EXPECTED}')
    subscribers = {
        (info.node_name, info.node_namespace)
        for info in node.get_subscriptions_info_by_topic(TOPIC)
    }
    publishers = {
        (info.node_name, info.node_namespace)
        for info in node.get_publishers_info_by_topic(TOPIC)
    }
    if subscribers - {INTERFACE} or publishers - {PROBE}:
        raise RuntimeError('Unexpected /diagnostics endpoint; refusing synthetic publication')
    return nodes == EXPECTED and subscribers == {INTERFACE} and publishers == {PROBE}


def status(hw, name, level, **values):
    return DiagnosticStatus(
        hardware_id=hw, name=name, level=level,
        message='SYNTHETIC phase 2A test — not real hardware',
        values=[KeyValue(key=k, value=v) for k, v in values.items()],
    )


def base(level):
    return status('Qboard_1', 'probe: Base Status', level)


def sensors():
    return status('Qboard_1', 'probe: Sensors Status', DiagnosticStatus.OK)


def battery(level, **values):
    return status('Qboard_3', 'probe: Battery Status', level, **values)


def entry(snapshot, hw, name):
    return next((e for e in snapshot['diagnostics']['entries']
                 if e['hardware_id'] == hw and e['name'] == name), {})


async def until(ws, predicate, timeout=6.0):
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('No matching diagnostic snapshot')
        snapshot = await ws.receive_json(timeout=remaining)
        if snapshot.get('type') != 'snapshot':
            continue
        if snapshot.get('read_only') is not True:
            raise RuntimeError('Interface is not read-only; aborting')
        if predicate(snapshot):
            return snapshot


async def run(node):
    checks = []

    def check(label, condition):
        if not condition:
            raise RuntimeError(f'FAIL: {label}')
        checks.append(label)
        print(f'OK: {label}', flush=True)

    publisher = node.create_publisher(DiagnosticArray, TOPIC, 10)
    deadline = time.monotonic() + 8.0
    while not graph_ready(node) or publisher.get_subscription_count() != 1:
        if time.monotonic() >= deadline:
            raise RuntimeError('Standalone interface not discovered in domain 77')
        await asyncio.sleep(.2)
    check('isolated ROS graph and diagnostic endpoints', True)

    def publish(*statuses):
        if not graph_ready(node) or publisher.get_subscription_count() != 1:
            raise RuntimeError('ROS graph changed; refusing synthetic publication')
        message = DiagnosticArray(status=list(statuses))
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)

    def task(data, name):
        return entry(data, 'Qboard_1', 'probe: ' + name)

    async with ClientSession(timeout=ClientTimeout(total=10)) as client:
        async with client.ws_connect(BASE + '/ws') as ws:
            initial = await until(ws, lambda s: True)
            check('empty initial diagnostics, no SBE and read-only',
                  initial['diagnostics']['entries'] == [] and initial['nodes'] == {}
                  and initial['social_received'] is False
                  and initial['battery']['voltage'] is None)
            stale = initial['diagnostics']['stale_after_s']
            if stale != 10.0:
                raise RuntimeError('This protocol expects the default 10.0 s freshness setting')

            publish(
                base(DiagnosticStatus.ERROR), sensors(),
                battery(DiagnosticStatus.WARN, Voltage='12.74',
                        **{'Charge Mode Description': 'Battery operation',
                           'External Power': 'False', 'Power PC': 'True',
                           'Power Qboard': 'True'}),
                status('orin-nx-16g', 'probe: A608 Temp', DiagnosticStatus.OK,
                       **{'CPU °C': '42.5', 'GPU °C': '40.1'}),
            )
            snap = await until(ws, lambda s: len(s['diagnostics']['entries']) == 4)
            check('two independent Qboard_1 tasks',
                  task(snap, 'Base Status').get('state') == 'ERROR'
                  and task(snap, 'Sensors Status').get('state') == 'OK')
            check('fresh ERROR survives later OK on same hardware',
                  snap['nodes'].get('Qboard_1') == 2)
            check('native telemetry and battery flags',
                  snap['battery']['voltage'] == 12.74
                  and snap['battery']['runtime_min'] is None
                  and snap['battery']['external_power'] is False
                  and snap['battery']['power_pc'] is True
                  and snap['battery']['power_qboard'] is True
                  and snap['thermal']['cpu_temp'] == 42.5)

            publish(sensors(), battery(DiagnosticStatus.WARN, Voltage='n/a'),
                    status('orin-nx-16g', 'probe: A608 Temp', DiagnosticStatus.OK,
                           **{'GPU °C': '40.2'}))
            snap = await until(ws, lambda s: s['thermal']['gpu_temp'] == 40.2)
            check('invalid or omitted values replace old measurements',
                  snap['battery']['voltage'] is None
                  and snap['thermal']['cpu_temp'] is None)
            check('partial diagnostic array does not delete other tasks',
                  task(snap, 'Base Status').get('state') == 'ERROR')

            publish(base(DiagnosticStatus.WARN),
                    battery(DiagnosticStatus.OK, Voltage='12.80'))
            snap = await until(ws, lambda s: s['nodes'].get('Qboard_1') == 1
                               and s['battery']['voltage'] == 12.8)
            check('fresh WARN and recovered measurement', True)

            # Refresh only Sensors midway through the age window, never Base.
            await until(ws, lambda s: task(s, 'Base Status').get('age_s', 0) >= 5,
                        timeout=10)
            publish(sensors())
            snap = await until(ws, lambda s: task(s, 'Base Status').get('expired') is True,
                               timeout=15)
            check('independent STALE with native WARN preserved',
                  task(snap, 'Base Status').get('level') == 1
                  and task(snap, 'Base Status').get('state') == 'STALE'
                  and task(snap, 'Sensors Status').get('state') == 'OK'
                  and snap['nodes'].get('Qboard_1') == 3)
            check('expired telemetry cleared without a new message',
                  snap['battery']['voltage'] is None
                  and snap['thermal']['gpu_temp'] is None)

            publish(battery(DiagnosticStatus.STALE, Voltage='99'))
            snap = await until(ws, lambda s: entry(s, 'Qboard_3', 'probe: Battery Status')
                               .get('level') == 3)
            battery_diag = entry(snap, 'Qboard_3', 'probe: Battery Status')
            check('producer STALE distinct from local expiration',
                  battery_diag['expired'] is False and battery_diag['state'] == 'STALE'
                  and snap['battery']['voltage'] is None)

            publish(base(DiagnosticStatus.OK), sensors(),
                    battery(DiagnosticStatus.OK, Voltage='12.81'))
            snap = await until(ws, lambda s: s['nodes'].get('Qboard_1') == 0
                               and s['battery']['voltage'] == 12.81)
            check('recovery without interface restart', True)
            check('no SBE and no diagnostic eviction', not snap['social_received']
                  and snap['diagnostics']['evictions'] == 0)

    print(f'SUMMARY: {len(checks)}/13 checks passed', flush=True)
    return 0 if len(checks) == 13 else 1


def main():
    guard_environment()
    rclpy.init()
    node = None
    try:
        node = Node(PROBE[0])
        return asyncio.run(run(node))
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as exc:
        print(f'PROBE FAILED: {exc}', file=sys.stderr)
        sys.exit(1)
