"""Passive diagnostic cache, independent of ROS and the web transport."""

from collections import OrderedDict
from copy import deepcopy
import math
import re
import time

from .bringup import bringup_snapshot


LEVEL_NAMES = {0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE'}
MAX_ENTRIES = 256


def native_level(raw):
    """Keep unknown numeric levels visible, never coerce them into OK."""
    if isinstance(raw, (bytes, bytearray)) and len(raw) == 1:
        return raw[0]
    if type(raw) is int:
        return raw
    return None


def number(raw, unit=''):
    """Parse a finite measurement, optionally with its expected unit."""
    if not isinstance(raw, str):
        return None
    raw = raw.strip()
    if unit and raw.endswith(unit):
        raw = raw[:-len(unit)].strip()
    if not re.fullmatch(r'[+-]?(?:[0-9]+(?:[.,][0-9]*)?|[.,][0-9]+)(?:[eE][+-]?[0-9]+)?', raw):
        return None
    try:
        value = float(raw.replace(',', '.'))
    except ValueError:
        return None
    return value if math.isfinite(value) else None


def value_of(entry, key):
    """A missing or ambiguous key is unknown, not a previous measurement."""
    if entry is None:
        return None
    matches = [pair['value'] for pair in entry['values'] if pair['key'] == key]
    if len(matches) != 1:
        return None
    value = matches[0]
    return value if value.strip().lower() not in ('', 'n/a', 'unavailable', 'unknown') else None


def boolean(raw):
    """Accept only the explicit true/false strings supplied by producers."""
    if raw is not None:
        return {'true': True, 'false': False}.get(raw.strip().lower())
    return None


class DiagnosticCache:
    """One latest record per (hardware_id, name), owned by the ROS executor.

    Reception age uses a monotonic clock, not the ROS header timestamp.
    The limit bounds the number of identities, not the size of ROS messages.
    """

    def __init__(self, stale_after_s=10.0, clock=time.monotonic):
        if (isinstance(stale_after_s, bool)
                or not isinstance(stale_after_s, (int, float))
                or not math.isfinite(stale_after_s) or stale_after_s <= 0):
            raise ValueError('diagnostic_stale_after_s must be positive and finite')
        self.stale_after_s = float(stale_after_s)
        self.clock = clock
        self.records = OrderedDict()
        self.evictions = 0
        self.batch_id = 0

    def ingest(self, statuses):
        """Copy ROS DiagnosticStatus fields; an array is not a full inventory."""
        received = self.clock()
        self.batch_id += 1
        seen = set()
        for status in statuses:
            key = (status.hardware_id, status.name)
            self.records[key] = (received, {
                # Identity of the received array, not the ROS time or age.
                'batch_id': self.batch_id,
                'duplicate_in_batch': key in seen,
                'hardware_id': status.hardware_id,
                'name': status.name,
                'level': native_level(status.level),
                'message': status.message,
                'values': [{'key': pair.key, 'value': pair.value} for pair in status.values],
            })
            seen.add(key)
            self.records.move_to_end(key)
            if len(self.records) > MAX_ENTRIES:
                self.records.popitem(last=False)
                self.evictions += 1

    def snapshot(self):
        """Return a detached JSON-ready snapshot with age and native severity."""
        now = self.clock()
        entries = []
        groups = {}
        for received, record in self.records.values():
            age = max(0.0, now - received)
            expired = age >= self.stale_after_s
            state = 'STALE' if expired else LEVEL_NAMES.get(record['level'], 'INVALID')
            entry = {
                **deepcopy(record),
                'age_s': round(age, 3),
                'expired': expired,
                'state': state,
            }
            entries.append(entry)
            if entry['hardware_id']:
                groups.setdefault(entry['hardware_id'], set()).add(state)

        # Legacy summary: a fresh fault wins over an expired record; missing
        # and invalid data never imply OK. Detailed entries remain independent.
        nodes = {}
        for hardware_id, states in groups.items():
            for state, level in (
                ('ERROR', 2), ('WARN', 1), ('STALE', 3), ('INVALID', None), ('OK', 0)
            ):
                if state in states:
                    nodes[hardware_id] = level
                    break

        battery, thermal = self._telemetry(entries)
        return {
            'nodes': nodes,
            'diagnostics': {
                'stale_after_s': self.stale_after_s,
                'evictions': self.evictions,
                'entries': entries,
            },
            'bringup': bringup_snapshot(entries),
            'battery': battery,
            'thermal': thermal,
        }

    @staticmethod
    def _telemetry(entries):
        # Known producer contracts only. diagnostic_updater may prefix its
        # task name with the ROS node name and a colon. Reject ambiguity.
        def source(hardware_id, task):
            matches = [
                entry for entry in entries
                if entry['hardware_id'] == hardware_id
                and (entry['name'] == task or entry['name'].endswith(': ' + task))
                and not entry['expired']
            ]
            if len(matches) == 1 and matches[0]['state'] in ('OK', 'WARN', 'ERROR'):
                return matches[0]
            return None

        battery_entry = source('Qboard_3', 'Battery Status')
        temp = source('orin-nx-16g', 'A608 Temp')
        misc = source('orin-nx-16g', 'A608 Fan/RAM/CPU')
        power = source('orin-nx-16g', 'A608 Power')
        return ({
            'voltage': number(value_of(battery_entry, 'Voltage'), 'V'),
            'runtime_min': None,  # Current QBoard3 contract does not publish runtime.
            'charging': (value_of(battery_entry, 'Charge Mode Description')
                         or value_of(battery_entry, 'Charge Mode')),
            'external_power': boolean(value_of(battery_entry, 'External Power')),
            'power_pc': boolean(value_of(battery_entry, 'Power PC')),
            'power_qboard': boolean(value_of(battery_entry, 'Power Qboard')),
        }, {
            'cpu_temp': number(value_of(temp, 'CPU °C'), '°C'),
            'gpu_temp': number(value_of(temp, 'GPU °C'), '°C'),
            'ram_pct': number(value_of(misc, 'RAM %'), '%'),
            'cpu_pct': number(value_of(misc, 'CPU %'), '%'),
            'power_w': number(value_of(power, 'VDD_IN W'), 'W'),
        })
