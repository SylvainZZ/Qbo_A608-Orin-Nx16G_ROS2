"""Read and validate a local HA inventory snapshot; no ROS or network."""
from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json

from .execution_policy import DOMAIN_BY_CLASS, SENSOR_CLASSES
from .reference import entity_id

_UNITS = {
    "temperature": {"°C", "°F", "K"},
    "power": {"W", "kW", "MW"},
    "energy": {"Wh", "kWh", "MWh", "J", "kJ", "MJ", "GJ"},
    "battery": {"%"},
}
_SNAPSHOT_MAX_BYTES = 64 * 1024 * 1024


class SnapshotError(ValueError):
    """Fixed diagnostic codes only."""


@dataclass
class Snapshot:
    entities: dict = field(repr=False)
    time_status: str
    age_hours: int | None


def unique_json(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise SnapshotError("DUPLICATE_JSON_KEY")
        result[key] = value
    return result


def require(condition, code):
    if not condition:
        raise SnapshotError(code)


def parse_snapshot(text, now=None):
    """Validate the structure produced by ha_entities_sync._write_json.

    A valid snapshot may still be filtered, incomplete or stale. In particular,
    an absent ID is NOT evidence that an entity has been deleted from HA.
    """
    now = now or datetime.now(timezone.utc)
    try:
        data = json.loads(text, object_pairs_hook=unique_json)
    except SnapshotError:
        raise
    except Exception:
        raise SnapshotError("SNAPSHOT_INVALID_JSON") from None
    require(isinstance(data, dict), "SNAPSHOT_SCHEMA_INVALID")
    domains = data.get("domains")
    require(isinstance(domains, dict), "SNAPSHOT_SCHEMA_INVALID")
    require(type(data.get("total_domains")) is int and data["total_domains"] == len(domains),
            "SNAPSHOT_DOMAIN_COUNT_MISMATCH")
    entities = {}
    for domain, group in domains.items():
        require(isinstance(group, dict), "SNAPSHOT_GROUP_INVALID")
        rows = group.get("entities")
        require(isinstance(rows, list) and type(group.get("count")) is int
                and group["count"] == len(rows), "SNAPSHOT_GROUP_COUNT_MISMATCH")
        for row in rows:
            require(isinstance(row, dict), "SNAPSHOT_ROW_INVALID")
            target = row.get("entity_id")
            require(entity_id(target) and target.split(".", 1)[0] == domain,
                    "SNAPSHOT_ENTITY_INVALID")
            require(target not in entities, "SNAPSHOT_DUPLICATE_ENTITY")
            entities[target] = row
    require(type(data.get("total_entities")) is int and data["total_entities"] == len(entities),
            "SNAPSHOT_ENTITY_COUNT_MISMATCH")

    age_hours = None
    try:
        stamp = data["generated_at"]
        require(isinstance(stamp, str), "SNAPSHOT_TIME_INVALID")
        created = datetime.fromisoformat(stamp.replace("Z", "+00:00"))
        require(created.tzinfo is not None, "SNAPSHOT_TIME_INVALID")
        elapsed = (now - created).total_seconds()
        if elapsed < 0:
            time_status = "FUTURE_OR_CLOCK_SKEW"
        else:
            time_status = "RECORDED_EXPORT_TIME"
            age_hours = int(elapsed // 3600)
    except (KeyError, ValueError, TypeError, OverflowError):
        time_status = "EXPORT_TIME_UNKNOWN"
    return Snapshot(entities, time_status, age_hours)


def read_snapshot(resource, relative="knowledge/ha_entities.json"):
    try:
        path = resource(relative)
        # Bound the read, not only the reported file size.
        with path.open("rb") as stream:
            raw = stream.read(_SNAPSHOT_MAX_BYTES + 1)
        require(len(raw) <= _SNAPSHOT_MAX_BYTES, "SNAPSHOT_TOO_LARGE")
        return parse_snapshot(raw.decode("utf-8")), "AVAILABLE"
    except FileNotFoundError:
        return None, "NOT_AVAILABLE"
    except SnapshotError as exc:
        return None, str(exc)
    except Exception:
        return None, "SNAPSHOT_UNREADABLE"


def class_evidence(domain, alias_kind, row):
    """Describe metadata; never infer specialized sensors from names/units."""
    attrs = row.get("attributes")
    attrs = attrs if isinstance(attrs, dict) else {}
    if domain not in set(DOMAIN_BY_CLASS.values()):
        return None, "UNSUPPORTED_DOMAIN", "NOT_APPLICABLE"
    if domain != "sensor":
        if alias_kind and alias_kind != domain:
            return None, "ALIAS_CLASS_CONFLICT", "NOT_APPLICABLE"
        return domain, "DOMAIN_ONLY", "NOT_APPLICABLE"
    ha_kind = attrs.get("device_class")
    known_kind = ha_kind if isinstance(ha_kind, str) and ha_kind in SENSOR_CLASSES - {"sensor"} else None
    if alias_kind in SENSOR_CLASSES - {"sensor"}:
        if known_kind and known_kind != alias_kind:
            return None, "ALIAS_CLASS_CONFLICT", "NOT_QUALIFIED"
        if known_kind != alias_kind:
            return None, "SPECIALIZED_CLASS_UNVERIFIED", "NOT_QUALIFIED"
    kind = known_kind or "sensor"
    if not known_kind:
        return kind, "GENERIC_SENSOR_ONLY", "NOT_APPLICABLE"
    unit = attrs.get("unit_of_measurement")
    unit_status = ("DECLARED_UNIT_HINT" if isinstance(unit, str) and unit in _UNITS[known_kind]
                   else "UNIT_MISSING" if unit is None or unit == "" else "UNIT_REVIEW")
    return kind, "HA_DEVICE_CLASS_HINT", unit_status


