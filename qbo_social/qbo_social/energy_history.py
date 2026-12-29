"""Persistent local energy observations, never a source of current robot state."""
from contextlib import closing
from dataclasses import dataclass
import json
import math
import os
from pathlib import Path
import queue
import sqlite3
import stat
import threading
import time
import uuid

SCHEMA_VERSION = 1
APPLICATION_ID = 0x51424F45  # QBOE, private Qbo energy database
DEFAULT_DB = "~/.local/share/qbo/energy/energy.sqlite3"
DAY_NS = 86_400_000_000_000
QUALITIES = {"VALID", "MISSING", "INVALID", "STALE", "UNAVAILABLE", "AMBIGUOUS", "PARTIAL"}


@dataclass(frozen=True)
class Column:
    group: str
    field: str
    kind: str = "number"


# The stored view is compact and deliberately excludes raw diagnostic text,
# social/context/network information and all private home configuration.
COLUMNS = {
    "battery_voltage_v": Column("battery", "voltage_v"),
    "external_power": Column("battery", "external_power", "bool"),
    "charge_mode": Column("battery", "charge_mode", "int"),
    "power_pc": Column("battery", "power_pc", "bool"),
    "power_qboard": Column("battery", "power_qboard", "bool"),
    "jetson_vdd_in_w": Column("jetson_power", "vdd_in_power_w"),
    "jetson_vdd_in_voltage_v": Column("jetson_power", "vdd_in_voltage_v"),
    "jetson_vdd_in_current_a": Column("jetson_power", "vdd_in_current_a"),
    "cpu_temp_c": Column("jetson_temperature", "cpu_temp_c"),
    "gpu_temp_c": Column("jetson_temperature", "gpu_temp_c"),
    "fan_rpm": Column("jetson_load", "fan_rpm"),
    "cpu_pct": Column("jetson_load", "cpu_pct"),
    "gpu_pct": Column("jetson_load", "gpu_pct"),
    "ram_pct": Column("jetson_load", "ram_pct"),
    "jetson_power_model": Column("jetson_system", "power_model", "text"),
    "jetson_clocks": Column("jetson_system", "jetson_clocks", "bool"),
    "jtop_age_s": Column("jetson_system", "jtop_age_s"),
    "active_profiles_json": Column("profiles", "active_profiles", "profiles"),
    "tracked_profiles_json": Column("profiles", "tracked_profiles", "profiles"),
    "error_profiles_json": Column("profiles", "error_profiles", "profiles"),
    "base_enabled": Column("controllers", "base_enabled", "bool"),
    "imu_enabled": Column("controllers", "imu_enabled", "bool"),
    "battery_enabled": Column("controllers", "battery_enabled", "bool"),
}
NOT_MEASURED = ("battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min")
SOURCE_GROUPS = {spec.group for spec in COLUMNS.values()}
TYPE_SQL = {"number": "REAL", "int": "INTEGER", "bool": "INTEGER", "profiles": "TEXT", "text": "TEXT"}


def compact(value):
    return json.dumps(value, ensure_ascii=False, sort_keys=True, separators=(",", ":"), allow_nan=False)


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _qualified_value(field, kind, stream):
    if stream != "VALID":
        return None, stream
    if not isinstance(field, dict):
        return None, "MISSING"
    quality = field.get("quality")
    if quality != "VALID":
        return None, quality if isinstance(quality, str) and quality in QUALITIES else "INVALID"
    value = field.get("value")
    if kind == "number" and finite(value):
        return value, "VALID"
    if kind == "int" and type(value) is int:
        return value, "VALID"
    if kind == "bool" and type(value) is bool:
        return int(value), "VALID"
    if kind == "text" and isinstance(value, str) and 0 < len(value) <= 64:
        return value, "VALID"
    if kind == "profiles" and isinstance(value, list) and all(
            isinstance(item, str) and item and len(item) <= 64 for item in value):
        if len(set(value)) == len(value):
            return compact(sorted(value)), "VALID"
    return None, "INVALID"


def project_sample(snapshot):
    """Project a World Model snapshot, preserving nulls and field quality."""
    observation_stream = snapshot.get("observation_stream", {})
    stream = observation_stream.get("quality", "MISSING")
    if not isinstance(stream, str) or stream not in QUALITIES:
        stream = "INVALID"
    groups = snapshot.get("groups", {})
    result = {"stream_quality": stream}
    qualities = {}
    sources = {}
    for name, spec in COLUMNS.items():
        group = groups.get(spec.group, {})
        value, quality = _qualified_value(group.get("fields", {}).get(spec.field), spec.kind, stream)
        result[name] = value
        qualities[name] = quality
    for name in NOT_MEASURED:
        result[name] = None
        qualities[name] = "NOT_MEASURED"
    for key in SOURCE_GROUPS:
        group = groups.get(key, {})
        level = group.get("diagnostic_level")
        sources[key] = {
            "diagnostic_level": level if type(level) is int and level in (0, 1, 2, 3) else None,
            "source_stamp_ns": group.get("source_stamp_ns") if type(group.get("source_stamp_ns")) is int else None,
            "age_s": group.get("age_s") if finite(group.get("age_s")) else None,
            "source_age_s": group.get("source_age_s") if finite(group.get("source_age_s")) else None,
        }
    stamp = observation_stream.get("stamp_ns")
    result["observation_stamp_ns"] = stamp if type(stamp) is int and stamp > 0 else None
    result["quality_json"] = compact(qualities)
    result["sources_json"] = compact(sources)
    return result


def transition_key(row):
    quality = json.loads(row["quality_json"])
    fields = ("external_power", "charge_mode", "power_pc", "power_qboard",
              "active_profiles_json", "tracked_profiles_json", "error_profiles_json",
              "battery_voltage_v", "jetson_vdd_in_w", "jetson_power_model", "jetson_clocks",
              "base_enabled", "battery_enabled", "imu_enabled")
    levels = json.loads(row["sources_json"])
    diagnostics = tuple(levels.get(key, {}).get("diagnostic_level") for key in
                        ("battery", "jetson_power", "jetson_temperature", "profiles"))
    # Only quality for varying numerical measurements; voltage/power noise
    # does not create a transition. Preserve zero/False versus unknown.
    return (row["stream_quality"], diagnostics) + tuple(
        (quality[key], row[key] if key not in ("battery_voltage_v", "jetson_vdd_in_w") else None)
        for key in fields
    )


class SamplePolicy:
    def __init__(self, interval_s=10.0):
        self.interval_s = interval_s
        self.last_s = None
        self.last_key = None

    def reason(self, row, now_s):
        if self.last_s is None:
            return "initial"
        elapsed = now_s - self.last_s
        if elapsed < 0:
            return None
        if transition_key(row) != self.last_key and elapsed >= 1.0:
            return "transition"
        return "interval" if elapsed >= self.interval_s else None

    def accepted(self, row, now_s):
        self.last_s = now_s
        self.last_key = transition_key(row)


def _private_path(path):
    path = Path(path).expanduser()
    if path.is_symlink():
        raise ValueError("Database symlink refused")
    path = path.resolve()
    if any((parent / ".git").exists() for parent in path.parents):
        raise ValueError("Energy history must be outside Git worktrees")
    path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    try:
        fd = os.open(path, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    except FileExistsError:
        if not path.is_file() or stat.S_IMODE(path.stat().st_mode) & 0o077:
            raise ValueError("Existing history database must be a private regular file (0600)")
    else:
        os.close(fd)
    return path


def _open_db(path):
    path = _private_path(path)
    db = sqlite3.connect(str(path), timeout=1.0)
    try:
        version = db.execute("PRAGMA user_version").fetchone()[0]
        application = db.execute("PRAGMA application_id").fetchone()[0]
        tables = {r[0] for r in db.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if version == 0 and application == 0 and not tables:
            columns = ",\n".join(f"{key} {TYPE_SQL[spec.kind]}" for key, spec in COLUMNS.items())
            unknown_columns = ",\n".join(f"{key} REAL" for key in NOT_MEASURED)
            db.executescript(f"""
                BEGIN;
                CREATE TABLE sessions(
                    session_id TEXT PRIMARY KEY, kind TEXT NOT NULL,
                    started_utc_ns INTEGER NOT NULL, ended_utc_ns INTEGER,
                    interval_s REAL NOT NULL, retention_days INTEGER NOT NULL);
                CREATE TABLE samples(
                    sample_id INTEGER PRIMARY KEY,
                    session_id TEXT NOT NULL REFERENCES sessions(session_id),
                    recorded_utc_ns INTEGER NOT NULL, elapsed_s REAL NOT NULL,
                    reason TEXT NOT NULL, stream_quality TEXT NOT NULL,
                    observation_stamp_ns INTEGER,
                    {columns},
                    {unknown_columns},
                    quality_json TEXT NOT NULL, sources_json TEXT NOT NULL);
                CREATE INDEX samples_time ON samples(recorded_utc_ns);
                CREATE INDEX samples_session ON samples(session_id, elapsed_s);
                PRAGMA application_id={APPLICATION_ID};
                PRAGMA user_version=1;
                COMMIT;
            """)
        elif version != SCHEMA_VERSION or application != APPLICATION_ID or not {"sessions", "samples"} <= tables:
            raise ValueError("Unsupported energy history schema; no migration attempted")
        expected = {"sample_id", "session_id", "recorded_utc_ns", "elapsed_s", "reason",
                    "stream_quality", "observation_stamp_ns", "quality_json", "sources_json",
                    *COLUMNS, *NOT_MEASURED}
        if {row[1] for row in db.execute("PRAGMA table_info(samples)")} != expected:
            raise ValueError("Energy history columns mismatch")
        if {row[1] for row in db.execute("PRAGMA table_info(sessions)")} != {
            "session_id", "kind", "started_utc_ns", "ended_utc_ns", "interval_s", "retention_days"
        }:
            raise ValueError("Energy history session columns mismatch")
        journal = db.execute("PRAGMA journal_mode=WAL").fetchone()[0]
        if journal.lower() != "wal":
            raise ValueError("SQLite WAL unavailable")
        db.execute("PRAGMA synchronous=FULL")
        db.execute("PRAGMA foreign_keys=ON")
        return db
    except Exception:
        db.close()
        raise


def _prune(db, now_ns, retention_days):
    cutoff = now_ns - retention_days * DAY_NS
    db.execute("DELETE FROM samples WHERE recorded_utc_ns < ?", (cutoff,))
    db.execute("""DELETE FROM sessions WHERE started_utc_ns < ?
                 AND ended_utc_ns IS NOT NULL
                 AND NOT EXISTS (SELECT 1 FROM samples WHERE samples.session_id=sessions.session_id)""",
               (cutoff,))


class EnergyHistoryWriter:
    """One bounded queue, one SQLite-owning worker; submit never performs I/O."""

    def __init__(self, path=DEFAULT_DB, interval_s=10.0, retention_days=90,
                 kind="daily", queue_capacity=64):
        if not finite(interval_s) or not 1 <= interval_s <= 3600:
            raise ValueError("interval_s must be 1..3600")
        if type(retention_days) is not int or not 1 <= retention_days <= 3650:
            raise ValueError("retention_days must be 1..3650")
        if kind not in ("daily", "qualification"):
            raise ValueError("Unknown history session kind")
        if type(queue_capacity) is not int or not 1 <= queue_capacity <= 1024:
            raise ValueError("queue_capacity must be 1..1024")
        self.path = path
        self.interval_s = interval_s
        self.retention_days = retention_days
        self.kind = kind
        self.session_id = uuid.uuid4().hex
        self.started_s = time.monotonic()
        self.started_ns = time.time_ns()
        self.policy = SamplePolicy(interval_s)
        self._queue = queue.Queue(maxsize=queue_capacity)
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._state = "STARTING"
        self._error = None
        self._accepted = self._written = self._dropped = 0
        self._thread = threading.Thread(target=self._run, name="qbo-energy-history", daemon=True)
        self._thread.start()

    def status(self):
        with self._lock:
            return {"state": self._state, "error": self._error, "session_id": self.session_id,
                    "accepted": self._accepted, "written": self._written, "dropped": self._dropped}

    def submit(self, snapshot, observed_s=None, utc_ns=None):
        now_s = time.monotonic() if observed_s is None else observed_s
        now_ns = time.time_ns() if utc_ns is None else utc_ns
        if (not finite(now_s) or now_s < self.started_s
                or type(now_ns) is not int or not 0 < now_ns < 2**63):
            return False
        try:
            row = project_sample(snapshot)
        except (AttributeError, TypeError, ValueError, OverflowError) as exc:
            with self._lock:
                self._error = f"Projection rejected: {type(exc).__name__}"
                self._dropped += 1
            return False
        with self._lock:
            if self._stop.is_set() or self._state in ("FAILED", "CLOSED"):
                return False
            reason = self.policy.reason(row, now_s)
            if reason is None:
                return False
            row.update(session_id=self.session_id, recorded_utc_ns=now_ns,
                       elapsed_s=now_s - self.started_s, reason=reason)
            try:
                self._queue.put_nowait(row)
            except queue.Full:
                self._dropped += 1
                return False
            self.policy.accepted(row, now_s)
            self._accepted += 1
            return True

    def _run(self):
        db = None
        try:
            db = _open_db(self.path)
            with db:
                _prune(db, self.started_ns, self.retention_days)
                db.execute("INSERT INTO sessions VALUES (?, ?, ?, NULL, ?, ?)",
                           (self.session_id, self.kind, self.started_ns, self.interval_s,
                            self.retention_days))
            with self._lock:
                self._state = "RUNNING"
            last_prune_s = time.monotonic()
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                names = tuple(row)
                placeholders = ",".join("?" for _ in names)
                with db:
                    db.execute(f"INSERT INTO samples ({','.join(names)}) VALUES ({placeholders})",
                               tuple(row[name] for name in names))
                    if time.monotonic() - last_prune_s >= 86400:
                        _prune(db, time.time_ns(), self.retention_days)
                        last_prune_s = time.monotonic()
                with self._lock:
                    self._written += 1
            with db:
                db.execute("UPDATE sessions SET ended_utc_ns=? WHERE session_id=?",
                           (time.time_ns(), self.session_id))
            with self._lock:
                self._state = "CLOSED"
        except Exception as exc:
            with self._lock:
                self._state = "FAILED"
                self._error = f"{type(exc).__name__}: {exc}"
                self._dropped += self._accepted - self._written
            # A disk/SQLite failure is local to history; never propagate to ROS.
        finally:
            if db is not None:
                db.close()

    def close(self, timeout=5.0):
        with self._lock:
            self._stop.set()
        self._thread.join(timeout)
        return not self._thread.is_alive() and self.status()["state"] == "CLOSED"


def session_summary(path, session_id):
    """Read from disk without reopening it for writes or changing retention."""
    uri = Path(path).expanduser().resolve().as_uri() + "?mode=ro"
    with closing(sqlite3.connect(uri, uri=True, timeout=1.0)) as db:
        db.row_factory = sqlite3.Row
        session = db.execute("SELECT * FROM sessions WHERE session_id=?", (session_id,)).fetchone()
        if session is None:
            return None
        stats = db.execute("""
            SELECT COUNT(*) AS samples,
                   COUNT(jetson_vdd_in_w) AS valid_jetson_samples,
                   MIN(jetson_vdd_in_w) AS jetson_min_w,
                   MAX(jetson_vdd_in_w) AS jetson_max_w,
                   AVG(jetson_vdd_in_w) AS jetson_sample_mean_w,
                   COUNT(CASE WHEN stream_quality='STALE' AND battery_voltage_v IS NULL
                                   AND jetson_vdd_in_w IS NULL THEN 1 END) AS stale_null_samples,
                   COUNT(CASE WHEN battery_current_a IS NOT NULL OR battery_soc_pct IS NOT NULL
                                   OR robot_total_power_w IS NOT NULL OR remaining_runtime_min IS NOT NULL
                              THEN 1 END) AS invented_samples
            FROM samples WHERE session_id=?
        """, (session_id,)).fetchone()
        profiles = [r[0] for r in db.execute("""SELECT DISTINCT active_profiles_json
                    FROM samples WHERE session_id=? AND active_profiles_json IS NOT NULL
                    ORDER BY active_profiles_json""", (session_id,))]
        reasons = dict(db.execute("SELECT reason, COUNT(*) FROM samples WHERE session_id=? GROUP BY reason",
                                  (session_id,)).fetchall())
        return {**dict(session), **dict(stats), "observed_profile_sets": [json.loads(p) for p in profiles],
                "reasons": reasons}


def recent_session_ids(path, limit=10):
    """List stored session identifiers; no write, prune or database creation."""
    if type(limit) is not int or not 1 <= limit <= 100:
        raise ValueError("limit must be 1..100")
    uri = Path(path).expanduser().resolve().as_uri() + "?mode=ro"
    with closing(sqlite3.connect(uri, uri=True, timeout=1.0)) as db:
        if (db.execute("PRAGMA application_id").fetchone()[0] != APPLICATION_ID
                or db.execute("PRAGMA user_version").fetchone()[0] != SCHEMA_VERSION):
            raise ValueError("Unsupported energy history schema")
        return [row[0] for row in db.execute(
            "SELECT session_id FROM sessions ORDER BY started_utc_ns DESC LIMIT ?", (limit,))]
