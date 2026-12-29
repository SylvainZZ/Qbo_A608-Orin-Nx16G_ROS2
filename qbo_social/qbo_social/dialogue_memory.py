"""Private, append-only D6.4 dialogue journal. Never supplies current state or actions."""
from contextlib import closing
import fcntl
import json
import os
from pathlib import Path
import queue
import re
import sqlite3
import stat
import threading
import time
import uuid

from qbo_social.clients.dialogue_client import CLASSES, ID
from qbo_social.energy_behavior import finite, valid_decision
from qbo_social.energy_history import DAY_NS, compact, _private_path

DEFAULT_DB = "~/.local/share/qbo/dialogue/dialogue.sqlite3"
APPLICATION_ID = 0x51424F44  # QBOD; distinct from energy database
SCHEMA_VERSION = 1
KINDS = set(CLASSES) | {"BATTERY_CRITICAL", "THERMAL_CRITICAL", "ENERGY_TEST", "RECHARGE_FOLLOWUP"}
EVENTS = {"OPEN", "WAKE_ACCEPTED", "HUMAN_RECOGNIZED", "AIML_INTENT", "AIML_RESULT",
          "SPEECH_INTENT", "SPEECH_REQUESTED", "SPEECH_RESULT", "WINDOW_OPEN", "CLOSE", "FOLLOWUP_STATE"}
TEXT_EVENTS = {"WAKE_ACCEPTED", "HUMAN_RECOGNIZED", "SPEECH_INTENT", "AIML_INTENT"}
CODE = re.compile(r"[A-Z0-9_]{1,128}")
PROFILE = re.compile(r"[A-Z0-9_]{1,64}")
SOURCE = {"UNKNOWN", "BATTERY", "EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED"}
UNKNOWN = ("battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min")


def ident(value):
    return isinstance(value, str) and bool(ID.fullmatch(value))


def stamp(value):
    return value if type(value) is int and 0 < value < 2**63 else None


def energy_context(row, decision_stamp_ns):
    """Only copy a fresh qualified manager decision, never the whole world model."""
    decision_stamp_ns = stamp(decision_stamp_ns)
    if not valid_decision(row) or decision_stamp_ns is None:
        return {"decision_fresh": False, "decision_stamp_ns": None, "world_stamp_ns": None,
                "observation_stamp_ns": None, "energy_history_session_id": None}
    obs = row["observed"]
    profiles = obs.get("active_profiles")
    result = {
        "decision_fresh": True, "decision_stamp_ns": decision_stamp_ns,
        "world_stamp_ns": stamp(row.get("world_stamp_ns")),
        "observation_stamp_ns": stamp(row.get("observation_stamp_ns")),
        "energy_history_session_id": row.get("energy_history_session_id") if ident(row.get("energy_history_session_id")) else None,
        "mode": row["mode"], "candidate_mode": row["candidate_mode"],
        "confirmation_pending": row["confirmation_pending"],
        "source": obs.get("source") if obs.get("source") in SOURCE else "UNKNOWN",
        "active_profiles": profiles if isinstance(profiles, list) and len(profiles) <= 16
            and all(isinstance(p, str) and PROFILE.fullmatch(p) for p in profiles) else None,
    }
    for key in ("battery_voltage_v", "jetson_vdd_in_w", "jetson_tj_c"):
        result[key] = obs.get(key) if finite(obs.get(key)) else None
    for key in ("external_power", "power_pc", "power_qboard"):
        result[key] = obs.get(key) if type(obs.get(key)) is bool else None
    for key in ("charge_mode", "battery_diagnostic_level"):
        result[key] = obs.get(key) if type(obs.get(key)) is int else None
    for key in ("reason_codes", "missing", "contradictions", "critical", "warnings"):
        codes = row.get(key)
        result[key] = [c for c in codes if isinstance(c, str) and CODE.fullmatch(c)][:32] if isinstance(codes, list) else []
    result.update({k: None for k in UNKNOWN})
    return result


def event_row(exchange_id, kind, event_type, *, utc_ns=None, turn_id=None, reply_to=None,
              text=None, confidence=None, reply_class=None, requested_delay_s=None,
              result=None, intent_id=None, aiml_reason=None, applied=None,
              event_stamp_ns=None, context=None):
    """Allowlist, including when a fault occurs; never serialize arbitrary ROS payloads."""
    if not ident(exchange_id) or kind not in KINDS or event_type not in EVENTS:
        raise ValueError("Invalid journal identity")
    for value in (turn_id, reply_to):
        if value is not None and (not ident(value) or value == exchange_id):
            raise ValueError("Invalid turn identity")
    if turn_id is not None and turn_id == reply_to:
        raise ValueError("Self-correlated turn")
    if event_type in TEXT_EVENTS and not (event_type == "AIML_INTENT" and text is None):
        limit = 240 if event_type == "SPEECH_INTENT" else 400
        if not isinstance(text, str) or not 0 < len(text) <= limit or not text.isprintable():
            raise ValueError("Invalid recorded utterance")
    elif text is not None:
        raise ValueError("Text unrelated to recorded utterance")
    if event_type in {"HUMAN_RECOGNIZED", "WAKE_ACCEPTED"}:
        if not finite(confidence) or not 0.65 <= confidence <= 1:
            raise ValueError("Invalid ASR confidence")
    elif confidence is not None:
        raise ValueError("Confidence outside ASR")
    if reply_class is not None and (event_type != "AIML_RESULT" or reply_class not in CLASSES.get(kind, ())):
        raise ValueError("Invalid AIML class")
    if requested_delay_s is not None and (reply_class != "DEFER" or type(requested_delay_s) is not int
                                         or not 1 <= requested_delay_s <= 900):
        raise ValueError("Invalid requested delay")
    if result is not None and (not isinstance(result, str) or not CODE.fullmatch(result)):
        raise ValueError("Invalid result")
    for value in (intent_id, aiml_reason):
        if value is not None and (event_type != "AIML_RESULT" or not isinstance(value, str)
                                  or len(value) > 160 or (value and not value.isprintable())):
            raise ValueError("Invalid AIML metadata")
    if applied is not None and (event_type not in {"AIML_RESULT", "SPEECH_RESULT"} or type(applied) is not bool):
        raise ValueError("Invalid application flag")
    now = time.time_ns() if utc_ns is None else utc_ns
    if stamp(now) is None:
        raise ValueError("Invalid UTC timestamp")
    if context is not None and not isinstance(context, dict):
        raise ValueError("Invalid context")
    return dict(exchange_id=exchange_id, kind=kind, event_type=event_type,
                recorded_utc_ns=now, event_stamp_ns=stamp(event_stamp_ns), turn_id=turn_id,
                reply_to=reply_to, text=text, confidence=confidence, reply_class=reply_class,
                requested_delay_s=requested_delay_s, result=result, intent_id=intent_id,
                aiml_reason=aiml_reason, applied=None if applied is None else int(applied),
                context_json=compact(context or {"decision_fresh": False}),
                # Service outcome is distinct from physically audible sound and charge.
                audible_confirmed=None, action_executed=0)


FIELDS = tuple(event_row("a"*32, "USER_QUERY", "OPEN", utc_ns=1))
SQL = """
    CREATE TABLE runs(
        run_id TEXT PRIMARY KEY, started_utc_ns INTEGER NOT NULL,
        ended_utc_ns INTEGER, state TEXT NOT NULL, retention_days INTEGER NOT NULL);
    CREATE TABLE events(
        event_id INTEGER PRIMARY KEY, run_id TEXT NOT NULL REFERENCES runs(run_id),
        exchange_id TEXT NOT NULL, kind TEXT NOT NULL, event_type TEXT NOT NULL,
        recorded_utc_ns INTEGER NOT NULL, event_stamp_ns INTEGER,
        turn_id TEXT, reply_to TEXT, text TEXT, confidence REAL, reply_class TEXT,
        requested_delay_s INTEGER, result TEXT, intent_id TEXT, aiml_reason TEXT,
        applied INTEGER, context_json TEXT NOT NULL,
        audible_confirmed INTEGER CHECK(audible_confirmed IS NULL),
        action_executed INTEGER NOT NULL CHECK(action_executed=0));
    CREATE INDEX events_exchange ON events(exchange_id,event_id);
    CREATE INDEX events_time ON events(recorded_utc_ns);
    CREATE INDEX events_run ON events(run_id,event_id);
"""


def _check_path(path, create):
    path = Path(path).expanduser()
    if path.is_symlink() or path.parent.is_symlink():
        raise ValueError("Dialogue database symlink refused")
    if create:
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    directory = path.parent.stat()
    if not stat.S_ISDIR(directory.st_mode) or directory.st_uid != os.getuid() or stat.S_IMODE(directory.st_mode) & 0o077:
        raise ValueError("Dialogue database directory must be private (0700)")
    if create:
        path = _private_path(path)
    else:
        path = path.resolve()
    data = path.stat()
    if not stat.S_ISREG(data.st_mode) or data.st_uid != os.getuid() or stat.S_IMODE(data.st_mode) & 0o077:
        raise ValueError("Dialogue database must be private (0600)")
    return path


def _validate_schema(db):
    if (db.execute("PRAGMA application_id").fetchone()[0] != APPLICATION_ID
            or db.execute("PRAGMA user_version").fetchone()[0] != SCHEMA_VERSION):
        raise ValueError("Unknown dialogue memory schema")
    if {r[1] for r in db.execute("PRAGMA table_info(events)")} != {"event_id", "run_id", *FIELDS}:
        raise ValueError("Dialogue event schema mismatch")
    if {r[1] for r in db.execute("PRAGMA table_info(runs)")} != {
            "run_id", "started_utc_ns", "ended_utc_ns", "state", "retention_days"}:
        raise ValueError("Dialogue run schema mismatch")


def _open(path):
    db = sqlite3.connect(str(path), timeout=1.0)
    try:
        version = db.execute("PRAGMA user_version").fetchone()[0]
        app = db.execute("PRAGMA application_id").fetchone()[0]
        tables = db.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall()
        if version == app == 0 and not tables:
            db.executescript("BEGIN;" + SQL + f"PRAGMA application_id={APPLICATION_ID};"
                             f"PRAGMA user_version={SCHEMA_VERSION};COMMIT;")
        _validate_schema(db)
        if db.execute("PRAGMA journal_mode=WAL").fetchone()[0].lower() != "wal":
            raise ValueError("WAL unavailable")
        db.execute("PRAGMA synchronous=FULL")
        db.execute("PRAGMA foreign_keys=ON")
        db.execute("PRAGMA secure_delete=ON")
        return db
    except Exception:
        db.close()
        raise


def _prune(db, now_ns, retention_days):
    cutoff = now_ns - retention_days * DAY_NS
    # Retention is applied to utterance/event time, not the last conversation date.
    db.execute("DELETE FROM events WHERE recorded_utc_ns < ?", (cutoff,))
    db.execute("""DELETE FROM runs WHERE started_utc_ns < ? AND state!='RUNNING'
               AND NOT EXISTS (SELECT 1 FROM events WHERE events.run_id=runs.run_id)""", (cutoff,))


class DialogueMemoryWriter:
    """Single SQLite worker. Bounded queue. Storage failure never stops dialogue."""
    def __init__(self, path=DEFAULT_DB, retention_days=90, queue_capacity=128):
        if type(retention_days) is not int or not 1 <= retention_days <= 90:
            raise ValueError("Dialogue retention must be 1..90 days")
        if type(queue_capacity) is not int or not 1 <= queue_capacity <= 1024:
            raise ValueError("Invalid queue capacity")
        self.path, self.retention_days = path, retention_days
        self.run_id = uuid.uuid4().hex
        self.started_ns = time.time_ns()
        self._queue = queue.Queue(maxsize=queue_capacity)
        self._lock, self._stop = threading.Lock(), threading.Event()
        self._state, self._error = "STARTING", None
        self._accepted = self._written = self._dropped = 0
        self._thread = threading.Thread(target=self._run, name="qbo-dialogue-memory", daemon=True)
        self._thread.start()

    def status(self):
        with self._lock:
            return dict(state=self._state, error=self._error, run_id=self.run_id,
                        retention_days=self.retention_days, accepted=self._accepted,
                        written=self._written, dropped=self._dropped)

    def submit(self, exchange_id, kind, event_type, **kwargs):
        try:
            row = event_row(exchange_id, kind, event_type, **kwargs)
        except Exception as exc:
            with self._lock:
                self._error = "EVENT_REJECTED:" + type(exc).__name__
                self._dropped += 1
            return False
        with self._lock:
            if self._stop.is_set() or self._state in ("FAILED", "CLOSED"):
                self._dropped += 1
                return False
            try:
                self._queue.put_nowait(row)
            except queue.Full:
                self._dropped += 1
                self._error = "QUEUE_FULL"
                return False
            self._accepted += 1
            return True

    def _run(self):
        db = fd = None
        try:
            path = _check_path(self.path, create=True)
            fd = os.open(str(path) + ".lock", os.O_CREAT | os.O_RDWR | os.O_NOFOLLOW, 0o600)
            lock_stat = os.fstat(fd)
            if (not stat.S_ISREG(lock_stat.st_mode) or lock_stat.st_uid != os.getuid()
                    or stat.S_IMODE(lock_stat.st_mode) & 0o077):
                raise ValueError("Unsafe lock file")
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            db = _open(path)
            with db:
                # A crash is not a clean shutdown. Do not invent its time.
                db.execute("UPDATE runs SET state='INTERRUPTED' WHERE state='RUNNING'")
                _prune(db, time.time_ns(), self.retention_days)
                db.execute("INSERT INTO runs VALUES (?, ?, NULL, 'RUNNING', ?)",
                           (self.run_id, self.started_ns, self.retention_days))
            db.execute("PRAGMA wal_checkpoint(TRUNCATE)")
            with self._lock:
                self._state = "RUNNING"
            last_prune = time.monotonic()
            names = ",".join(FIELDS)
            placeholders = ",".join("?" for _ in FIELDS)
            while not self._stop.is_set() or not self._queue.empty():
                try:
                    row = self._queue.get(timeout=0.1)
                except queue.Empty:
                    row = None
                if row is not None:
                    with db:
                        db.execute(f"INSERT INTO events(run_id,{names}) VALUES (?,{placeholders})",
                                   (self.run_id, *(row[k] for k in FIELDS)))
                    with self._lock:
                        self._written += 1
                # Run even if Qbo has not spoken for days.
                if time.monotonic() - last_prune >= 3600:
                    with db:
                        _prune(db, time.time_ns(), self.retention_days)
                    db.execute("PRAGMA wal_checkpoint(TRUNCATE)")
                    last_prune = time.monotonic()
            with db:
                db.execute("UPDATE runs SET ended_utc_ns=?, state='CLOSED' WHERE run_id=?",
                           (time.time_ns(), self.run_id))
            db.execute("PRAGMA wal_checkpoint(TRUNCATE)")
            with self._lock:
                self._state = "CLOSED"
        except Exception as exc:
            with self._lock:
                self._state, self._error = "FAILED", type(exc).__name__
                self._dropped += self._accepted - self._written
            # Never include paths, private utterances or SQL parameters in logs.
        finally:
            if db is not None:
                db.close()
            if fd is not None:
                os.close(fd)

    def close(self, timeout=5.0):
        with self._lock:
            self._stop.set()
        self._thread.join(timeout)
        return not self._thread.is_alive() and self.status()["state"] == "CLOSED"


def _reader(path):
    p = _check_path(path, create=False)
    db = sqlite3.connect(p.as_uri() + "?mode=ro", uri=True, timeout=1.0)
    try:
        _validate_schema(db)
        db.row_factory = sqlite3.Row
        return db
    except Exception:
        db.close()
        raise


def recent_exchanges(path=DEFAULT_DB, limit=10):
    if type(limit) is not int or not 1 <= limit <= 100:
        raise ValueError("limit must be 1..100")
    with closing(_reader(path)) as db:
        return [dict(row) for row in db.execute("""
            SELECT e.exchange_id,e.kind,e.run_id,r.state AS run_state,
                MIN(e.recorded_utc_ns) AS first_utc_ns,MAX(e.recorded_utc_ns) AS last_utc_ns,
                COUNT(*) AS events,MAX(CASE WHEN e.event_type='OPEN' THEN 1 ELSE 0 END) AS opened,
                MAX(CASE WHEN e.event_type='CLOSE' THEN e.result END) AS outcome
            FROM events e JOIN runs r USING(run_id) GROUP BY e.exchange_id,e.kind,e.run_id
            ORDER BY MAX(e.event_id) DESC LIMIT ?""", (limit,))]


def exchange_events(path, exchange_id, *, show_text=False):
    if not ident(exchange_id):
        raise ValueError("Invalid exchange ID")
    # Default callers do not even read the transcript column.
    names = [c for c in FIELDS if show_text or c != "text"]
    with closing(_reader(path)) as db:
        rows = [dict(row) for row in db.execute(
            "SELECT event_id,run_id," + ",".join(names) + ",text IS NOT NULL AS has_text "
            "FROM events WHERE exchange_id=? ORDER BY event_id", (exchange_id,))]
    for row in rows:
        row["context"] = json.loads(row.pop("context_json"))
    return rows
