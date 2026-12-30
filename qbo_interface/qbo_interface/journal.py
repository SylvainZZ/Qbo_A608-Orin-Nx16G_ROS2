"""Bounded read-only journal: native transitions and optional QBOD schema v1.

No imports of qbo_social, no raw ASR, no ROS clients and no database writer.
"""
from collections import deque
from contextlib import closing, contextmanager
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import stat
import time

DEFAULT_DB = "~/.local/share/qbo/dialogue/dialogue.sqlite3"
APPLICATION_ID = 0x51424F44
RECENT_LIMIT = 120
EXCHANGE_LIMIT = 256
ID = re.compile(r"[0-9a-f]{32}")
CODE = re.compile(r"[A-Za-z0-9_]{1,128}")
CATEGORIES = {
    "WAKE_ACCEPTED": "LISTEN", "HUMAN_RECOGNIZED": "LISTEN",
    "AIML_INTENT": "AIML", "AIML_RESULT": "AIML",
    "SPEECH_INTENT": "TTS", "SPEECH_REQUESTED": "TTS", "SPEECH_RESULT": "TTS",
    "OPEN": "SBE", "WINDOW_OPEN": "SBE", "CLOSE": "SBE", "FOLLOWUP_STATE": "ENERGY",
}
TEXT_EVENTS = ("WAKE_ACCEPTED", "HUMAN_RECOGNIZED", "AIML_INTENT", "SPEECH_INTENT")
MODES = {"NORMAL", "LOW_BATTERY", "CRITICAL", "ENERGY_SAVING", "CHARGING",
         "EXTERNAL_POWER", "INSUFFICIENT_INFORMATION"}
LEVELS = {"OK", "WARN", "ERROR", "STALE", "INVALID"}
# Existing producers, not ROS logger messages or arbitrary diagnostic values.
DIAGNOSTICS = (
    ("LISTEN", "Listen", None, ("qbo_listen",)),
    ("AIML", "AIML", "AIML", ("qbo_aiml: AIML Status",)),
    ("TTS", "Pico TTS", "PicoTTS", ("qbo_tts_pico: TTS Status", "TTS Status")),
    ("ENERGY", "QBoard3", "Qboard_3", ("battery_ctrl: Battery Status", "Battery Status")),
    ("ENERGY", "A608 Power", "orin-nx-16g", ("OrinA608Diag_node: A608 Power", "A608 Power")),
    ("ENERGY", "A608 Temp", "orin-nx-16g", ("OrinA608Diag_node: A608 Temp", "A608 Temp")),
)


def code(value):
    return value if isinstance(value, str) and CODE.fullmatch(value) else None


def identifier(value):
    return value if isinstance(value, str) and ID.fullmatch(value) else None


def number(value):
    try:
        return value if type(value) in (float, int) and math.isfinite(value) else None
    except OverflowError:
        return None


def delay(value):
    return value if type(value) is int and 0 <= value <= 900 else None


def date(ns):
    # Reject known unsynchronised boot timestamps; never present 1970 as today.
    if type(ns) is not int or not 1577836800000000000 <= ns <= time.time_ns() + 300_000_000_000:
        return None
    return datetime.fromtimestamp(ns / 1e9, timezone.utc).isoformat(timespec="milliseconds")


class LiveJournal:
    """Only state transitions, owned by the ROS executor. No private strings."""
    def __init__(self, clock=time.monotonic, utc=time.time_ns):
        self.clock, self.utc = clock, utc
        self.entries = deque(maxlen=RECENT_LIMIT)
        self.signatures = {}
        self.sequence = 0
        self.last_decision = None

    def _record(self, source, category, event, details, transition=None):
        signature = (event, details if transition is None else transition)
        if self.signatures.get(source) == signature:
            return
        self.signatures[source] = signature
        self.sequence += 1
        self.entries.append({"id": "live:" + str(self.sequence), "time": date(self.utc()),
                             "source": source, "category": category, "event": event,
                             "details": details, "exchange_id": None, "has_text": False})

    def observe_diagnostics(self, entries):
        for category, source, hw, names in DIAGNOSTICS:
            matches = [e for e in entries if e.get("name") in names
                       and (hw is None or e.get("hardware_id") == hw)]
            if not matches and source not in self.signatures:
                continue
            if len(matches) != 1 or matches[0].get("duplicate_in_batch"):
                state = "AMBIGUOUS" if matches else "UNAVAILABLE"
            else:
                state = matches[0].get("state")
                state = state if state in LEVELS else "INVALID"
            self._record(source, category, "DIAGNOSTIC", {"state": state})

    def decision(self, msg):
        if msg.source != "system_mode_manager" or msg.event_type != "ENERGY_DECISION_UPDATED":
            return
        raw = msg.payload_json
        if not isinstance(raw, str) or len(raw) > 32768:
            return
        try:
            row = json.loads(raw)
            if (not isinstance(row, dict) or row.get("schema_version") != 1
                    or row.get("observation_only") is not True or row.get("mode") not in MODES):
                return
            details = {"mode": row["mode"], "candidate": code(row.get("candidate_mode")),
                       "reason": code(row.get("mode_reason")),
                       "recommendation": code(row.get("recommendation"))}
        except (ValueError, TypeError, RecursionError):
            return
        self.last_decision = self.clock()
        transition = dict(details)
        observed = row.get("observed")
        if isinstance(observed, dict):
            details["source"] = code(observed.get("source"))
            for key in ("battery_voltage_v", "jetson_vdd_in_w", "jetson_tj_c"):
                if number(observed.get(key)) is not None:
                    details[key] = observed[key]
        # Capture measurements at transitions, never turn changing watts/volts
        # on periodic heartbeats into an unbounded stream of log lines.
        self._record("SBE énergie", "ENERGY", "DECISION", details, transition)

    def snapshot(self):
        if self.last_decision is not None and self.clock() - self.last_decision >= 3.0:
            self._record("SBE énergie", "ENERGY", "DECISION_UNAVAILABLE", {})
        return list(self.entries)


# The stable, versioned subset of the existing writer's schema.
COLUMNS = """event_id,exchange_id,kind,event_type,recorded_utc_ns,turn_id,reply_to,
confidence,reply_class,requested_delay_s,result,intent_id,aiml_reason,applied,
context_json,text IS NOT NULL AS has_text"""
EVENT_FIELDS = {"event_id", "run_id", "exchange_id", "kind", "event_type",
                "recorded_utc_ns", "event_stamp_ns", "turn_id", "reply_to", "text",
                "confidence", "reply_class", "requested_delay_s", "result",
                "intent_id", "aiml_reason", "applied", "context_json",
                "audible_confirmed", "action_executed"}


class JournalUnavailable(Exception):
    pass


@contextmanager
def reader(path):
    """Same private owner/mode gate as writer. Fail closed on missing/schema error."""
    path = Path(path).expanduser()
    if path.is_symlink() or path.parent.is_symlink():
        raise JournalUnavailable()
    try:
        parent, data = path.parent.stat(), path.stat()
        if (not stat.S_ISDIR(parent.st_mode) or not stat.S_ISREG(data.st_mode)
                or parent.st_uid != os.getuid() or data.st_uid != os.getuid()
                or stat.S_IMODE(parent.st_mode) & 0o077 or stat.S_IMODE(data.st_mode) & 0o077):
            raise JournalUnavailable()
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True, timeout=0.5)) as db:
            db.execute("PRAGMA query_only=ON")
            db.execute("PRAGMA trusted_schema=OFF")
            deadline = time.monotonic() + 1.0
            db.set_progress_handler(lambda: int(time.monotonic() > deadline), 1000)
            if (db.execute("PRAGMA application_id").fetchone()[0] != APPLICATION_ID
                    or db.execute("PRAGMA user_version").fetchone()[0] != 1
                    or {r[1] for r in db.execute("PRAGMA table_info(events)")} != EVENT_FIELDS):
                raise JournalUnavailable()
            db.row_factory = sqlite3.Row
            yield db
    except (OSError, sqlite3.Error):
        raise JournalUnavailable() from None


def project(row, reveal=False):
    """Explicit projection: metadata only unless this one exchange was requested."""
    event = row["event_type"]
    exchange = identifier(row["exchange_id"])
    if event not in CATEGORIES or not exchange or type(row["event_id"]) is not int:
        return None
    details = {}
    for key in ("reply_class", "result", "intent_id", "aiml_reason", "kind"):
        if code(row[key]) is not None:
            details[key] = row[key]
    if row["applied"] in (0, 1):
        details["applied"] = bool(row["applied"])
    confidence = number(row["confidence"])
    if confidence is not None and 0 <= confidence <= 1:
        details["confidence"] = confidence
    if delay(row["requested_delay_s"]) is not None:
        details["requested_delay_s"] = row["requested_delay_s"]
    try:
        raw = row["context_json"]
        ctx = json.loads(raw) if isinstance(raw, str) and len(raw) <= 32768 else {}
        if not isinstance(ctx, dict):
            ctx = {}
    except (ValueError, TypeError, RecursionError):
        ctx = {}
    # Historical decision, never interpreted as the current robot state.
    details["decision_context"] = "UNAVAILABLE"
    if ctx.get("decision_fresh") is True and ctx.get("mode") in MODES:
        details["decision_context"] = "QUALIFIED_AT_EVENT"
        details["mode"] = ctx["mode"]
        details["source"] = code(ctx.get("source"))
        for key in ("battery_voltage_v", "jetson_vdd_in_w", "jetson_tj_c"):
            if number(ctx.get(key)) is not None:
                details[key] = ctx[key]
        codes = ctx.get("reason_codes")
        if isinstance(codes, list):
            details["reason_codes"] = [c for c in codes[:32] if code(c)]
    follow = ctx.get("recharge_followup")
    if isinstance(follow, dict):
        episode = identifier(follow.get("episode_id"))
        last_reply = identifier(follow.get("last_reply_exchange_id"))
        pending_reply = identifier(follow.get("reply_exchange_id"))
        if episode and pending_reply == exchange:
            details["episode_id"] = episode
        # AIML result was recorded BEFORE recharge.human_reply(). Only expose
        # scheduling evidence explicitly correlated by the writer, never infer
        # it from the requested linguistic delay or the current countdown.
        if episode and (last_reply == exchange or (row["kind"] == "RECHARGE_FOLLOWUP" and episode == exchange)):
            details["episode_id"] = episode
            details["reply_exchange_id"] = last_reply
            details["followup_state"] = code(follow.get("state"))
            details["followup_reason"] = code(follow.get("reason"))
            for key in ("requested_delay_s", "scheduled_delay_s", "remaining_s"):
                if delay(follow.get(key)) is not None:
                    details["followup_" + key] = follow[key]
    result = {"id": "db:" + str(row["event_id"]), "time": date(row["recorded_utc_ns"]),
              "source": "Mémoire SBE", "category": CATEGORIES[event], "event": event,
              "exchange_id": exchange, "turn_id": identifier(row["turn_id"]),
              "reply_to": identifier(row["reply_to"]), "details": details,
              "has_text": bool(row["has_text"]) and event in TEXT_EVENTS}
    if reveal and result["has_text"]:
        value = row["text"]
        if isinstance(value, str) and 0 < len(value) <= 400 and value.isprintable():
            result["text"] = value
    return result


def read_journal(path=DEFAULT_DB, exchange=None, reveal=False):
    if (exchange is not None and not identifier(exchange)) or (reveal and exchange is None):
        raise ValueError("Invalid exchange")
    # Default query never selects private text, only a presence flag.
    columns = COLUMNS + (", CASE WHEN event_type IN ('WAKE_ACCEPTED','HUMAN_RECOGNIZED',"
                         "'AIML_INTENT','SPEECH_INTENT') THEN text END AS text" if reveal else "")
    limit = EXCHANGE_LIMIT if exchange else RECENT_LIMIT
    with reader(path) as db:
        if exchange:
            rows = db.execute("SELECT " + columns + " FROM events WHERE exchange_id=? "
                              "ORDER BY event_id DESC LIMIT ?", (exchange, limit + 1)).fetchall()
        else:
            rows = db.execute("SELECT " + columns + " FROM events ORDER BY event_id DESC LIMIT ?",
                              (limit + 1,)).fetchall()
    # Insertion order preserves the true exchange sequence even if UTC jumps.
    events = [entry for row in reversed(rows[:limit]) if (entry := project(row, reveal)) is not None]
    return {"events": events, "truncated": len(rows) > limit, "exchange_id": exchange,
            "text_revealed": reveal}
