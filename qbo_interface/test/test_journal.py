"""Private read-only SQLite and live journal tests; no ROS or SBE required."""
from pathlib import Path
from types import SimpleNamespace
import json
import sqlite3
import tempfile
import time
import unittest

from aiohttp.test_utils import TestClient, TestServer

from qbo_interface.journal import (
    LiveJournal, JournalUnavailable, read_journal, RECENT_LIMIT, EXCHANGE_LIMIT,
)
from qbo_interface.web_server import DashboardWeb

EXCHANGE = "a" * 32
OTHER = "b" * 32
EPISODE = "c" * 32
PRIVATE = "<script>private utterance</script>"
# Mirror QBOD v1 writer schema, not a production database.
SQL = """
PRAGMA application_id=0x51424F44;
PRAGMA user_version=1;
CREATE TABLE events (
event_id INTEGER PRIMARY KEY, run_id TEXT, exchange_id TEXT, kind TEXT, event_type TEXT,
recorded_utc_ns INTEGER, event_stamp_ns INTEGER, turn_id TEXT, reply_to TEXT, text TEXT,
confidence REAL, reply_class TEXT, requested_delay_s INTEGER, result TEXT, intent_id TEXT,
aiml_reason TEXT, applied INTEGER, context_json TEXT, audible_confirmed INTEGER, action_executed INTEGER);
"""


def make_db(path):
    path.parent.mkdir(mode=0o700, exist_ok=True)
    with sqlite3.connect(path) as db:
        db.executescript(SQL)
    path.chmod(0o600)
    return path


def add(path, event, exchange=EXCHANGE, **fields):
    data = dict(run_id="d"*32, exchange_id=exchange, kind="RECHARGE_REQUEST", event_type=event,
                recorded_utc_ns=time.time_ns(), context_json="{}", action_executed=0)
    data.update(fields)
    with sqlite3.connect(path) as db:
        db.execute("INSERT INTO events (" + ",".join(data) + ") VALUES (" +
                   ",".join("?" for _ in data) + ")", tuple(data.values()))


def sample(path):
    add(path, "HUMAN_RECOGNIZED", text=PRIVATE, confidence=.83, turn_id="e"*32)
    add(path, "AIML_RESULT", reply_class="DEFER", requested_delay_s=60, intent_id="RECHARGE_REQUEST",
        result="CONFIRMED", applied=1, context_json=json.dumps({"recharge_followup": {
            "episode_id": EPISODE, "last_reply_exchange_id": OTHER, "scheduled_delay_s": 300}}))
    add(path, "SPEECH_INTENT", text="Robot response", context_json=json.dumps({
        "decision_fresh": True, "mode": "LOW_BATTERY", "battery_voltage_v": 12.1,
        "jetson_vdd_in_w": 7.0, "private_unrelated": PRIVATE, "recharge_followup": {
            "episode_id": EPISODE, "last_reply_exchange_id": EXCHANGE, "state": "WAITING",
            "requested_delay_s": 60, "scheduled_delay_s": 60, "remaining_s": 58}}))
    add(path, "SPEECH_RESULT", result="CONFIRMED", applied=1)
    add(path, "HUMAN_RECOGNIZED", OTHER, text="Different private conversation", confidence=.9)


class TestReader(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = make_db(Path(temp.name) / "private" / "dialogue.sqlite3")
        sample(self.path)

    def test_metadata_only_and_explicit_one_exchange(self):
        original = self.path.read_bytes()
        for result in (read_journal(self.path), read_journal(self.path, EXCHANGE)):
            self.assertNotIn(PRIVATE, json.dumps(result))
            self.assertTrue(all("text" not in row for row in result["events"]))
        data = read_journal(self.path, EXCHANGE, True)
        self.assertEqual(len(data["events"]), 4)
        self.assertEqual(data["events"][0]["text"], PRIVATE)
        self.assertNotIn("Different private conversation", json.dumps(data))
        self.assertEqual(original, self.path.read_bytes())

    def test_delay_is_evidence_not_aiml_request(self):
        events = read_journal(self.path, EXCHANGE)["events"]
        aiml, speech = events[1:3]
        self.assertEqual(aiml["details"]["requested_delay_s"], 60)
        self.assertNotIn("followup_scheduled_delay_s", aiml["details"])
        self.assertEqual(speech["details"]["followup_scheduled_delay_s"], 60)
        self.assertEqual(speech["details"]["reply_exchange_id"], EXCHANGE)
        self.assertEqual(speech["details"]["mode"], "LOW_BATTERY")
        self.assertNotIn("private_unrelated", speech["details"])

    def test_episode_and_unrelated_text(self):
        add(self.path, "FOLLOWUP_STATE", EPISODE, kind="RECHARGE_FOLLOWUP", text=PRIVATE,
            context_json=json.dumps({"recharge_followup": {"episode_id": EPISODE,
                "last_reply_exchange_id": EXCHANGE, "scheduled_delay_s": 60}}))
        event = read_journal(self.path, EPISODE, True)["events"][0]
        self.assertFalse(event["has_text"])
        self.assertNotIn("text", event)
        self.assertEqual(event["details"]["followup_scheduled_delay_s"], 60)

    def test_missing_or_unsafe_storage_is_not_created_or_read(self):
        missing = self.path.with_name("missing.sqlite3")
        with self.assertRaises(JournalUnavailable):
            read_journal(missing)
        self.assertFalse(missing.exists())
        self.path.chmod(0o644)
        with self.assertRaises(JournalUnavailable):
            read_journal(self.path)
        self.path.chmod(0o600)
        link = self.path.with_name("link")
        link.symlink_to(self.path)
        with self.assertRaises(JournalUnavailable):
            read_journal(link)
        self.path.parent.chmod(0o755)
        with self.assertRaises(JournalUnavailable):
            read_journal(self.path)

    def test_wrong_schema_and_invalid_exchange(self):
        for exchange, reveal in [("../private", True), (None, True), ("a"*32+"'", False)]:
            with self.assertRaises(ValueError):
                read_journal(self.path, exchange, reveal)
        with sqlite3.connect(self.path) as db:
            db.execute("PRAGMA user_version=2")
        with self.assertRaises(JournalUnavailable):
            read_journal(self.path)

    def test_bounded_order_and_clock_discontinuity(self):
        with sqlite3.connect(self.path) as db:
            db.executemany("INSERT INTO events (exchange_id, kind, event_type, recorded_utc_ns, context_json) "
                           "VALUES (?, 'USER_QUERY', 'OPEN', ?, '{}')",
                           [(EXCHANGE, 51179787904)] * (EXCHANGE_LIMIT + 10))
        recent = read_journal(self.path)
        events = read_journal(self.path, EXCHANGE)
        self.assertEqual(len(recent["events"]), RECENT_LIMIT)
        self.assertEqual(len(events["events"]), EXCHANGE_LIMIT)
        self.assertTrue(recent["truncated"] and events["truncated"])
        self.assertIsNone(events["events"][-1]["time"])
        ids = [int(e["id"].split(":")[1]) for e in events["events"]]
        self.assertEqual(ids, sorted(ids))

    def test_live_sqlite_wal_writer_read_only(self):
        with sqlite3.connect(self.path) as db:
            db.execute("PRAGMA journal_mode=WAL")
            db.execute("INSERT INTO events (exchange_id,kind,event_type,recorded_utc_ns,context_json) "
                       "VALUES (?, 'USER_QUERY', 'OPEN', ?, '{}')", (OTHER, time.time_ns()))
            db.commit()
            self.assertEqual(read_journal(self.path, OTHER)["events"][-1]["event"], "OPEN")
            self.assertEqual(db.execute("SELECT COUNT(*) FROM events").fetchone()[0], 6)


class TestLive(unittest.TestCase):
    def test_transitions_only_no_raw_values_and_no_sbe_needed(self):
        log = LiveJournal()
        entry = {"hardware_id": "audio-source", "name": "qbo_listen", "state": "OK",
                 "message": PRIVATE, "values": [{"key": "text", "value": PRIVATE}]}
        log.observe_diagnostics([entry])
        log.observe_diagnostics([entry])
        self.assertEqual(len(log.snapshot()), 1)
        log.observe_diagnostics([{**entry, "state": "ERROR"}])
        log.observe_diagnostics([])
        self.assertEqual([e["details"]["state"] for e in log.snapshot()], ["OK", "ERROR", "UNAVAILABLE"])
        self.assertNotIn(PRIVATE, json.dumps(log.snapshot()))

    def test_energy_transition_and_expiry(self):
        now = [0.0]
        log = LiveJournal(clock=lambda: now[0])
        event = SimpleNamespace(source="system_mode_manager", event_type="ENERGY_DECISION_UPDATED",
                                 payload_json=json.dumps({"schema_version": 1, "observation_only": True,
                                 "mode": "NORMAL", "candidate_mode": "NORMAL", "mode_reason": "COHERENT",
                                 "recommendation": "MONITOR", "text": PRIVATE}))
        log.decision(event)
        payload = json.loads(event.payload_json)
        payload["observed"] = {"battery_voltage_v": 12.5, "jetson_vdd_in_w": 7.1}
        event.payload_json = json.dumps(payload)
        log.decision(event)
        self.assertEqual(len(log.snapshot()), 1)
        now[0] = 4
        self.assertEqual(log.snapshot()[-1]["event"], "DECISION_UNAVAILABLE")
        log.decision(event)
        self.assertEqual(log.snapshot()[-1]["event"], "DECISION")
        self.assertEqual(log.snapshot()[-1]["details"]["jetson_vdd_in_w"], 7.1)
        self.assertNotIn(PRIVATE, json.dumps(log.snapshot()))
        event.source = "other"
        log.decision(event)
        self.assertEqual(len(log.snapshot()), 3)

    def test_ambiguity_and_bounded_ring(self):
        log = LiveJournal()
        row = {"name": "qbo_listen", "state": "OK"}
        log.observe_diagnostics([row, row])
        self.assertEqual(log.snapshot()[-1]["details"]["state"], "AMBIGUOUS")
        for i in range(RECENT_LIMIT + 20):
            log.observe_diagnostics([{**row, "state": "OK" if i % 2 else "WARN"}])
        self.assertEqual(len(log.snapshot()), RECENT_LIMIT)


class TestLocal(unittest.IsolatedAsyncioTestCase):
    async def test_private_history_refused_in_local_mode(self):
        static = Path(__file__).resolve().parents[1] / "static"
        dashboard = DashboardWeb(static, {"type": "snapshot", "journal_live": []})
        async with TestClient(TestServer(dashboard.app)) as client:
            response = await client.post("/api/journal/read", json={"recent": True})
            self.assertEqual(response.status, 401)
            self.assertEqual((await client.get("/")).status, 200)
