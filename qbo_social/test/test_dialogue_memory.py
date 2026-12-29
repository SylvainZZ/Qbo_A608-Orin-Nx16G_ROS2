"""SQLite tests use isolated files and synthetic utterances only."""
from pathlib import Path
import tempfile
import time
import sqlite3
import unittest
from unittest.mock import patch

from qbo_social.dialogue_memory import (
    DialogueMemoryWriter, exchange_events, recent_exchanges, energy_context,
    event_row, _open, _prune, _check_path, DAY_NS,
)
from test_dialogue_session import decision


class MemoryTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name) / "dialogue.sqlite3"
        self.exchange = "a"*32
        self.turn = "b"*32

    def writer(self, **kw):
        writer = DialogueMemoryWriter(self.path, **kw)
        self.addCleanup(writer.close)
        return writer

    def event(self, writer, event, **kw):
        return writer.submit(self.exchange, "USER_QUERY", event, **kw)

    def test_persistence_restart_and_metadata_only(self):
        w = self.writer()
        ctx = energy_context(decision(), 123)
        self.assertTrue(self.event(w, "OPEN", context=ctx))
        self.assertTrue(self.event(w, "HUMAN_RECOGNIZED", turn_id=self.turn,
                                   text="Qbo test privé", confidence=.9, context=ctx))
        self.assertTrue(self.event(w, "CLOSE", result="COMPLETED"))
        self.assertTrue(w.close())
        self.assertEqual(w.status()["written"], 3)
        w2 = self.writer()
        self.assertTrue(w2.close())
        self.assertNotEqual(w.run_id, w2.run_id)
        rows = exchange_events(self.path, self.exchange)
        self.assertEqual(len(rows), 3)
        self.assertTrue(rows[1]["has_text"])
        self.assertNotIn("text", rows[1])
        self.assertEqual(exchange_events(self.path, self.exchange, show_text=True)[1]["text"], "Qbo test privé")
        self.assertEqual(recent_exchanges(self.path)[0]["outcome"], "COMPLETED")
        self.assertEqual(recent_exchanges(self.path)[0]["run_state"], "CLOSED")
        self.assertEqual(rows[1]["context"]["decision_stamp_ns"], 123)

    def test_assumed_vs_confirmed(self):
        w = self.writer()
        self.assertTrue(w.submit(self.exchange, "RECHARGE_REQUEST", "AIML_RESULT", turn_id=self.turn,
                                 reply_class="DEFER", requested_delay_s=300, applied=True, result="CONFIRMED"))
        self.assertTrue(w.submit(self.exchange, "RECHARGE_REQUEST", "SPEECH_INTENT",
                                 turn_id="c"*32, reply_to=self.turn, text="Merci"))
        self.assertTrue(w.submit(self.exchange, "RECHARGE_REQUEST", "SPEECH_RESULT",
                                 turn_id="c"*32, result="INDETERMINATE", applied=False))
        self.assertTrue(w.close())
        rows = exchange_events(self.path, self.exchange)
        self.assertEqual(rows[0]["requested_delay_s"], 300)
        self.assertTrue(all(r["action_executed"] == 0 and r["audible_confirmed"] is None for r in rows))

    def test_reject_invalid_ambient_or_unrelated_text(self):
        w = self.writer()
        self.assertFalse(self.event(w, "OPEN", text="ambient"))
        self.assertFalse(self.event(w, "HUMAN_RECOGNIZED", turn_id=self.turn, confidence=.4, text="uncertain"))
        self.assertFalse(self.event(w, "AIML_RESULT", requested_delay_s=901, reply_class="DEFER"))
        self.assertTrue(w.close())
        self.assertEqual(w.status()["dropped"], 3)
        self.assertEqual(recent_exchanges(self.path), [])

    def test_no_current_data_from_memory(self):
        c = energy_context(None, None)
        self.assertFalse(c["decision_fresh"])
        self.assertIsNone(c["world_stamp_ns"])
        row = decision()
        row["observed"]["battery_soc_pct"] = 99
        self.assertFalse(energy_context(row, 123)["decision_fresh"])
        row = decision()
        row["observed"]["private"] = "example"
        row["observation_stamp_ns"] = 88
        row["energy_history_session_id"] = "e"*32
        c = energy_context(row, 123)
        self.assertEqual(c["energy_history_session_id"], "e"*32)
        self.assertEqual(c["observation_stamp_ns"], 88)
        self.assertNotIn("private", c)
        self.assertIsNone(c["battery_soc_pct"])

    def test_retention_on_reopening(self):
        w = self.writer()
        now = time.time_ns()
        self.event(w, "OPEN", utc_ns=now-91*DAY_NS)
        self.event(w, "SPEECH_INTENT", turn_id=self.turn, text="expired", utc_ns=now-91*DAY_NS)
        self.event(w, "CLOSE", result="COMPLETED", utc_ns=now-89*DAY_NS)
        self.assertTrue(w.close())
        w = self.writer()
        self.assertTrue(w.close())
        rows = exchange_events(self.path, self.exchange)
        self.assertEqual([r["event_type"] for r in rows], ["CLOSE"])
        self.assertFalse(recent_exchanges(self.path)[0]["opened"])

    def test_previous_unclean_run_no_invented_end(self):
        w = self.writer()
        self.event(w, "OPEN")
        self.assertTrue(w.close())
        with sqlite3.connect(self.path) as db:
            db.execute("UPDATE runs SET state='RUNNING',ended_utc_ns=NULL")
        w2 = self.writer()
        self.assertTrue(w2.close())
        with sqlite3.connect(self.path) as db:
            r = db.execute("SELECT state,ended_utc_ns FROM runs WHERE run_id=?", (w.run_id,)).fetchone()
        self.assertEqual(r, ("INTERRUPTED", None))
        self.assertIsNone(recent_exchanges(self.path)[0]["outcome"])

    def test_private_modes_and_unknown_schema_refused(self):
        self.path.touch(mode=0o644)
        w = self.writer()
        self.assertFalse(w.close())
        self.assertEqual(w.status()["state"], "FAILED")
        self.path.chmod(0o600)
        with sqlite3.connect(self.path) as db:
            db.execute("CREATE TABLE unrelated(a INTEGER)")
        w2 = self.writer()
        self.assertFalse(w2.close())
        with sqlite3.connect(self.path) as db:
            self.assertEqual(db.execute("SELECT name FROM sqlite_master WHERE type='table'").fetchall(), [("unrelated",)])

    def test_read_only_missing_does_not_create(self):
        with self.assertRaises(FileNotFoundError):
            recent_exchanges(self.path)
        self.assertFalse(self.path.exists())

    def test_one_writer_only(self):
        w = self.writer()
        deadline = time.monotonic()+2
        while w.status()["state"] == "STARTING" and time.monotonic() < deadline:
            time.sleep(.01)
        self.assertEqual(w.status()["state"], "RUNNING")
        w2 = self.writer()
        self.assertFalse(w2.close())
        self.assertEqual(w2.status()["state"], "FAILED")
        self.assertTrue(self.event(w, "OPEN"))
        self.assertTrue(w.close())

    def test_wrong_correlation_rejected(self):
        with self.assertRaises(ValueError):
            event_row(self.exchange, "USER_QUERY", "SPEECH_INTENT", turn_id=self.exchange, text="test")
        with self.assertRaises(ValueError):
            event_row(self.exchange, "USER_QUERY", "SPEECH_INTENT", turn_id=self.turn, reply_to=self.turn, text="test")


if __name__ == "__main__":
    unittest.main()
