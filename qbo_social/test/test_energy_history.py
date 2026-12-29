"""Portable B3 tests using simulated World Model snapshots and real SQLite."""
from copy import deepcopy
from pathlib import Path
import json
import os
import sqlite3
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from test_energy_observations import A3, array, status
from qbo_social.energy_observations import EnergyObservations, EnergyWorldState
from qbo_social import energy_history as history


def snapshot():
    cache = EnergyObservations()
    cache.ingest(array([status(key) for key in A3], 100), 0., 100_000_000_000)
    world = EnergyWorldState()
    assert world.accept(cache.snapshot(0.), 100_000_000_000, 0., 100_000_000_000)
    return world.snapshot(0.)


class HistoryTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.path = Path(self.temp.name) / "energy.sqlite3"
        self.snap = snapshot()
        self.writers = []

    def tearDown(self):
        for writer in self.writers:
            writer.close()
        self.temp.cleanup()

    def writer(self, **kwargs):
        writer = history.EnergyHistoryWriter(self.path, kind="qualification", **kwargs)
        self.writers.append(writer)
        return writer

    def submit(self, writer, delta=0, snap=None, utc_ns=None):
        return writer.submit(self.snap if snap is None else snap,
                             writer.started_s + delta, utc_ns)

    def test_projection_real_contract(self):
        row = history.project_sample(self.snap)
        self.assertEqual(row["battery_voltage_v"], 12.9)
        self.assertEqual(row["external_power"], 0)
        self.assertEqual(row["jetson_vdd_in_w"], 6.8)
        self.assertEqual(row["active_profiles_json"], '["MINIMAL"]')
        self.assertEqual(row["jetson_power_model"], "MAXN")
        self.assertEqual(row["jetson_clocks"], 0)
        self.assertEqual(row["error_profiles_json"], "[]")
        self.assertTrue(all(row[key] is None for key in history.NOT_MEASURED))

    def test_missing_and_false_distinguished(self):
        self.snap["groups"]["battery"]["fields"]["external_power"]["quality"] = "MISSING"
        row = history.project_sample(self.snap)
        self.assertIsNone(row["external_power"])
        self.assertEqual(json.loads(row["quality_json"])["external_power"], "MISSING")

    def test_stale_stream_never_stores_old_values(self):
        self.snap["observation_stream"]["quality"] = "STALE"
        row = history.project_sample(self.snap)
        self.assertIsNone(row["battery_voltage_v"])
        self.assertIsNone(row["jetson_vdd_in_w"])
        self.assertIsNone(row["active_profiles_json"])
        self.assertEqual(json.loads(row["quality_json"])["battery_voltage_v"], "STALE")

    def test_unmeasured_never_imported(self):
        self.snap["unmeasured"]["battery_soc_pct"] = 80
        row = history.project_sample(self.snap)
        self.assertIsNone(row["battery_soc_pct"])
        self.assertEqual(json.loads(row["quality_json"])["battery_soc_pct"], "NOT_MEASURED")

    def test_policy_cadence_and_transition(self):
        policy = history.SamplePolicy(10.)
        row = history.project_sample(self.snap)
        self.assertEqual(policy.reason(row, 0.), "initial")
        policy.accepted(row, 0.)
        noisy = deepcopy(row)
        noisy["jetson_vdd_in_w"] = 7.0
        self.assertIsNone(policy.reason(noisy, 1.))
        self.assertEqual(policy.reason(noisy, 10.), "interval")
        changed = deepcopy(row)
        changed["external_power"] = 1
        self.assertIsNone(policy.reason(changed, .5))
        self.assertEqual(policy.reason(changed, 1.), "transition")

    def test_policy_change_of_profile_and_quality(self):
        policy = history.SamplePolicy(10.)
        row = history.project_sample(self.snap)
        policy.accepted(row, 0.)
        changed = deepcopy(row)
        changed["active_profiles_json"] = '["MINIMAL","VISION"]'
        self.assertEqual(policy.reason(changed, 2.), "transition")
        changed = deepcopy(row)
        changed["stream_quality"] = "STALE"
        self.assertEqual(policy.reason(changed, 2.), "transition")

    def test_real_sqlite_persists_sessions(self):
        first = self.writer()
        self.assertTrue(self.submit(first))
        self.assertFalse(self.submit(first, 1))
        self.assertTrue(self.submit(first, 10))
        self.assertTrue(first.close())
        first_summary = history.session_summary(self.path, first.session_id)
        self.assertEqual(first_summary["samples"], 2)
        self.assertEqual(first_summary["jetson_sample_mean_w"], 6.8)
        self.assertIsNotNone(first_summary["ended_utc_ns"])
        second = self.writer()
        self.assertTrue(self.submit(second))
        self.assertTrue(second.close())
        self.assertNotEqual(first.session_id, second.session_id)
        self.assertEqual(history.session_summary(self.path, second.session_id)["samples"], 1)
        self.assertEqual(history.session_summary(self.path, first.session_id), first_summary)
        self.assertEqual(os.stat(self.path).st_mode & 0o777, 0o600)

    def test_stale_row_is_stored_as_null(self):
        writer = self.writer()
        self.assertTrue(self.submit(writer))
        stale = deepcopy(self.snap)
        stale["observation_stream"]["quality"] = "STALE"
        self.assertTrue(self.submit(writer, 2, stale))
        self.assertTrue(writer.close())
        result = history.session_summary(self.path, writer.session_id)
        self.assertEqual(result["stale_null_samples"], 1)
        self.assertEqual(result["valid_jetson_samples"], 1)
        self.assertEqual(result["invented_samples"], 0)

    def test_retention(self):
        first = self.writer(retention_days=90)
        self.assertTrue(self.submit(first, utc_ns=time.time_ns()-91*history.DAY_NS))
        self.assertTrue(first.close())
        self.assertEqual(history.session_summary(self.path, first.session_id)["samples"], 1)
        second = self.writer(retention_days=90)
        self.assertTrue(self.submit(second))
        self.assertTrue(second.close())
        self.assertEqual(history.session_summary(self.path, first.session_id)["samples"], 0)
        self.assertEqual(history.session_summary(self.path, second.session_id)["samples"], 1)

    def test_foreign_database_is_not_modified(self):
        with sqlite3.connect(self.path) as db:
            db.execute("CREATE TABLE unrelated(value TEXT)")
            db.execute("INSERT INTO unrelated VALUES ('keep')")
        self.path.chmod(0o600)
        writer = self.writer()
        self.assertFalse(writer.close())
        self.assertEqual(writer.status()["state"], "FAILED")
        with sqlite3.connect(self.path) as db:
            self.assertEqual(db.execute("SELECT value FROM unrelated").fetchone()[0], "keep")
            self.assertEqual(db.execute("PRAGMA user_version").fetchone()[0], 0)

    def test_insecure_file_refused(self):
        self.path.touch()
        self.path.chmod(0o644)
        writer = self.writer()
        self.assertFalse(writer.close())
        self.assertEqual(writer.status()["state"], "FAILED")
        self.assertEqual(self.path.stat().st_mode & 0o777, 0o644)

    def test_refuse_git_worktree(self):
        (self.path.parent / ".git").mkdir()
        writer = self.writer()
        self.assertFalse(writer.close())
        self.assertIn("outside Git", writer.status()["error"])
        self.assertFalse(self.path.exists())

    def test_bounded_queue_does_not_block_submit(self):
        release = threading.Event()
        real_open = history._open_db

        def slow_open(path):
            if not release.wait(5):
                raise RuntimeError("test timed out")
            return real_open(path)

        with patch.object(history, "_open_db", side_effect=slow_open):
            writer = self.writer(queue_capacity=1)
            try:
                self.assertTrue(self.submit(writer))
                self.assertFalse(self.submit(writer, 11))
                self.assertEqual(writer.status()["dropped"], 1)
            finally:
                release.set()
            self.assertTrue(writer.close())
            self.assertEqual(writer.status()["written"], 1)

    def test_worker_failure_isolated(self):
        with patch.object(history, "_open_db", side_effect=sqlite3.OperationalError("disk unavailable")):
            writer = self.writer()
            self.assertFalse(writer.close())
            self.assertEqual(writer.status()["state"], "FAILED")
            self.assertFalse(self.submit(writer))
        self.assertEqual(history.project_sample(self.snap)["battery_voltage_v"], 12.9)

    def test_read_only_listing(self):
        with self.assertRaises(sqlite3.OperationalError):
            history.recent_session_ids(self.path)
        self.assertFalse(self.path.exists())
        writer = self.writer()
        self.assertTrue(self.submit(writer))
        self.assertTrue(writer.close())
        self.assertEqual(history.recent_session_ids(self.path), [writer.session_id])

    def test_bad_snapshot_projection_isolated(self):
        writer = self.writer()
        self.assertFalse(self.submit(writer, snap={"groups": None}))
        self.assertTrue(self.submit(writer))
        self.assertTrue(writer.close())
        self.assertEqual(writer.status()["dropped"], 1)
        self.assertEqual(writer.status()["written"], 1)

    def test_invalid_configuration(self):
        with self.assertRaises(ValueError):
            history.EnergyHistoryWriter(self.path, interval_s=0)
        with self.assertRaises(ValueError):
            history.EnergyHistoryWriter(self.path, retention_days=0)
        with self.assertRaises(ValueError):
            history.EnergyHistoryWriter(self.path, kind="unknown")


if __name__ == "__main__":
    unittest.main()
