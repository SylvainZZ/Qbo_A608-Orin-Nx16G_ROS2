"""B2 transport tests; ROS publishers are qualified separately on Qbo."""
from copy import deepcopy
import unittest

from test_energy_observations import A3, array, status
from qbo_social.energy_observations import EnergyObservations, EnergyWorldState


class WorldStateTest(unittest.TestCase):
    def setUp(self):
        cache = EnergyObservations()
        cache.ingest(array([status(key) for key in A3], 100), 0., 100_000_000_000)
        self.payload = cache.snapshot(0.)
        self.world = EnergyWorldState()

    def accept(self, payload=None, stamp=100_000_000_000, now=0., ros=100_000_000_000):
        return self.world.accept(self.payload if payload is None else payload, stamp, now, ros)

    def test_initial_unknown(self):
        result = self.world.snapshot(0.)
        self.assertEqual(result["observation_stream"]["quality"], "MISSING")
        self.assertTrue(result["observation_only"])
        self.assertTrue(all(g["quality"] == "MISSING" for g in result["groups"].values()))

    def test_roundtrip(self):
        self.assertTrue(self.accept())
        result = self.world.snapshot(0.)
        self.assertEqual(result["groups"], self.payload["groups"])
        self.assertEqual(result["observation_stream"]["quality"], "VALID")
        self.assertTrue(result["observation_only"])

    def test_expiry_if_adapter_disappears(self):
        self.assertTrue(self.accept())
        result = self.world.snapshot(3.)
        self.assertEqual(result["observation_stream"]["quality"], "STALE")
        for group in result["groups"].values():
            self.assertEqual(group["quality"], "STALE")
            self.assertTrue(all(field["value"] is None for field in group["fields"].values()))

    def test_age_continues_across_transport(self):
        self.assertTrue(self.accept(ros=100_500_000_000))
        result = self.world.snapshot(1.)
        self.assertEqual(result["groups"]["battery"]["age_s"], 1.5)
        self.assertEqual(result["groups"]["battery"]["source_age_s"], 1.5)
        self.assertEqual(self.world.snapshot(2.5)["groups"]["battery"]["quality"], "STALE")

    def test_jtop_age_continues(self):
        self.assertTrue(self.accept())
        group = self.world.snapshot(2.6)["groups"]["jetson_power"]
        self.assertEqual(group["quality"], "STALE")

    def test_repeated_or_past_events_do_not_refresh(self):
        self.assertTrue(self.accept())
        self.assertFalse(self.accept(now=2.))
        self.assertFalse(self.accept(stamp=99_000_000_000, now=2.))
        self.assertEqual(self.world.snapshot(3.)["observation_stream"]["quality"], "STALE")

    def test_old_future_or_zero_event_rejected(self):
        self.assertFalse(self.accept(ros=104_000_000_000))
        self.assertFalse(self.accept(ros=97_000_000_000))
        self.assertFalse(self.accept(stamp=0))

    def test_malformed_snapshot_fails_closed(self):
        for mutation in ("bad_value", "bad_unit", "missing_group", "missing_age", "bad_schema", "stale_level", "invented_soc"):
            payload = deepcopy(self.payload)
            if mutation == "bad_value":
                payload["groups"]["battery"]["fields"]["voltage_v"]["value"] = True
            elif mutation == "bad_unit":
                payload["groups"]["battery"]["fields"]["voltage_v"]["unit"] = "W"
            elif mutation == "missing_group":
                payload["groups"].pop("profiles")
            elif mutation == "missing_age":
                payload["groups"]["battery"].pop("age_s")
            elif mutation == "bad_schema":
                payload["schema_version"] = 2
            elif mutation == "stale_level":
                payload["groups"]["battery"]["diagnostic_level"] = 3
            else:
                payload["unmeasured"]["battery_soc_pct"] = 88
            with self.subTest(mutation=mutation):
                self.assertFalse(self.accept(payload))
        self.assertEqual(self.world.snapshot(0.)["observation_stream"]["quality"], "MISSING")

    def test_cannot_restore_invalid_field(self):
        cache = EnergyObservations()
        cache.ingest(array([status("battery", omit=("Voltage",))], 100), 0., 100_000_000_000)
        payload = cache.snapshot(0.)
        self.assertTrue(self.accept(payload))
        self.assertIsNone(self.world.snapshot(0.)["groups"]["battery"]["fields"]["voltage_v"]["value"])

    def test_recovery_with_new_snapshot(self):
        self.assertTrue(self.accept())
        self.assertEqual(self.world.snapshot(4.)["observation_stream"]["quality"], "STALE")
        cache = EnergyObservations()
        cache.ingest(array([status(key) for key in A3], 104), 4., 104_000_000_000)
        self.assertTrue(self.accept(cache.snapshot(4.), 104_000_000_000, 4., 104_000_000_000))
        self.assertEqual(self.world.snapshot(4.)["groups"]["battery"]["quality"], "VALID")


if __name__ == "__main__":
    unittest.main()
