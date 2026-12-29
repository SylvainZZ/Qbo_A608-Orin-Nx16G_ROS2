"""C1 isolated replay: simulated diagnostics, actual B1/B2/policy code."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_energy_observations import A3, array, status
from qbo_social.energy_observations import EnergyObservations, EnergyWorldState
from qbo_social.energy_policy import EnergyModePolicy


class Replay:
    def __init__(self):
        self.normalizer = EnergyObservations()
        self.world = EnergyWorldState()
        self.policy = EnergyModePolicy()
        self.last = None

    def send(self, t, battery=None, battery_level=0, message="Battery Controller: Battery OK",
             temp_level=0, omit_groups=(), battery_omit=(), profile=None, controller=None):
        items = []
        for key in A3:
            if key in omit_groups:
                continue
            updates = {"battery": battery, "profiles": profile, "controllers": controller}.get(key)
            item = status(key, updates, level=battery_level if key == "battery"
                          else temp_level if key == "jetson_temperature" else 0,
                          omit=battery_omit if key == "battery" else ())
            if key == "battery":
                item.message = message
            items.append(item)
        stamp = (100 + t) * 1_000_000_000
        self.normalizer.ingest(array(items, 100 + t), float(t), stamp)
        assert self.world.accept(self.normalizer.snapshot(float(t)), stamp, float(t), stamp)
        snapshot = self.world.snapshot(float(t))
        self.last = snapshot
        assert self.policy.accept(snapshot, stamp, float(t), stamp)
        return self.policy.evaluate(float(t))

    def stable(self, t=0, **kwargs):
        for now in range(t, t+6):
            result = self.send(now, **kwargs)
        return result


CHARGE_CC = {"Status": "15", "Charge Mode": "1", "External Power": "True",
             "Charge Mode Description": "Charging (constant current)"}
CHARGE_CV = {"Status": "23", "Charge Mode": "2", "External Power": "True",
             "Charge Mode Description": "Charging (constant voltage)"}
FULL = {"Status": "31", "Charge Mode": "3", "External Power": "True",
        "Charge Mode Description": "Fully charged"}
LOW = dict(battery={"Voltage": "12.10"}, battery_level=1, message="Battery Controller: Low battery")
EMPTY = dict(battery={"Voltage": "11.40"}, battery_level=2, message="Battery Controller: Empty battery")


class ModeTest(unittest.TestCase):
    def assertMode(self, row, mode):
        self.assertEqual(row["mode"], mode, row)
        self.assertFalse(row["action_executed"])
        self.assertFalse(row["intent_published"])
        for key in ("battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min"):
            self.assertIsNone(row["observed"][key])

    def test_bootstrap_armed_idle_with_no_battery_data(self):
        r = Replay()
        p = {"active_profiles_count": "0", "active_profiles": "none",
             "tracked_profiles": "none", "error_profiles": "none",
             "minimal_bootstrap_state": "ARMED", "minimal_bootstrap_id": "a"*32}
        row = r.send(0, profile=p, omit_groups=("battery", "jetson_power", "jetson_temperature", "controllers"))
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertEqual(row["observed"]["minimal_bootstrap"],
                         {"state": "ARMED", "arm_id": "a"*32, "ready": True})
        row = r.send(1, profile={**p, "tracked_profiles": "MINIMAL"})
        self.assertFalse(row["observed"]["minimal_bootstrap"]["ready"])

    def test_dependent_voice_bootstrap_only_after_minimal(self):
        p = {"voice_bootstrap_state": "ARMED", "voice_bootstrap_id": "b"*32}
        row = Replay().send(0, profile=p)
        self.assertTrue(row["observed"]["voice_bootstrap"]["ready"])
        row = Replay().send(0, profile={**p, "active_profiles_count": "0",
            "active_profiles": "none", "tracked_profiles": "none"})
        self.assertFalse(row["observed"]["voice_bootstrap"]["ready"])

    def test_dialogue_bootstrap_requires_stable_energy_and_prefix(self):
        for prefix, profiles, profile in (
            ("input", "MINIMAL, VOICE_OUTPUT", "VOICE_INPUT"),
            ("conversation", "MINIMAL, VOICE_OUTPUT, VOICE_INPUT", "CONVERSATION_ENGINE")
        ):
            with self.subTest(profile=profile):
                p = {"active_profiles": profiles, "tracked_profiles": profiles,
                     "active_profiles_count": str(len(profiles.split(","))),
                     prefix+"_bootstrap_state": "ARMED", prefix+"_bootstrap_id": "c"*32,
                     prefix+"_bootstrap_ready": "True"}
                r = Replay()
                self.assertFalse(r.send(0, profile=p)["observed"][prefix+"_bootstrap"]["ready"])
                self.assertTrue(r.stable(1, profile=p)["observed"][prefix+"_bootstrap"]["ready"])
                self.assertFalse(r.send(7, profile=p, **LOW)["observed"][prefix+"_bootstrap"]["ready"])
                self.assertFalse(Replay().stable(profile={**p, prefix+"_bootstrap_ready": "False"})
                                 ["observed"][prefix+"_bootstrap"]["ready"])
                self.assertFalse(Replay().stable(profile={**p, "tracked_profiles": profiles+", VISION"})
                                 ["observed"][prefix+"_bootstrap"]["ready"])
                self.assertTrue(Replay().stable(profile=p, battery=CHARGE_CC)
                                ["observed"][prefix+"_bootstrap"]["ready"])

    def test_bootstrap_disarmed_or_unqualified_never_ready(self):
        row = Replay().send(0)
        self.assertFalse(row["observed"]["minimal_bootstrap"]["ready"])
        row = Replay().send(0, profile={"minimal_bootstrap_state": "ARMED", "minimal_bootstrap_id": "bad"})
        self.assertFalse(row["observed"]["minimal_bootstrap"]["ready"])

    def test_memory_reference_fresh_and_not_restored_after_expiry(self):
        r = Replay()
        r.send(0)
        snapshot = deepcopy(r.last)
        snapshot["history"] = {"state": "RUNNING", "session_id": "e"*32}
        p = EnergyModePolicy()
        self.assertTrue(p.accept(snapshot, 100_000_000_000, 0., 100_000_000_000))
        row = p.evaluate(0.)
        self.assertEqual(row["world_stamp_ns"], 100_000_000_000)
        self.assertEqual(row["observation_stamp_ns"], snapshot["observation_stream"]["stamp_ns"])
        self.assertEqual(row["energy_history_session_id"], "e"*32)
        row = p.evaluate(10.)
        self.assertIsNone(row["observation_stamp_ns"])
        self.assertIsNone(row["energy_history_session_id"])

    def test_initial_unknown(self):
        self.assertMode(EnergyModePolicy().evaluate(0.), "INSUFFICIENT_INFORMATION")

    def test_nominal_requires_confirmation(self):
        r = Replay()
        first = r.send(0)
        self.assertMode(first, "INSUFFICIENT_INFORMATION")
        self.assertEqual(first["candidate_mode"], "NORMAL")
        self.assertTrue(first["confirmation_pending"])
        for t in range(1, 5):
            self.assertMode(r.send(t), "INSUFFICIENT_INFORMATION")
        self.assertMode(r.send(5), "NORMAL")

    def test_low_immediate(self):
        r = Replay(); r.stable()
        low = r.send(6, **LOW)
        self.assertMode(low, "LOW_BATTERY")
        self.assertEqual(low["recommendation"], "REQUEST_RECHARGE")

    def test_critical_immediate_and_recovery(self):
        r = Replay(); r.stable()
        self.assertMode(r.send(6, **EMPTY), "CRITICAL")
        for t in range(7, 12):
            self.assertMode(r.send(t), "CRITICAL")
        self.assertMode(r.send(12), "NORMAL")

    def test_critical_over_missing_other_group(self):
        result = Replay().send(0, **EMPTY, omit_groups=("jetson_power",))
        self.assertMode(result, "CRITICAL")
        self.assertIn("JETSON_POWER_UNAVAILABLE", result["missing"])

    def test_power_pc_off_not_empty_battery(self):
        row = Replay().send(0, battery={"Status": "33", "Power PC": "False"}, battery_level=2,
                            message="Battery Controller: Power PC Off")
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("PC_POWER_FLAG_OFF_WHILE_SBE_RUNNING", row["contradictions"])
        self.assertNotIn("BATTERY_CONTROLLER_EMPTY", row["critical"])

    def test_bits_mismatch(self):
        row = Replay().send(0, battery={"External Power": "True"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("QBOARD3_STATUS_BITS_MISMATCH", row["contradictions"])

    def test_external_power_alone_not_charging(self):
        row = Replay().send(0, battery={"Status": "39", "External Power": "True"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("BATTERY_MODE_WITH_EXTERNAL_POWER", row["contradictions"])

    def test_charging_without_external_conflict(self):
        row = Replay().send(0, battery={**CHARGE_CC, "Status": "11", "External Power": "False"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("CHARGE_MODE_WITHOUT_EXTERNAL_POWER", row["contradictions"])

    def test_charge_description_mismatch(self):
        row = Replay().send(0, battery={**CHARGE_CC, "Charge Mode Description": "Battery operation"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("CHARGE_DESCRIPTION_MISMATCH", row["contradictions"])

    def test_charge_cc_cv_declared(self):
        for values in (CHARGE_CC, CHARGE_CV):
            row = Replay().stable(battery=values)
            self.assertMode(row, "CHARGING")
            self.assertEqual(row["observed"]["source"], "EXTERNAL_CHARGE_DECLARED")

    def test_full_declared_not_soc(self):
        row = Replay().stable(battery=FULL)
        self.assertMode(row, "EXTERNAL_POWER")
        self.assertEqual(row["observed"]["source"], "EXTERNAL_FULL_DECLARED")

    def test_unknown_charge_code(self):
        row = Replay().send(0, battery={"Status": "3", "Charge Mode": "0",
                                      "Charge Mode Description": "Unknown/invalid charge mode"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("CHARGE_MODE_UNQUALIFIED", row["missing"])

    def test_low_in_charge_monitor_not_request(self):
        row = Replay().send(0, **{**LOW, "battery": {**CHARGE_CC, **LOW["battery"]}})
        self.assertMode(row, "LOW_BATTERY")
        self.assertEqual(row["recommendation"], "MONITOR_DECLARED_CHARGE")

    def test_low_with_full_conflicts(self):
        row = Replay().send(0, **{**LOW, "battery": {**FULL, **LOW["battery"]}})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("LOW_BATTERY_WITH_FULL_DECLARATION", row["contradictions"])

    def test_loss_world_model_and_recovery(self):
        r = Replay(); r.stable()
        row = r.policy.evaluate(8.)
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("WORLD_MODEL_STALE", row["missing"])
        self.assertIsNone(row["observed"]["battery_voltage_v"])
        self.assertMode(r.stable(9), "NORMAL")

    def test_loss_adapter_with_alive_world(self):
        r = Replay(); r.stable()
        snapshot = r.world.snapshot(8.)
        self.assertTrue(r.policy.accept(snapshot, 108_000_000_000, 8., 108_000_000_000))
        self.assertMode(r.policy.evaluate(8.), "INSUFFICIENT_INFORMATION")

    def test_duplicate_and_old_event_do_not_refresh(self):
        r = Replay(); r.stable()
        self.assertFalse(r.policy.accept(r.last, 105_000_000_000, 7., 107_000_000_000))
        self.assertFalse(r.policy.accept(r.last, 104_000_000_000, 7., 107_000_000_000))
        self.assertFalse(r.policy.accept(r.last, 110_000_000_000, 7., 107_000_000_000))
        self.assertMode(r.policy.evaluate(8.), "INSUFFICIENT_INFORMATION")

    def test_repeat_battery_stamp_cannot_confirm(self):
        r = Replay()
        r.send(0)
        for t in range(1, 7):
            snap = deepcopy(r.last)
            # Even if the caller presents fresh-looking heartbeats, same battery
            # source stamp cannot meet the independent-sample condition.
            stamp = (100+t)*1_000_000_000
            self.assertTrue(r.policy.accept(snap, stamp, float(t), stamp))
        row = r.policy.evaluate(6.)
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("OBSERVATIONS_STALE", row["missing"])

    def test_fresh_stream_does_not_restore_old_battery_stamp(self):
        r = Replay(); r.stable()
        snap = deepcopy(r.last)
        snap["observation_stream"]["stamp_ns"] = 109_000_000_000
        self.assertTrue(r.policy.accept(snap, 109_000_000_000, 9., 109_000_000_000))
        row = r.policy.evaluate(9.)
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIsNone(row["observed"]["battery_voltage_v"])

    def test_malformed_snapshot_rejected(self):
        r = Replay(); r.stable()
        malformed = deepcopy(r.last)
        malformed["groups"]["battery"]["fields"]["voltage_v"]["value"] = 88
        self.assertFalse(r.policy.accept(malformed, 106_000_000_000, 6., 106_000_000_000))
        self.assertMode(r.policy.evaluate(8.), "INSUFFICIENT_INFORMATION")

    def test_partial_battery_not_normal(self):
        row = Replay().send(0, battery_omit=("Power PC",))
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIsNone(row["observed"]["power_pc"])

    def test_temp_warning_and_error(self):
        r = Replay(); r.stable()
        self.assertMode(r.send(6, temp_level=1), "ENERGY_SAVING")
        self.assertMode(r.send(7, temp_level=2), "CRITICAL")

    def test_profile_count_conflict(self):
        row = Replay().send(0, profile={"active_profiles_count": "2"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("PROFILE_COUNT_MISMATCH", row["contradictions"])

    def test_disabled_battery_controller(self):
        row = Replay().send(0, controller={"_Controller Battery": "Disabled"})
        self.assertMode(row, "INSUFFICIENT_INFORMATION")
        self.assertIn("CONTROLLER_BATTERY_NOT_CONFIRMED", row["missing"])

    def test_warning_recovery_bounce_resets_confirmation(self):
        r = Replay(); r.stable()
        self.assertMode(r.send(6, **LOW), "LOW_BATTERY")
        self.assertMode(r.send(7), "LOW_BATTERY")
        self.assertMode(r.send(8, **LOW), "LOW_BATTERY")
        for t in range(9, 14):
            self.assertMode(r.send(t), "LOW_BATTERY")
        self.assertMode(r.send(14), "NORMAL")


if __name__ == "__main__":
    unittest.main()
