"""D2 behavior replay using actual C1 decisions, no ROS or hardware."""
from copy import deepcopy
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_energy_policy import Replay, LOW, EMPTY, CHARGE_CC, FULL
from qbo_social.energy_behavior import EnergyBehavior
from qbo_social.energy_policy import EnergyModePolicy


class Chain:
    def __init__(self, grace=15.0, cooldown=120.0):
        self.replay = Replay()
        self.behavior = EnergyBehavior(grace, cooldown)

    def send(self, t, **kwargs):
        row = self.replay.send(t, **kwargs)
        stamp = (100+t)*1_000_000_000
        assert self.behavior.accept(row, stamp, float(t), stamp)
        return self.behavior.evaluate(float(t))

    def stable(self, t=0, **kwargs):
        for now in range(t, t+6):
            result = self.send(now, **kwargs)
        return result


class BehaviorTest(unittest.TestCase):
    def assertPassive(self, result, mode, proposal=None):
        state, intent = result
        self.assertEqual(state["mode"], mode, state)
        for key in ("executable", "action_executed", "speech_allowed"):
            self.assertIs(state[key], False)
        self.assertIs(state["observation_only"], True)
        if proposal is None:
            self.assertIsNone(intent)
        else:
            self.assertIsNotNone(intent)
            self.assertEqual(intent["intent_type"], proposal)
            for key in ("executable", "action_executed", "speech_allowed"):
                self.assertIs(intent[key], False)

    def test_initial_unknown_grace_then_once(self):
        behavior = EnergyBehavior()
        first = behavior.evaluate(0.)
        self.assertPassive(first, "INSUFFICIENT_INFORMATION")
        self.assertEqual(first[0]["disposition"], "STARTUP_OR_LOSS_GRACE")
        self.assertPassive(behavior.evaluate(14.9), "INSUFFICIENT_INFORMATION")
        self.assertPassive(behavior.evaluate(15.), "INSUFFICIENT_INFORMATION", "ENERGY_VERIFY_OBSERVATIONS")
        self.assertPassive(behavior.evaluate(400.), "INSUFFICIENT_INFORMATION")

    def test_normal_no_proposal(self):
        chain = Chain()
        self.assertPassive(chain.stable(), "NORMAL")
        self.assertPassive(chain.send(6), "NORMAL")

    def test_low_immediate_once(self):
        chain = Chain(); chain.stable()
        result = chain.send(6, **LOW)
        self.assertPassive(result, "LOW_BATTERY", "ENERGY_REQUEST_RECHARGE")
        self.assertPassive(chain.send(7, **LOW), "LOW_BATTERY")

    def test_critical_immediate_escalation(self):
        chain = Chain(); chain.stable()
        self.assertPassive(chain.send(6, **LOW), "LOW_BATTERY", "ENERGY_REQUEST_RECHARGE")
        self.assertPassive(chain.send(7, **EMPTY), "CRITICAL", "ENERGY_OPERATOR_ATTENTION")
        self.assertPassive(chain.send(8, **EMPTY), "CRITICAL")

    def test_critical_new_episode_bypasses_cooldown(self):
        chain = Chain(); chain.stable()
        self.assertPassive(chain.send(6, **EMPTY), "CRITICAL", "ENERGY_OPERATOR_ATTENTION")
        self.assertPassive(chain.stable(7), "NORMAL")
        self.assertPassive(chain.send(13, **EMPTY), "CRITICAL", "ENERGY_OPERATOR_ATTENTION")

    def test_noncritical_recurrence_cooldown(self):
        chain = Chain(cooldown=10.); chain.stable()
        self.assertPassive(chain.send(6, **LOW), "LOW_BATTERY", "ENERGY_REQUEST_RECHARGE")
        chain.stable(7)
        result = chain.send(13, **LOW)
        self.assertPassive(result, "LOW_BATTERY")
        self.assertEqual(result[0]["disposition"], "COOLDOWN")
        chain.send(14, **LOW)
        chain.send(15, **LOW)
        self.assertPassive(chain.send(16, **LOW), "LOW_BATTERY", "ENERGY_REQUEST_RECHARGE")

    def test_recovery_pending_no_new_proposal(self):
        chain = Chain(); chain.stable()
        chain.send(6, **EMPTY)
        row = chain.send(7)
        self.assertPassive(row, "CRITICAL")
        self.assertEqual(row[0]["disposition"], "CONFIRMATION_PENDING")

    def test_manager_disappears_no_stale_low_proposal(self):
        chain = Chain(); chain.stable()
        chain.send(6, **LOW)
        result = chain.behavior.evaluate(9.)
        self.assertPassive(result, "INSUFFICIENT_INFORMATION")
        self.assertEqual(result[0]["reason"], "DECISION_STALE")
        self.assertFalse(result[0]["decision_fresh"])
        self.assertPassive(chain.behavior.evaluate(24.), "INSUFFICIENT_INFORMATION",
                           "ENERGY_VERIFY_OBSERVATIONS")

    def test_low_while_charge_monitor(self):
        chain = Chain()
        row = chain.send(0, **{**LOW, "battery": {**CHARGE_CC, **LOW["battery"]}})
        self.assertPassive(row, "LOW_BATTERY")
        self.assertEqual(row[0]["disposition"], "MONITORING")

    def test_charging_and_full_no_speech(self):
        for battery, mode in ((CHARGE_CC, "CHARGING"), (FULL, "EXTERNAL_POWER")):
            self.assertPassive(Chain().stable(battery=battery), mode)

    def test_temperature_warn_proposes_economy(self):
        chain = Chain(); chain.stable()
        self.assertPassive(chain.send(6, temp_level=1), "ENERGY_SAVING",
                           "ENERGY_SAVING_RECOMMENDATION")

    def test_contradiction_grace_not_recharge(self):
        chain = Chain(grace=2.); chain.stable()
        result = chain.send(6, battery={"External Power": "True"})
        self.assertPassive(result, "INSUFFICIENT_INFORMATION")
        self.assertPassive(chain.send(7, battery={"External Power": "True"}), "INSUFFICIENT_INFORMATION")
        self.assertPassive(chain.send(8, battery={"External Power": "True"}),
                           "INSUFFICIENT_INFORMATION", "ENERGY_VERIFY_OBSERVATIONS")

    def test_duplicate_old_future_and_malformed_rejected(self):
        r = Replay(); row = r.stable()
        behavior = EnergyBehavior()
        self.assertTrue(behavior.accept(row, 105_000_000_000, 5., 105_000_000_000))
        self.assertFalse(behavior.accept(row, 105_000_000_000, 6., 106_000_000_000))
        self.assertFalse(behavior.accept(row, 104_000_000_000, 6., 106_000_000_000))
        self.assertFalse(behavior.accept(row, 110_000_000_000, 6., 106_000_000_000))
        self.assertFalse(behavior.accept(row, 106_000_000_000, 10., 110_000_000_000))
        bad = deepcopy(row); bad["recommendation"] = "REQUEST_RECHARGE"
        self.assertFalse(behavior.accept(bad, 106_000_000_000, 6., 106_000_000_000))
        self.assertPassive(behavior.evaluate(8.), "INSUFFICIENT_INFORMATION")

    def test_reject_executable_or_invented_fact(self):
        row = EnergyModePolicy().evaluate(0.)
        for change in ({"action_executed": True}, {"intent_published": True}, {"observation_only": False}):
            self.assertFalse(EnergyBehavior().accept({**row, **change}, 100_000_000_000, 0., 100_000_000_000))
        row["observed"]["battery_soc_pct"] = 100
        self.assertFalse(EnergyBehavior().accept(row, 100_000_000_000, 0., 100_000_000_000))


if __name__ == "__main__":
    unittest.main()
