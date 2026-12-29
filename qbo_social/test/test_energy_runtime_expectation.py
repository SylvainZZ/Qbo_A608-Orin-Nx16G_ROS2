"""Runtime expectation checks, pure simulated decisions (not robot results)."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_social.energy_runtime_check import NOMINAL_SOURCES, nominal_decision, nominal_behavior, dialogue_ready, followup_idle, readiness_counts


def decision(mode):
    return {"mode": mode, "candidate_mode": mode, "confirmation_pending": False,
            "observed": {"source": NOMINAL_SOURCES.get(mode), "active_profiles": ["MINIMAL"]},
            "missing": [], "contradictions": [], "critical": [], "warnings": []}


class RuntimeExpectationTest(unittest.TestCase):
    def test_modes_and_sources(self):
        for mode in NOMINAL_SOURCES:
            with self.subTest(mode=mode):
                self.assertTrue(nominal_decision(decision(mode), {mode}))
                self.assertTrue(nominal_decision(decision(mode), set(NOMINAL_SOURCES)))
                self.assertFalse(nominal_decision(decision(mode), set(NOMINAL_SOURCES) - {mode}))

    def test_wrong_source_and_other_profiles_refused(self):
        row = decision("CHARGING")
        row["observed"]["source"] = "BATTERY"
        self.assertFalse(nominal_decision(row, set(NOMINAL_SOURCES)))
        row = decision("NORMAL")
        row["observed"]["active_profiles"].append("VISION")
        self.assertFalse(nominal_decision(row, set(NOMINAL_SOURCES)))

    def test_four_dialogue_profiles(self):
        row = decision("NORMAL")
        profiles = ("MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE")
        row["observed"]["active_profiles"] = list(profiles)
        self.assertTrue(nominal_decision(row, {"NORMAL"}, profiles))
        self.assertFalse(nominal_decision(row, {"NORMAL"}))
        row["observed"]["active_profiles"].append("NAVIGATION")
        self.assertFalse(nominal_decision(row, {"NORMAL"}, profiles))

    def test_dialogue_functionality_not_launch_only(self):
        row = decision("CHARGING")
        self.assertFalse(dialogue_ready(row))
        row["observed"]["functional_readiness"] = {
            "VOICE_OUTPUT": True, "VOICE_INPUT": True, "CONVERSATION_ENGINE": False}
        self.assertFalse(dialogue_ready(row))
        row["observed"]["functional_readiness"]["CONVERSATION_ENGINE"] = True
        self.assertTrue(dialogue_ready(row))

    def test_readiness_details_and_followup_idle(self):
        row = decision("CHARGING")
        row["observed"]["functional_readiness"] = {"VOICE_OUTPUT": True, "VOICE_INPUT": False}
        counts = readiness_counts([row, decision("NORMAL")])
        self.assertEqual(counts["VOICE_OUTPUT"], {"READY": 1, "UNKNOWN": 1})
        self.assertEqual(counts["VOICE_INPUT"], {"NOT_READY": 1, "UNKNOWN": 1})
        from qbo_social.recharge_followup import RechargeFollowup
        state = RechargeFollowup().state(0)
        self.assertTrue(followup_idle(state))
        for bad in (None, {}, {**state, "state": "DUE"}, {**state, "episode_id": "x"},
                    {**state, "pending_announcement_id": "x"}, {**state, "action_executed": True}):
            self.assertFalse(followup_idle(bad))

    def test_confirmation_and_faults_not_nominal(self):
        for key, value in (("confirmation_pending", True), ("missing", ["MISSING"]),
                           ("warnings", ["WARN"]), ("critical", ["CRITICAL"]),
                           ("contradictions", ["CONTRADICTION"])):
            row = decision("NORMAL")
            row[key] = value
            self.assertFalse(nominal_decision(row, set(NOMINAL_SOURCES)))

    def test_unknown_not_nominal(self):
        self.assertFalse(nominal_decision(decision("INSUFFICIENT_INFORMATION"), set(NOMINAL_SOURCES)))

    def test_behavior_fresh_and_stable(self):
        for mode in NOMINAL_SOURCES:
            row = {"mode": mode, "candidate_mode": mode, "decision_fresh": True}
            self.assertTrue(nominal_behavior(row, set(NOMINAL_SOURCES)))
            self.assertFalse(nominal_behavior({**row, "decision_fresh": False}, set(NOMINAL_SOURCES)))
            self.assertFalse(nominal_behavior({**row, "candidate_mode": "NORMAL" if mode != "NORMAL" else "CHARGING"}, set(NOMINAL_SOURCES)))


if __name__ == "__main__":
    unittest.main()

