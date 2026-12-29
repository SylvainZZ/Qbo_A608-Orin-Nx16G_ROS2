"""Accelerated monotonic replay of D6.5. No ROS, live diagnostics or commands."""
from types import SimpleNamespace
import unittest

from test_dialogue_session import decision
from test_energy_policy import LOW, EMPTY, CHARGE_CC
from qbo_social.recharge_followup import RechargeFollowup, MAX_ATTEMPTS


def reply(label, delay=-1):
    return SimpleNamespace(reply_class=label, defer_seconds=delay)


class FollowupTest(unittest.TestCase):
    def setUp(self):
        self.f = RechargeFollowup()
        self.low = decision(**LOW)
        self.normal = decision()
        self.charge = decision(battery=CHARGE_CC)
        self.critical = decision(**EMPTY)

    def start(self):
        self.f.observe(self.low, 0)
        self.assertTrue(self.f.can_attempt(0))
        self.assertTrue(self.f.announced("a", 0))
        self.assertFalse(self.f.can_attempt(1))
        self.assertTrue(self.f.terminal("a", "TTS_CONFIRMED", 10, "x"))

    def test_idle_without_low(self):
        for row in (None, self.normal, self.charge, self.critical):
            self.f.observe(row, 0)
            self.assertFalse(self.f.can_attempt(1000))
            self.assertEqual(self.f.state(0)["state"], "IDLE")

    def test_five_minutes_exact_from_response(self):
        self.start()
        self.assertTrue(self.f.human_reply("x", reply("DEFER", 300), 20))
        self.assertEqual(self.f.state(20)["remaining_s"], 300)
        self.assertFalse(self.f.can_attempt(319.99))
        self.assertTrue(self.f.can_attempt(320))
        self.assertFalse(self.f.human_reply("x", reply("DEFER", 900), 21))

    def test_one_minute_exact_from_response(self):
        self.start()
        self.assertTrue(self.f.human_reply("x", reply("DEFER", 60), 20))
        self.assertEqual(self.f.state(20)["requested_delay_s"], 60)
        self.assertEqual(self.f.state(20)["scheduled_delay_s"], 60)
        self.assertEqual(self.f.state(20)["remaining_s"], 60)
        self.assertFalse(self.f.can_attempt(79.99))
        self.assertTrue(self.f.can_attempt(80))

    def test_reply_only_current_and_bounded(self):
        self.start()
        self.assertFalse(self.f.human_reply("old", reply("DEFER", 900), 20))
        self.assertFalse(self.f.human_reply("x", reply("DEFER", 901), 20))
        self.assertFalse(self.f.human_reply("x", reply("ASK_REASON"), 20))
        self.assertTrue(self.f.human_reply("x", reply("DEFER", 20), 20))
        self.assertEqual(self.f.state(20)["remaining_s"], 60)
        self.assertEqual(self.f.state(20)["requested_delay_s"], 20)
        self.assertEqual(self.f.state(20)["scheduled_delay_s"], 60)

    def test_no_reply_accept_refuse_unspecified_claim(self):
        for label, wait in (("ACCEPT", 120), ("REFUSE", 300), ("DEFER", 300), ("CLAIM_DONE", 120)):
            self.setUp()
            self.start()
            self.assertFalse(self.f.can_attempt(129))
            self.assertTrue(self.f.human_reply("x", reply(label), 20))
            self.assertFalse(self.f.can_attempt(20 + wait - .01))
            self.assertTrue(self.f.can_attempt(20 + wait))
            self.assertFalse(self.f.state(20)["charge_current_measured"])

    def test_charge_cancels_even_during_delay(self):
        self.start()
        self.f.human_reply("x", reply("DEFER", 300), 20)
        ident = self.f.episode_id
        self.f.observe(self.charge, 21)
        self.assertEqual(self.f.state(21)["last_outcome"], "EXTERNAL_SUPPLY_DECLARED")
        self.assertFalse(self.f.can_attempt(1000))
        self.f.observe(self.low, 1001)
        self.assertNotEqual(self.f.episode_id, ident)
        self.assertTrue(self.f.can_attempt(1001))

    def test_normal_cancels(self):
        self.start()
        self.f.observe(self.normal, 30)
        self.assertEqual(self.f.state(30)["last_outcome"], "BATTERY_NORMAL_AGAIN")

    def test_critical_unknown_suspend_and_restore(self):
        self.start()
        self.f.human_reply("x", reply("DEFER", 300), 20)
        for row in (self.critical, None, {**self.low, "contradictions": ["CONTRADICTION"]}):
            self.f.observe(row, 30)
            self.assertEqual(self.f.state(1000)["state"], "SUSPENDED")
            self.assertFalse(self.f.can_attempt(1000))
        self.f.observe(self.low, 1001)
        self.assertTrue(self.f.can_attempt(1001))

    def test_failed_or_missing_tts_no_immediate_repeat(self):
        self.f.observe(self.low, 0)
        self.f.announced("a", 0)
        self.assertFalse(self.f.terminal("wrong", "TTS_CONFIRMED", 5))
        self.f.observe(self.low, 165)
        self.assertFalse(self.f.can_attempt(284))
        self.assertTrue(self.f.can_attempt(285))
        self.f.announced("b", 285)
        self.assertFalse(self.f.terminal("a", "TTS_CONFIRMED", 286))
        self.assertTrue(self.f.terminal("b", "TTS_FAILED", 287))
        self.assertFalse(self.f.can_attempt(406))
        self.assertTrue(self.f.can_attempt(407))

    def test_cap_critical_independent(self):
        self.f.observe(self.low, 0)
        for n in range(MAX_ATTEMPTS):
            now = n * 130
            self.assertTrue(self.f.announced(str(n), now))
            self.assertTrue(self.f.terminal(str(n), "TTS_CONFIRMED", now + 5))
        self.assertFalse(self.f.can_attempt(2000))
        self.assertEqual(self.f.state(2000)["state"], "REMINDER_LIMIT")
        self.f.observe(self.critical, 2001)
        self.assertFalse(self.f.can_attempt(2001))
        from qbo_social.energy_speech import speech_kind
        self.assertEqual(speech_kind(self.critical), "BATTERY_CRITICAL")


if __name__ == "__main__":
    unittest.main(verbosity=2)
