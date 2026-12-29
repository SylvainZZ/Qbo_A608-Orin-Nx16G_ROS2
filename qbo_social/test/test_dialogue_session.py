"""Isolated dialogue replay; no real battery, microphone, ROS or TTS."""
import unittest
from qbo_social.dialogue_session import (
    DialogueSession, admitted_text, split_wake, operational, ready, energy_answer,
    contextual_answer, targeted_read, PROFILES, MAX_ROUNDS, GUARD_S, WINDOW_S,
)
from qbo_social.clients.dialogue_client import Result
from test_energy_policy import Replay, LOW, EMPTY, CHARGE_CC


def decision(**kwargs):
    row = Replay().stable(**kwargs)
    row["observed"]["active_profiles"] = list(PROFILES)
    row["observed"]["functional_readiness"] = {p: True for p in PROFILES}
    return row


def result(label, *, intent="", text="", delay=-1):
    return Result(label, intent, "TEST", text, delay)


class SessionTest(unittest.TestCase):
    def setUp(self):
        self.s = DialogueSession()
        self.normal = decision()

    def test_wake_not_substring_and_no_ambient(self):
        for phrase in ("salut", "un qbo", "qbot", "Qbo123", "bonjour Qbo"):
            self.assertFalse(admitted_text(phrase, .9, "IDLE"))
        self.assertTrue(admitted_text("QBO, quelle heure est-il ?", .9, "IDLE"))
        self.assertEqual(split_wake("Qbo, Où es-tu ?"), (True, "Où es-tu ?"))

    def test_limited_wake_variants(self):
        for phrase in ("Cubéo, qui es-tu ?", "Qubéo, salut", "Cubeo, bonjour"):
            self.assertTrue(admitted_text(phrase, .65, "IDLE"))
            self.assertFalse(admitted_text(phrase, .649, "IDLE"))
        for phrase in ("Cubéo", "Qubéo", "Kudéo, salut", "QDO, salut",
                       "Pubéo, salut", "bonjour Cubéo", "Cubéobot salut"):
            self.assertFalse(admitted_text(phrase, .99, "IDLE"))
        turn = self.s.utterance("Cubéo, comment va ta batterie ?", .82, "", 0)
        self.assertEqual(turn["text"], "comment va ta batterie ?")
        self.assertEqual(split_wake("Qubéo, qui es-tu ?"), (True, "qui es-tu ?"))

    def test_read_specific_and_missing(self):
        self.assertIn("volts", targeted_read("energy.voltage", self.normal))
        self.assertNotIn("autonomie", targeted_read("energy.voltage", self.normal))
        self.assertIn("batterie", targeted_read("energy.battery_status", self.normal))
        self.assertIn("consommation totale", targeted_read("energy.jetson_power", self.normal))
        self.assertIn("pourcentage", targeted_read("energy.soc", self.normal))
        self.assertIn("n'est pas mesuré", targeted_read("energy.autonomy", self.normal))
        self.assertIn("qualité du son", targeted_read("dialogue.reception", self.normal))
        self.assertIn("suffisamment fiables", targeted_read("energy.voltage", None))
        self.assertIn("lecture qualifiée", targeted_read("unknown", self.normal))

    def test_bad_text_and_confidence(self):
        for c in (0.64, -1, 2, float("nan"), True, "0.9"):
            self.assertFalse(admitted_text("Qbo", c, "IDLE"))
        for t in ("", "Qbo\nrecharge", "Qbo " + "x"*400, None):
            self.assertFalse(admitted_text(t, .9, "IDLE"))
        self.assertFalse(admitted_text("Qbo", .9, "GUARD"))

    def test_wake_alone_then_context(self):
        self.assertIsNone(self.s.utterance("Qbo", .9, "", 0))
        ident = self.s.exchange_id
        self.assertEqual(self.s.phase, "WAITING")
        self.assertIsNone(self.s.utterance("Qbo", .9, ident, 10))
        self.assertEqual(self.s.deadline, WINDOW_S)
        r = self.s.utterance("Quel prénom portes-tu ?", .9, ident, 11)
        self.assertEqual(r["question_kind"], "USER_QUERY")
        self.assertEqual(r["exchange_id"], ident)
        self.assertEqual(r["reply_to"], "")

    def test_energy_read_and_followup(self):
        turn = self.s.utterance("Qbo, quelle est ta tension ?", .95, "", 0)
        self.assertTrue(self.s.matches(turn["exchange_id"], turn["turn_id"], "INTERPRET", 1))
        reply = self.s.interpreted(result("READ_REQUEST", intent="energy.status"), self.normal, 1)
        self.assertIn("volts", reply["text"])
        self.assertIn("ne connais pas mon autonomie", reply["text"])
        self.assertNotEqual(reply["turn_id"], turn["turn_id"])
        self.s.spoken(2)
        self.assertEqual(self.s.phase, "GUARD")
        self.assertIsNone(self.s.utterance("encore", .9, self.s.exchange_id, 2.1))
        self.s.tick(2 + GUARD_S + .01)
        self.assertEqual(self.s.phase, "WAITING")
        next_turn = self.s.utterance("Quel prénom portes-tu ?", .9, self.s.exchange_id, 4)
        self.assertEqual(next_turn["reply_to"], reply["turn_id"])

    def test_wrong_window_and_late_reply(self):
        self.s.utterance("Qbo", .9, "", 0)
        self.assertIsNone(self.s.utterance("oui", .9, "a"*32, 1))
        self.assertIsNone(self.s.utterance("oui", .9, self.s.exchange_id, 21))
        self.assertEqual(self.s.phase, "IDLE")

    def test_async_correlation_and_timeout(self):
        t = self.s.utterance("Qbo salut", .9, "", 0)
        self.assertFalse(self.s.matches(t["exchange_id"], "a"*32, "INTERPRET", 1))
        self.assertFalse(self.s.matches(t["exchange_id"], t["turn_id"], "SPEAK", 1))
        self.assertFalse(self.s.matches(t["exchange_id"], t["turn_id"], "INTERPRET", 16))
        self.assertEqual(self.s.outcome, "TIMEOUT_INTERPRETING")

    def test_hearing_test_correlation(self):
        q = self.s.start_hearing(0)
        self.assertEqual(q["question_kind"], "HEARING_TEST")
        self.assertIsNone(self.s.start_hearing(1))
        self.s.spoken(2)
        self.s.tick(3)
        t = self.s.utterance("Oui, je t'entends bien.", .9, q["exchange_id"], 4)
        self.assertEqual(t["reply_to"], q["turn_id"])
        self.assertEqual(t["question_kind"], "HEARING_TEST")
        r = self.s.interpreted(result("ACCEPT"), self.normal, 5)
        self.assertIn("Merci", r["text"])
        self.s.spoken(6)
        self.assertEqual(self.s.phase, "IDLE")
        self.assertEqual(self.s.outcome, "COMPLETED")
        self.assertTrue(self.s.speech_confirmed)

    def test_recharge_context_and_defer_is_not_action(self):
        ident = "a"*32
        self.s.start_recharge(ident, 0)
        self.s.tick(1)
        t = self.s.utterance("Dans cinq minutes", .9, self.s.exchange_id, 2)
        self.assertEqual(t["question_kind"], "RECHARGE_REQUEST")
        self.assertEqual(t["reply_to"], ident)
        r = self.s.interpreted(result("DEFER", delay=300), decision(**LOW), 3)
        self.assertIn("5 minutes", r["text"])
        self.s.spoken(4)
        state = self.s.state(4, True)
        self.assertFalse(state["action_executed"])
        self.assertIsNone(state["audible_confirmed"])
        self.assertEqual(state["outcome"], "COMPLETED")
        self.assertNotIn("text", state)

    def test_spoken_delay_matches_scheduler(self):
        for delay, expected in ((60, "1 minute"), (300, "5 minutes"), (90, "1 minute et 30 secondes")):
            with self.subTest(delay=delay):
                speech, reopen = contextual_answer("RECHARGE_REQUEST", result("DEFER", delay=delay), decision(**LOW))
                self.assertIn(expected, speech)
                self.assertFalse(reopen)
        speech, _ = contextual_answer("RECHARGE_REQUEST", result("DEFER", delay=20), decision(**LOW))
        self.assertIn("20 secondes", speech)
        self.assertIn("minimum de rappel est de 1 minute", speech)

    def test_recharge_claim_distinguishes_measurement(self):
        claim = result("CLAIM_DONE")
        self.assertIn("pas encore", contextual_answer("RECHARGE_REQUEST", claim, decision(**LOW))[0])
        self.assertIn("déclare maintenant", contextual_answer("RECHARGE_REQUEST", claim, decision(battery=CHARGE_CC))[0])
        self.assertIn("déclare", energy_answer(decision(battery=CHARGE_CC)))
        self.assertIn("ne mesure pas", energy_answer(decision(battery=CHARGE_CC)))
        # A fresh, coherent charging declaration may arrive while the
        # manager is still confirming its mode; don't lose the open question.
        pending = decision(**LOW)
        pending.update(candidate_mode="CHARGING", confirmation_pending=True,
                       mode_reason="CONFIRMATION_PENDING")
        pending["observed"]["source"] = "EXTERNAL_CHARGE_DECLARED"
        pending["recommendation"] = "MONITOR_DECLARED_CHARGE"
        self.assertTrue(operational(pending))
        self.assertFalse(ready(pending))
        self.assertIn("suffisamment fiables", energy_answer(pending))
        self.assertIn("déclare maintenant", contextual_answer("RECHARGE_REQUEST", claim, pending)[0])

    def test_critical_and_unknown_not_operational(self):
        self.assertFalse(operational(decision(**EMPTY)))
        self.assertFalse(operational(None))
        self.assertTrue(operational(decision(**LOW)))
        self.assertTrue(ready(self.normal))
        self.normal["observed"]["functional_readiness"]["VOICE_OUTPUT"] = False
        self.assertFalse(ready(self.normal))
        self.assertTrue(operational(self.normal))  # speaking isn't necessarily failure

    def test_manual_profile_stop_and_uncertainty(self):
        self.normal["observed"]["active_profiles"].remove("VOICE_INPUT")
        self.assertFalse(operational(self.normal))
        self.assertIn("suffisamment fiables", energy_answer(self.normal))

    def test_blocked_and_unknown_reads(self):
        for label, intent, words in (("BLOCKED", "act", "pas autorisé"),
                                     ("READ_REQUEST", "unknown", "pas d'une lecture qualifiée")):
            reply, reopen = contextual_answer("USER_QUERY", result(label, intent=intent), self.normal)
            self.assertIn(words, reply)
            self.assertTrue(reopen)

    def test_round_bound(self):
        now = 0
        answers = []
        for n in range(MAX_ROUNDS):
            command = self.s.utterance("Qbo test" if n == 0 else "test", .9,
                                      "" if n == 0 else self.s.exchange_id, now)
            self.assertIsNotNone(command)
            answers.append(self.s.interpreted(result("CLARIFY"), self.normal, now+1)["text"])
            self.s.spoken(now+2)
            now += 4
            self.s.tick(now)
        self.assertEqual(self.s.phase, "IDLE")
        self.assertEqual(self.s.rounds, MAX_ROUNDS)
        self.assertEqual(self.s.outcome, "TURN_LIMIT_UNRESOLVED")
        self.assertEqual(len(set(answers)), MAX_ROUNDS)

    def test_preemption_invalidates_late_result(self):
        command = self.s.start_hearing(0)
        self.s.close("ENERGY_ANNOUNCEMENT")
        self.assertFalse(self.s.matches(command["exchange_id"], command["turn_id"], "SPEAK", 1))
        self.assertEqual(self.s.phase, "IDLE")


if __name__ == "__main__":
    unittest.main()
