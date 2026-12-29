import unittest
from types import SimpleNamespace
from qbo_social.clients.dialogue_client import Turn, validate_reply


def reply(turn, **updates):
    values = dict(version=1, exchange_id=turn.exchange_id, turn_id=turn.turn_id,
                  reply_to=turn.reply_to, success=True, reply_class="DEFER", intent_id="RECHARGE_REQUEST",
                  reason="EXPLICIT_DELAY", response_text="", defer_seconds=300)
    values.update(updates)
    return SimpleNamespace(**values)


class DialogueClientTest(unittest.TestCase):
    def setUp(self):
        self.turn = Turn.new("RECHARGE_REQUEST", "dans cinq minutes", reply_to="c"*32)

    def test_valid(self):
        r = validate_reply(self.turn, reply(self.turn))
        self.assertEqual((r.reply_class, r.defer_seconds), ("DEFER", 300))

    def test_correlation_validation(self):
        for update in (dict(version=2), dict(exchange_id="d"*32), dict(turn_id="d"*32),
                       dict(reply_to="d"*32), dict(success=False)):
            with self.subTest(update=update):
                with self.assertRaises(ValueError):
                    validate_reply(self.turn, reply(self.turn, **update))

    def test_reject_unauthorized_classes_and_bad_payloads(self):
        for update in (dict(reply_class="START"), dict(reply_class="ANSWER"),
                       dict(response_text="je suis chargé"), dict(defer_seconds=901),
                       dict(defer_seconds=0), dict(reply_class="ACCEPT"), dict(reason="")):
            with self.subTest(update=update):
                with self.assertRaises(ValueError):
                    validate_reply(self.turn, reply(self.turn, **update))

    def test_human_query_answer_or_read(self):
        turn = Turn.new("USER_QUERY", "bonjour")
        self.assertEqual(validate_reply(turn, reply(turn, reply_class="ANSWER", response_text="Bonjour !",
                                                   defer_seconds=-1)).response_text, "Bonjour !")
        with self.assertRaises(ValueError):
            validate_reply(turn, reply(turn, reply_class="READ_REQUEST", intent_id="", defer_seconds=-1))


if __name__ == "__main__":
    unittest.main(verbosity=2)
