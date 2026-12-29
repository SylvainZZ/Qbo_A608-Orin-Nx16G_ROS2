import unittest
from types import SimpleNamespace
from qbo_driver.qbo_aiml.dialogue_turn import interpret, VERSION

EX, TURN, REPLY = "a"*32, "b"*32, "c"*32


def run(text, kind="RECHARGE_REQUEST", route=None, reply_to=REPLY):
    return interpret(VERSION, EX, TURN, reply_to, kind, text, route=route)


class DialogueTurnTest(unittest.TestCase):
    def test_context_variants(self):
        for text, expected in (("Oui, je m'en occupe", "ACCEPT"), ("Non pas maintenant", "REFUSE"),
                               ("C’est déjà branché", "CLAIM_DONE"), ("Pourquoi ?", "ASK_REASON"),
                               ("plus tard", "DEFER"), ("Oui mais non", "CLARIFY"),
                               ("je ne vais pas te brancher", "REFUSE"),
                               ("ne dis pas oui", "CLARIFY"),
                               ("oui je ne te branche pas", "CLARIFY"),
                               ("dans cinq minutes mais non", "CLARIFY")):
            with self.subTest(text=text):
                self.assertEqual(run(text).reply_class, expected)

    def test_explicit_defer(self):
        for text, seconds in (("oui dans cinq minutes", 300), ("dans 15 minutes", 900),
                              ("dans 20 secondes", 20), ("plus tard", -1)):
            with self.subTest(text=text):
                out = run(text)
                self.assertEqual((out.reply_class, out.defer_seconds), ("DEFER", seconds))
        for text in ("dans 0 minutes", "dans 16 minutes", "dans 90 minutes", "pas dans cinq minutes"):
            self.assertEqual(run(text).reply_class, "CLARIFY")

    def test_context_not_interchangeable(self):
        self.assertEqual(run("oui je t'entends bien", "HEARING_TEST").reply_class, "ACCEPT")
        self.assertEqual(run("oui je t'entends bien").reply_class, "CLARIFY")
        self.assertEqual(run("dans cinq minutes", "HEARING_TEST").reply_class, "CLARIFY")

    def test_invalid_boundary(self):
        for args in ((2, EX, TURN, REPLY, "RECHARGE_REQUEST", "oui"),
                     (1, EX, EX, REPLY, "RECHARGE_REQUEST", "oui"),
                     (1, EX, TURN, "", "RECHARGE_REQUEST", "oui"),
                     (1, EX, TURN, TURN, "RECHARGE_REQUEST", "oui"),
                     (1, EX, TURN, REPLY, "UNKNOWN", "oui"),
                     (1, EX, TURN, REPLY, "HEARING_TEST", "a"*401),
                     (1, EX, TURN, REPLY, "HEARING_TEST", "oui\nnon")):
            self.assertFalse(interpret(*args).success)

    def test_energy_read_requires_sbe(self):
        out = run("Quel est ton état énergétique ?", "USER_QUERY", reply_to="")
        self.assertEqual((out.reply_class, out.intent_id, out.response_text),
                         ("READ_REQUEST", "energy.status", ""))

    def test_specific_live_reads_and_exact_asr_alias(self):
        for phrase, intent in (
            ("Quelle est la tension de ta batterie ?", "energy.voltage"),
            ("Quelle est l'attention de la batterie ?", "energy.voltage"),
            ("Comment va ta batterie ?", "energy.battery_status"),
            ("Quel est ton pourcentage de batterie ?", "energy.soc"),
            ("Quelle est ton autonomie ?", "energy.autonomy"),
            ("Combien consomme ton Jetson ?", "energy.jetson_power"),
            ("Est-ce que tu m'entends bien ?", "dialogue.reception"),
        ):
            out = run(phrase, "USER_QUERY", reply_to="")
            self.assertEqual((out.reply_class, out.intent_id, out.response_text),
                             ("READ_REQUEST", intent, ""))
        self.assertEqual(run("Quelle est l'attention de la batterie ?", "USER_QUERY").reason,
                         "ASR_VARIANT_READ_REQUIRED")
        self.assertEqual(run("Quelle est l'attention de la batterie ?", "RECHARGE_REQUEST").reply_class,
                         "CLARIFY")

    def test_rephrase_only_closed_identity_alias(self):
        sent = []
        def route(text):
            sent.append(text)
            return SimpleNamespace(success=True, authorized=False, executed=False,
                family="conversation" if text == "qui es-tu" else None,
                reason="matched", intent_id="identity", response_text="Je suis Qbo.")
        out = run("à quoi serre-tu ?", "USER_QUERY", route=route)
        self.assertEqual((out.reply_class, out.reason), ("ANSWER", "V2_REPHRASED_QUERY"))
        for phrase in ("ne me dis pas ta tension", "quel prénom pour te tuer",
                       "charge la batterie", "quelle est l'attention de la maison"):
            self.assertEqual(run(phrase, "USER_QUERY", route=route).reply_class, "CLARIFY")
            self.assertEqual(sent[-1], phrase)

    def test_structured_v2_routing(self):
        def reply(family="conversation", reason="matched", authorized=False, text="Bonjour !"):
            return SimpleNamespace(success=True, authorized=authorized, executed=False,
                                   family=family, reason=reason, intent_id="demo", response_text=text)
        out = run("bonjour", "USER_QUERY", route=lambda _: reply())
        self.assertEqual((out.reply_class, out.response_text), ("ANSWER", "Bonjour !"))
        for family, label in (("technical", "READ_REQUEST"), ("action", "BLOCKED"), (None, "CLARIFY")):
            out = run("bonjour", "USER_QUERY", route=lambda _: reply(family=family))
            self.assertEqual((out.reply_class, out.response_text), (label, ""))
        self.assertFalse(run("bonjour", "USER_QUERY", route=lambda _: reply(authorized=True)).success)
        self.assertFalse(run("bonjour", "USER_QUERY", route=lambda _: reply(text="{placeholder}")).success)

    def test_unavailable_runtime(self):
        self.assertFalse(run("bonjour", "USER_QUERY").success)


if __name__ == "__main__":
    unittest.main(verbosity=2)

