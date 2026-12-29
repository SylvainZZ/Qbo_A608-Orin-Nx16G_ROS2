"""D6 narrow language boundary; no ROS, memory, or actuation.

The initial contextual lexicon is deliberately conservative, separate from the
qualified V2 semantic bank. Unknown or compound replies abstain.
"""
from dataclasses import dataclass
import re
import unicodedata

VERSION = 1
KINDS = frozenset(("USER_QUERY", "RECHARGE_REQUEST", "HEARING_TEST"))
_ID = re.compile(r"[0-9a-f]{32}")
MAX_TEXT = 400
MAX_REPLY = 1024


@dataclass(frozen=True)
class Interpretation:
    success: bool
    reply_class: str
    intent_id: str = ""
    reason: str = ""
    response_text: str = ""
    defer_seconds: int = -1


def normalize(text):
    text = unicodedata.normalize("NFKD", text.casefold())
    text = "".join(c for c in text if not unicodedata.combining(c))
    return " ".join(re.sub(r"[^a-z0-9]+", " ", text).split())


# These are complete utterances, not substrings; "pas oui" cannot match oui.
RECHARGE = {
    "ACCEPT": ("oui", "oui bien sur", "d accord", "ok", "je m en occupe",
               "oui je m en occupe", "je vais te brancher", "je vais te mettre en charge"),
    "REFUSE": ("non", "pas maintenant", "non pas maintenant", "je ne peux pas",
               "je ne vais pas te brancher", "pas tout de suite"),
    "CLAIM_DONE": ("c est fait", "je t ai branche", "tu es branche",
                   "je viens de te brancher", "tu es deja branche", "c est deja branche", "deja branche"),
    "ASK_REASON": ("pourquoi", "pour quelle raison", "pourquoi dois je te brancher",
                   "tu as besoin de quoi"),
    "DEFER": ("plus tard", "dans un moment", "attends un peu", "oui plus tard"),
}
HEARING = {
    "ACCEPT": ("oui", "oui je t entends", "je t entends", "je t entends bien",
               "oui je t entends bien", "oui tres bien"),
    "REFUSE": ("non", "non je ne t entends pas", "je ne t entends pas",
               "je ne t entends pas bien"),
    "ASK_REASON": ("pourquoi", "pour quelle raison"),
}
NUMBERS = {"une": 1, "un": 1, "deux": 2, "trois": 3, "quatre": 4,
           "cinq": 5, "six": 6, "sept": 7, "huit": 8, "neuf": 9,
           "dix": 10, "quinze": 15, "trente": 30}
DELAY = re.compile(r"(?:oui )?dans ([0-9]{1,3}|[a-z]+) (seconde[s]?|minute[s]?)")
# Closed whole-utterance read aliases, never an action or a general rewrite.
READ_QUERIES = {
    "quel est ton etat energetique": "energy.status",
    "comment va ta batterie": "energy.battery_status",
    "quelle est ta tension": "energy.voltage",
    "quelle est la tension de la batterie": "energy.voltage",
    "quelle est la tension de ta batterie": "energy.voltage",
    "quel est ton niveau de batterie": "energy.soc",
    "combien de batterie te reste t il": "energy.soc",
    "quel est ton pourcentage de batterie": "energy.soc",
    "quelle est ton autonomie": "energy.autonomy",
    "combien de temps peux tu encore fonctionner": "energy.autonomy",
    "combien consomme ton jetson": "energy.jetson_power",
    "quelle est la puissance de ton jetson": "energy.jetson_power",
    "est ce que tu m entends bien": "dialogue.reception",
    "tu m entends bien": "dialogue.reception",
}
# One limited acoustic ambiguity in a complete read question. No correction
# of ambiguous action verbs, negation, amounts, or recharge confirmations.
ASR_READ_QUERIES = {
    "quelle est l attention de la batterie": "energy.voltage",
    "quelle est l attention de ta batterie": "energy.voltage",
}
# Reuse V2's existing identity answer and variation policy. No new bank,
# answer, private knowledge or permission is introduced here.
DIALOGUE_ALIASES = {
    "a quoi sers tu": "qui es-tu",
    "a quoi serre tu": "qui es-tu",
}


def invalid(reason):
    return Interpretation(False, "ERROR", reason=reason)


def valid_request(version, exchange_id, turn_id, reply_to, kind, text):
    return (type(version) is int and version == VERSION
            and all(type(value) is str and _ID.fullmatch(value) for value in (exchange_id, turn_id))
            and type(reply_to) is str and (reply_to == "" or bool(_ID.fullmatch(reply_to)))
            and turn_id != exchange_id and reply_to not in (turn_id, exchange_id)
            and type(kind) is str and kind in KINDS
            and (kind == "USER_QUERY" or bool(reply_to))
            and type(text) is str and 0 < len(text) <= MAX_TEXT
            and text.isprintable() and bool(text.strip()))


def interpret(version, exchange_id, turn_id, reply_to, kind, text, *, route=None):
    if not valid_request(version, exchange_id, turn_id, reply_to, kind, text):
        return invalid("INVALID_REQUEST")
    phrase = normalize(text)
    if kind != "USER_QUERY":
        lexicon = RECHARGE if kind == "RECHARGE_REQUEST" else HEARING
        for label, variants in lexicon.items():
            if phrase in variants:
                return Interpretation(True, label, kind, "CONTEXT_MATCH")
        if kind == "RECHARGE_REQUEST":
            # Never interpret negated, compound or unbounded phrases as delay.
            match = DELAY.fullmatch(phrase)
            if match:
                token, unit = match.groups()
                number = int(token) if token.isdigit() else NUMBERS.get(token, 0)
                seconds = number * (60 if unit.startswith("minute") else 1)
                if 1 <= seconds <= 900:
                    return Interpretation(True, "DEFER", kind, "EXPLICIT_DELAY",
                                          defer_seconds=seconds)
        return Interpretation(True, "CLARIFY", kind, "CONTEXT_UNRECOGNIZED")
    if phrase in READ_QUERIES:
        intent = READ_QUERIES[phrase]
        return Interpretation(True, "READ_REQUEST", intent,
                              "ENERGY_READ_REQUIRED" if intent.startswith("energy.") else "DIALOGUE_READ_REQUIRED")
    if phrase in ASR_READ_QUERIES:
        return Interpretation(True, "READ_REQUEST", ASR_READ_QUERIES[phrase], "ASR_VARIANT_READ_REQUIRED")
    if route is None:
        return invalid("RUNTIME_UNAVAILABLE")
    try:
        canonical = DIALOGUE_ALIASES.get(phrase)
        result = route(canonical or text)
        if result.authorized is not False or result.executed is not False:
            return invalid("INVALID_ROUTE")
        if not result.success:
            return invalid("RUNTIME_FAILURE")
        intent = result.intent_id or ""
        if result.family == "technical":
            return Interpretation(True, "READ_REQUEST", intent, "TRUSTED_READ_REQUIRED")
        if result.family == "action":
            return Interpretation(True, "BLOCKED", intent, "ACTION_NOT_AUTHORIZED")
        if result.family == "conversation" and result.reason == "matched":
            answer = result.response_text
            if (isinstance(answer, str) and 0 < len(answer) <= MAX_REPLY
                    and answer.strip() and answer.isprintable()
                    and "{" not in answer and "}" not in answer):
                return Interpretation(True, "ANSWER", intent,
                                      "V2_REPHRASED_QUERY" if canonical else "V2_CONVERSATION", answer)
            return invalid("INVALID_RESPONSE")
        return Interpretation(True, "CLARIFY", reason="V2_ABSTENTION")
    except Exception:
        return invalid("RUNTIME_FAILURE")

