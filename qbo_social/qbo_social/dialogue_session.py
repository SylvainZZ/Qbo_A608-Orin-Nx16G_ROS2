"""D6.3: bounded dialogue policy, independent of ROS, storage and hardware."""
from dataclasses import asdict
import re
import uuid

from qbo_social.clients.dialogue_client import Turn, CLASSES, ID
from qbo_social.energy_behavior import valid_decision, finite

PROFILES = {"MINIMAL", "VOICE_OUTPUT", "VOICE_INPUT", "CONVERSATION_ENGINE"}
WAKE = re.compile(r"^qbo(?=$|[\s,.:;!?])[,.:;!?\s]*", re.IGNORECASE)
WINDOW_S = 20.0
GUARD_S = 0.8
MAX_ROUNDS = 4
HEARING_QUESTION = "Ceci est un essai de dialogue. Est-ce que tu m'entends bien ?"


def clean_text(text):
    return isinstance(text, str) and 0 < len(text) <= 400 and text.isprintable() and bool(text.strip())


def split_wake(text):
    match = WAKE.match(text.strip()) if clean_text(text) else None
    return (True, text.strip()[match.end():].strip()) if match else (False, text.strip() if clean_text(text) else "")


def admitted_text(text, confidence, phase):
    """Filter before forwarding to SBE; wake is an address, NOT authentication."""
    if not clean_text(text) or not finite(confidence) or not 0.65 <= confidence <= 1:
        return False
    wake, _ = split_wake(text)
    return phase == "WAITING" or (phase == "IDLE" and wake)


def operational(row):
    """Allow low battery dialogue but never compete with a critical decision."""
    if not valid_decision(row):
        return False
    obs = row["observed"]
    profiles = obs.get("active_profiles")
    return (isinstance(profiles, list) and all(isinstance(p, str) for p in profiles)
            and PROFILES.issubset(profiles)
            and row["mode"] in ("NORMAL", "CHARGING", "EXTERNAL_POWER", "LOW_BATTERY")
            and row["candidate_mode"] in ("NORMAL", "CHARGING", "EXTERNAL_POWER", "LOW_BATTERY")
            and not any(row.get(k) for k in ("missing", "contradictions", "critical")))


def ready(row):
    if not operational(row) or row["confirmation_pending"]:
        return False
    flags = row["observed"].get("functional_readiness")
    return isinstance(flags, dict) and all(flags.get(p) is True for p in PROFILES - {"MINIMAL"})


def energy_answer(row):
    if not operational(row) or row["confirmation_pending"]:
        return "Je ne dispose pas actuellement de mesures énergétiques suffisamment fiables."
    obs = row["observed"]
    phrases = {
        "NORMAL": "Je fonctionne sur ma batterie.",
        "CHARGING": "Mon contrôleur déclare une charge, mais je ne mesure pas son courant.",
        "EXTERNAL_POWER": "Mon contrôleur déclare une alimentation extérieure.",
        "LOW_BATTERY": "Mon contrôleur signale une batterie faible.",
    }
    text = phrases[row["mode"]]
    voltage = obs.get("battery_voltage_v")
    if finite(voltage) and voltage > 0:
        text += " Ma tension est de " + format(voltage, ".2f").replace(".", ",") + " volts."
    return text + " Je ne connais pas mon autonomie restante."


def contextual_answer(kind, result, row):
    """The AIML class is a human statement, not an observed physical action."""
    label = result.reply_class
    if kind == "USER_QUERY":
        if label == "ANSWER":
            # Never speak a truncated, possibly misleading answer.
            return (result.response_text if len(result.response_text) <= 240
                    else "Cette réponse est trop longue pour notre échange actuel."), True
        if label == "READ_REQUEST":
            return (energy_answer(row) if result.intent_id == "energy.status"
                    else "Je ne dispose pas d'une lecture qualifiée pour cette demande."), True
        if label == "BLOCKED":
            return "Je ne suis pas autorisé à exécuter cette demande.", True
        return "Je n'ai pas compris ta demande. Peux-tu la reformuler ?", True
    if kind == "HEARING_TEST":
        if label == "ACCEPT":
            return "Merci, j'ai compris ta réponse. Le dialogue fonctionne.", False
        if label == "REFUSE":
            return "D'accord. Il faudra vérifier ma sortie audio.", False
        if label == "ASK_REASON":
            return "Je vérifie notre chaîne de dialogue. Est-ce que tu m'entends bien ?", True
        return "Peux-tu me répondre par oui ou par non ?", True
    if label == "ACCEPT":
        return "Merci. Je vais surveiller mon alimentation pour constater le changement.", False
    if label == "CLAIM_DONE":
        if operational(row) and row["observed"].get("source") in (
                "EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED"):
            return "Merci. Mon contrôleur déclare maintenant une alimentation extérieure.", False
        return "Merci. Je n'ai pas encore de mesure confirmant une alimentation extérieure.", False
    if label == "REFUSE":
        return "J'ai compris. Je continue ma surveillance, car je risque de m'arrêter.", False
    if label == "DEFER":
        if result.defer_seconds > 0:
            return ("J'ai compris ton délai de " + str(result.defer_seconds)
                    + " secondes. Je continue à surveiller ma batterie."), False
        return "J'ai compris, plus tard. Je continue à surveiller ma batterie.", False
    if label == "ASK_REASON":
        if operational(row) and row["observed"].get("source") in (
                "EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED"):
            return "Je t'ai posé cette question lorsque ma batterie était faible. Mon contrôleur déclare maintenant une alimentation extérieure.", False
        return "Je t'ai posé cette question parce que ma batterie était signalée faible. Peux-tu me brancher sur mon chargeur ?", True
    return "Je n'ai pas compris. Peux-tu me dire si tu peux me brancher ?", True


class DialogueSession:
    """One exchange, one outstanding operation, monotonic deadlines.

    No transcript retained by this machine after turn completion. State
    metadata is public within ROS; only admitted turns feed the optional local
    journal at the behavioral boundary.
    """
    def __init__(self):
        self.phase = "IDLE"
        self.exchange_id = ""
        self.kind = ""
        self.turn_id = ""
        self.reply_to = ""
        self.rounds = 0
        self.deadline = 0.0
        self.open_after = False
        self.last_class = ""
        self.outcome = "STARTUP"
        self.speech_confirmed = False

    def close(self, reason):
        self.phase, self.outcome = "IDLE", reason
        self.deadline = 0.0
        self.open_after = False

    def _begin(self, kind):
        self.exchange_id, self.kind = uuid.uuid4().hex, kind
        self.turn_id = self.reply_to = self.last_class = ""
        self.rounds, self.speech_confirmed = 0, False

    def _wait(self, now):
        self.phase, self.outcome, self.deadline = "WAITING", "WAITING_USER", now + WINDOW_S

    def _guard(self, now):
        self.phase, self.outcome, self.deadline = "GUARD", "TTS_CONFIRMED", now + GUARD_S

    def _speak(self, text, reopen, now):
        self.turn_id = uuid.uuid4().hex
        self.open_after = reopen and self.rounds < MAX_ROUNDS
        self.phase, self.outcome, self.deadline = "SPEAKING", "SPEECH_REQUESTED", now + 40
        self.speech_confirmed = False
        return {"action": "SPEAK", "exchange_id": self.exchange_id, "turn_id": self.turn_id,
                "question_kind": self.kind, "text": text}

    def start_hearing(self, now):
        if self.phase != "IDLE":
            return None
        self._begin("HEARING_TEST")
        return self._speak(HEARING_QUESTION, True, now)

    def start_recharge(self, announcement_id, now, exchange_id=None):
        if not isinstance(announcement_id, str) or not ID.fullmatch(announcement_id):
            return
        self._begin("RECHARGE_REQUEST")
        if isinstance(exchange_id, str) and ID.fullmatch(exchange_id) and exchange_id != announcement_id:
            self.exchange_id = exchange_id
        self.reply_to = self.turn_id = announcement_id
        self.speech_confirmed = True
        self._guard(now)

    def utterance(self, text, confidence, window_id, now):
        self.tick(now)
        if not admitted_text(text, confidence, self.phase):
            return None
        if window_id != (self.exchange_id if self.phase == "WAITING" else ""):
            return None
        wake, content = split_wake(text)
        if self.phase == "IDLE":
            self._begin("USER_QUERY")
        elif not wake:
            content = text.strip()
        if not content:
            # Wake alone opens a window, but cannot extend an existing one.
            if self.phase == "IDLE":
                self._wait(now)
            return None
        if self.rounds >= MAX_ROUNDS:
            self.close("TURN_LIMIT")
            return None
        turn = Turn.new(self.kind, content, exchange_id=self.exchange_id, reply_to=self.reply_to)
        self.turn_id = turn.turn_id
        self.rounds += 1
        self.phase, self.outcome, self.deadline = "INTERPRETING", "AIML_REQUESTED", now + 15
        self.last_class = ""
        self.speech_confirmed = False
        return {"action": "INTERPRET", **asdict(turn)}

    def matches(self, exchange_id, turn_id, action, now):
        self.tick(now)
        return (self.phase == {"INTERPRET": "INTERPRETING", "SPEAK": "SPEAKING"}.get(action)
                and self.exchange_id == exchange_id and self.turn_id == turn_id)

    def interpreted(self, result, row, now):
        if self.phase != "INTERPRETING" or result.reply_class not in CLASSES[self.kind]:
            self.close("INVALID_RESULT")
            return None
        self.last_class = result.reply_class
        text, reopen = contextual_answer(self.kind, result, row)
        return self._speak(text, reopen, now)

    def spoken(self, now):
        if self.phase != "SPEAKING":
            return
        self.speech_confirmed = True
        self.reply_to = self.turn_id
        if self.open_after:
            self._guard(now)
        else:
            self.close("COMPLETED")

    def tick(self, now):
        if self.phase == "IDLE" or now < self.deadline:
            return
        if self.phase == "GUARD":
            self._wait(now)
        else:
            self.close("TIMEOUT_" + self.phase)

    def state(self, now, accept_wake):
        return {"schema_version": 1, "phase": self.phase, "exchange_id": self.exchange_id,
                "question_kind": self.kind, "turn_id": self.turn_id, "reply_to": self.reply_to,
                "rounds": self.rounds, "last_class": self.last_class, "outcome": self.outcome,
                "speech_confirmed": self.speech_confirmed, "accept_wake": bool(accept_wake and self.phase == "IDLE"),
                "window_remaining_s": max(0.0, self.deadline - now) if self.phase == "WAITING" else 0.0,
                "action_executed": False, "audible_confirmed": None}
