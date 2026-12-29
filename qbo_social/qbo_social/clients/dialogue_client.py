"""D6 SBE client: correlation and bounded linguistic results, never execution."""
from dataclasses import dataclass
import re
import uuid

VERSION = 1
CLASSES = {
    "USER_QUERY": frozenset(("ANSWER", "READ_REQUEST", "BLOCKED", "CLARIFY")),
    "RECHARGE_REQUEST": frozenset(("ACCEPT", "REFUSE", "DEFER", "CLAIM_DONE",
                                   "ASK_REASON", "CLARIFY")),
    "HEARING_TEST": frozenset(("ACCEPT", "REFUSE", "ASK_REASON", "CLARIFY")),
}
ID = re.compile(r"[0-9a-f]{32}")


@dataclass(frozen=True)
class Turn:
    exchange_id: str
    turn_id: str
    reply_to: str
    question_kind: str
    text: str

    @classmethod
    def new(cls, kind, text, *, exchange_id=None, reply_to=""):
        return cls(exchange_id or uuid.uuid4().hex, uuid.uuid4().hex, reply_to, kind, text)


@dataclass(frozen=True)
class Result:
    reply_class: str
    intent_id: str
    reason: str
    response_text: str
    defer_seconds: int


def validate_reply(turn, response):
    """Raise on invalid, stale/foreign-correlated or non-linguistic result.

    Caller must separately match the currently outstanding turn and deadline.
    """
    if (response.version != VERSION or response.exchange_id != turn.exchange_id
            or response.turn_id != turn.turn_id or response.reply_to != turn.reply_to
            or response.success is not True):
        raise ValueError("AIML result failure or correlation mismatch")
    label = response.reply_class
    if label not in CLASSES.get(turn.question_kind, ()):
        raise ValueError("Unexpected linguistic class")
    for value, maximum in ((response.intent_id, 160), (response.reason, 160),
                           (response.response_text, 1024)):
        if not isinstance(value, str) or len(value) > maximum or (value and not value.isprintable()):
            raise ValueError("Invalid linguistic result field")
    if not response.reason or (label == "READ_REQUEST" and not response.intent_id):
        raise ValueError("Missing linguistic result field")
    if label == "ANSWER":
        if not response.response_text.strip() or any(c in response.response_text for c in "{}"):
            raise ValueError("Invalid answer")
    elif response.response_text:
        raise ValueError("Unexpected speech for contextual result")
    delay = response.defer_seconds
    if type(delay) is not int or (delay != -1 and
            (label != "DEFER" or not 1 <= delay <= 900)):
        raise ValueError("Invalid human-requested delay")
    return Result(label, response.intent_id, response.reason, response.response_text, delay)


class DialogueClient:
    """A ROS future only; no synchronous waiting inside SBE callbacks."""
    def __init__(self, node):
        from qbo_msgs.srv import DialogueTurn
        self.service_type = DialogueTurn
        self.client = node.create_client(DialogueTurn, "/aiml/dialogue_turn")

    def send(self, turn):
        if not self.client.service_is_ready():
            raise RuntimeError("AIML dialogue service unavailable")
        req = self.service_type.Request()
        req.version = VERSION
        for key in ("exchange_id", "turn_id", "reply_to", "question_kind", "text"):
            setattr(req, key, getattr(turn, key))
        return self.client.call_async(req)
