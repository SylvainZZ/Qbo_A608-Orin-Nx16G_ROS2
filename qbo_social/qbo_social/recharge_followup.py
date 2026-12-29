"""D6.5: follow one live low-battery episode. No ROS, storage or action I/O."""
import math
import uuid

from qbo_social.energy_behavior import valid_decision
from qbo_social.energy_speech import (speech_kind, RECHARGE_MIN_EXPLICIT_DELAY_S,
                                     DEFAULT_SPEECH_COOLDOWN_S)

DEFAULT_DELAY_S = DEFAULT_SPEECH_COOLDOWN_S
UNSPECIFIED_DELAY_S = 300
MAX_ATTEMPTS = 4  # initial request + three reminders; critical remains independent
RESULT_TIMEOUT_S = 165


def reply_wait_s(label, delay):
    """Policy shared by the reminder scheduler and spoken acknowledgement."""
    if label == "DEFER" and type(delay) is int and delay > 0:
        return max(RECHARGE_MIN_EXPLICIT_DELAY_S, delay)
    return UNSPECIFIED_DELAY_S if label in ("DEFER", "REFUSE") else DEFAULT_DELAY_S


class RechargeFollowup:
    def __init__(self):
        self.episode_id = None
        self.attempts = 0
        self.pending = None
        self.exchange_id = None
        self.due = None
        self.qualified_low = False
        self.reason = "NO_EPISODE"
        self.last_outcome = None
        self.requested_delay_s = None
        self.scheduled_delay_s = None
        self.reply_class = None
        self.last_announcement_id = None
        self.last_reply_exchange_id = None

    def close(self, reason):
        self.episode_id = self.pending = self.exchange_id = self.due = None
        self.qualified_low = False
        self.scheduled_delay_s = None
        self.reason = reason
        self.last_outcome = reason

    def observe(self, row, now):
        low = speech_kind(row) == "RECHARGE"
        self.qualified_low = low
        if not low:
            if self.episode_id and valid_decision(row) and not row["confirmation_pending"] and not any(
                    row.get(k) for k in ("missing", "contradictions", "critical")):
                source = row["observed"].get("source")
                if source in ("EXTERNAL_CHARGE_DECLARED", "EXTERNAL_FULL_DECLARED") and row["mode"] in (
                        "CHARGING", "EXTERNAL_POWER", "LOW_BATTERY"):
                    self.close("EXTERNAL_SUPPLY_DECLARED")
                elif row["mode"] == "NORMAL" and source == "BATTERY" and not row.get("warnings"):
                    self.close("BATTERY_NORMAL_AGAIN")
        elif self.episode_id is None:
            self.episode_id = uuid.uuid4().hex
            self.attempts = 0
            self.exchange_id = self.pending = None
            self.due = now
            self.reason = "INITIAL_REQUEST"
            self.last_outcome = None
            self.requested_delay_s = self.reply_class = self.scheduled_delay_s = None
            self.last_announcement_id = self.last_reply_exchange_id = None
        if self.pending is not None and now >= self.pending[1]:
            self.pending = None
            self.exchange_id = None
            self.scheduled_delay_s = DEFAULT_DELAY_S
            self.due = now + self.scheduled_delay_s
            self.reason = "ANNOUNCEMENT_TIMEOUT"

    def can_attempt(self, now):
        return bool(self.episode_id and self.qualified_low and self.pending is None
                    and self.attempts < MAX_ATTEMPTS and self.due is not None and now >= self.due)

    def announced(self, announcement_id, now):
        if not self.can_attempt(now):
            return False
        self.attempts += 1
        self.pending = (announcement_id, now + RESULT_TIMEOUT_S)
        self.last_announcement_id = announcement_id
        self.last_reply_exchange_id = None
        self.exchange_id = None
        self.due = None
        self.reason = "ANNOUNCEMENT_PENDING"
        self.reply_class = self.requested_delay_s = self.scheduled_delay_s = None
        return True

    def terminal(self, announcement_id, status, now, exchange_id=None):
        if self.pending is None or self.pending[0] != announcement_id:
            return False
        self.pending = None
        self.exchange_id = exchange_id if status == "TTS_CONFIRMED" else None
        self.scheduled_delay_s = DEFAULT_DELAY_S
        self.due = now + self.scheduled_delay_s
        self.reason = "WAITING_RESPONSE_OR_CHARGE" if status == "TTS_CONFIRMED" else "WAITING_AFTER_" + status
        return True

    def human_reply(self, exchange_id, result, now):
        if not self.qualified_low or self.exchange_id is None or exchange_id != self.exchange_id:
            return False
        label = result.reply_class
        if label not in ("ACCEPT", "DEFER", "REFUSE", "CLAIM_DONE"):
            return False
        delay = result.defer_seconds
        if label == "DEFER" and (type(delay) is not int or (delay != -1 and not 1 <= delay <= 900)):
            return False
        self.reply_class = label
        self.last_reply_exchange_id = exchange_id
        self.requested_delay_s = delay if label == "DEFER" and delay > 0 else None
        interval = reply_wait_s(label, delay)
        self.scheduled_delay_s = interval
        self.due = now + interval
        self.reason = {"DEFER": "WAITING_REQUESTED_DELAY", "REFUSE": "WAITING_AFTER_REFUSAL",
                       "ACCEPT": "WAITING_FOR_CONNECTION", "CLAIM_DONE": "WAITING_FOR_MEASUREMENT"}[label]
        # One accepted terminal answer per announced question. Not a physical confirmation.
        self.exchange_id = None
        return True

    def state(self, now):
        if self.episode_id is None:
            state = "IDLE"
        elif not self.qualified_low:
            state = "SUSPENDED"
        elif self.pending is not None:
            state = "ANNOUNCEMENT_PENDING"
        elif self.attempts >= MAX_ATTEMPTS:
            state = "REMINDER_LIMIT"
        elif self.can_attempt(now):
            state = "DUE"
        else:
            state = "WAITING"
        return {"episode_id": self.episode_id, "state": state, "reason": self.reason,
                "last_outcome": self.last_outcome, "qualified_low": self.qualified_low,
                "attempts": self.attempts, "max_attempts": MAX_ATTEMPTS,
                "requested_delay_s": self.requested_delay_s, "scheduled_delay_s": self.scheduled_delay_s,
                "reply_class": self.reply_class,
                "remaining_s": max(0, math.ceil(self.due - now)) if self.due is not None else None,
                "pending_announcement_id": self.pending[0] if self.pending else None,
                "reply_exchange_id": self.exchange_id,
                "last_announcement_id": self.last_announcement_id,
                "last_reply_exchange_id": self.last_reply_exchange_id,
                "charge_current_measured": False, "action_executed": False}
