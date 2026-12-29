"""Behavior Engine's energy-only proposals. No hardware I/O or mode arbitration."""
from copy import deepcopy
import math

from qbo_social.energy_policy import RECOMMENDATIONS

TIMEOUT_S = 3.0
PROPOSALS = {
    "VERIFY_OBSERVATIONS": ("ENERGY_VERIFY_OBSERVATIONS", 0.6,
                            "Je ne dispose pas d'informations énergétiques suffisantes."),
    "REQUEST_OPERATOR_ATTENTION": ("ENERGY_OPERATOR_ATTENTION", 1.0,
                                   "Mon état énergétique nécessite une intervention."),
    "REQUEST_RECHARGE": ("ENERGY_REQUEST_RECHARGE", 0.8,
                         "Ma batterie est signalée faible. J'ai besoin d'une recharge."),
    "CONSIDER_ENERGY_SAVING": ("ENERGY_SAVING_RECOMMENDATION", 0.7,
                               "Un diagnostic de température recommande de réduire mon activité."),
}
MONITORING = {
    "CONTINUE_MONITORING": "Mon fonctionnement sur batterie est cohérent.",
    "MONITOR_DECLARED_CHARGE": "Une charge est déclarée par mon contrôleur ; son courant n'est pas mesuré.",
    "MONITOR_EXTERNAL_SUPPLY": "Mon contrôleur déclare la batterie pleine, sans mesure de pourcentage.",
}


def finite(value):
    try:
        return type(value) in (float, int) and math.isfinite(value)
    except OverflowError:
        return False


def valid_decision(row):
    if not isinstance(row, dict):
        return False
    if (type(row.get("schema_version")) is not int or row["schema_version"] != 1
            or row.get("observation_only") is not True or row.get("action_executed") is not False
            or row.get("intent_published") is not False):
        return False
    mode, candidate = row.get("mode"), row.get("candidate_mode")
    if (not isinstance(mode, str) or not isinstance(candidate, str)
            or mode not in RECOMMENDATIONS or candidate not in RECOMMENDATIONS):
        return False
    pending = row.get("confirmation_pending")
    reason, codes = row.get("mode_reason"), row.get("reason_codes")
    if (type(pending) is not bool or pending != (mode != candidate)
            or not isinstance(reason, str) or not 1 <= len(reason) <= 128
            or not isinstance(codes, list) or not 1 <= len(codes) <= 32
            or not all(isinstance(code, str) and 1 <= len(code) <= 128 for code in codes)
            or reason != ("CONFIRMATION_PENDING" if pending else codes[0])):
        return False
    observed = row.get("observed")
    if not isinstance(observed, dict):
        return False
    if any(key not in observed or observed[key] is not None for key in (
            "battery_current_a", "battery_soc_pct", "robot_total_power_w", "remaining_runtime_min")):
        return False
    expected = RECOMMENDATIONS[mode]
    if mode == "LOW_BATTERY" and observed.get("source") == "EXTERNAL_CHARGE_DECLARED":
        expected = "MONITOR_DECLARED_CHARGE"
    return row.get("recommendation") == expected


class EnergyBehavior:
    """Consumes the manager's decision, proposes only, once per episode.

    Initial/missing data is visible immediately but a verification proposal
    waits for a grace period. Noncritical recurrences are rate-limited.
    A new critical episode bypasses that cooldown. No periodic repeats.
    """

    def __init__(self, unknown_grace_s=15.0, cooldown_s=120.0):
        if not finite(unknown_grace_s) or not 1 <= unknown_grace_s <= 120:
            raise ValueError("unknown_grace_s must be 1..120")
        if not finite(cooldown_s) or not 0 <= cooldown_s <= 3600:
            raise ValueError("cooldown_s must be 0..3600")
        self.grace, self.cooldown = unknown_grace_s, cooldown_s
        self.row = None
        self.stamp = None
        self.received = None
        self.transit = 0.0
        self.episode = None
        self.episode_since = None
        self.sent = False
        self.last_sent = {}

    def accept(self, row, stamp_ns, now_s, ros_now_ns):
        if (type(stamp_ns) is not int or stamp_ns <= 0 or type(ros_now_ns) is not int
                or not finite(now_s) or (self.stamp is not None and stamp_ns <= self.stamp)
                or (self.received is not None and now_s < self.received)):
            return False
        transit = (ros_now_ns - stamp_ns) / 1e9
        if not -2.0 <= transit < TIMEOUT_S or not valid_decision(row):
            return False
        self.row, self.stamp, self.received, self.transit = (
            deepcopy(row), stamp_ns, now_s, max(0.0, transit))
        return True

    def evaluate(self, now_s):
        if not finite(now_s) or (self.received is not None and now_s < self.received):
            raise ValueError("invalid monotonic behavior time")
        fresh = self.row is not None and self.transit + now_s - self.received < TIMEOUT_S
        if fresh:
            row = self.row
            mode, candidate = row["mode"], row["candidate_mode"]
            recommendation, reason = row["recommendation"], row["mode_reason"]
            pending, codes = row["confirmation_pending"], list(row["reason_codes"])
        else:
            mode = candidate = "INSUFFICIENT_INFORMATION"
            recommendation = "VERIFY_OBSERVATIONS"
            reason = "DECISION_MISSING" if self.row is None else "DECISION_STALE"
            pending, codes = False, [reason]

        proposal = None
        if pending:
            # Do not create a new proposal while the manager is confirming a
            # less restrictive candidate; preserve the existing episode.
            disposition = "CONFIRMATION_PENDING"
            explanation = "Je vérifie la stabilité de mon état énergétique."
        elif recommendation in PROPOSALS:
            if self.episode != recommendation:
                self.episode, self.episode_since, self.sent = recommendation, now_s, False
            intent_type, priority, explanation = PROPOSALS[recommendation]
            if self.sent:
                disposition = "ALREADY_PROPOSED"
            elif recommendation == "VERIFY_OBSERVATIONS" and now_s - self.episode_since < self.grace:
                disposition = "STARTUP_OR_LOSS_GRACE"
            elif (recommendation != "REQUEST_OPERATOR_ATTENTION"
                  and now_s - self.last_sent.get(recommendation, -math.inf) < self.cooldown):
                disposition = "COOLDOWN"
            else:
                disposition = "PROPOSED"
                self.sent = True
                self.last_sent[recommendation] = now_s
                proposal = {
                    "intent_type": intent_type, "priority": priority,
                    "reason": reason, "text": explanation, "mode": mode,
                    "recommendation": recommendation, "reason_codes": codes,
                    "executable": False, "observation_only": True, "action_executed": False,
                    "speech_allowed": False,
                }
        else:
            self.episode, self.episode_since, self.sent = None, None, False
            disposition = "MONITORING"
            explanation = MONITORING[recommendation]
        status = {
            "schema_version": 1, "mode": mode, "candidate_mode": candidate,
            "decision_fresh": fresh, "decision_stamp_ns": self.stamp if fresh else None,
            "reason": reason, "reason_codes": codes, "recommendation": recommendation,
            "disposition": disposition, "explanation": explanation,
            "proposal_type": PROPOSALS[recommendation][0] if recommendation in PROPOSALS and not pending else None,
            "observation_only": True, "executable": False, "action_executed": False,
            "speech_allowed": False,
        }
        return status, proposal
