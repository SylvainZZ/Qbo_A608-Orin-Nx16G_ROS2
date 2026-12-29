"""Restricted energy speech vocabulary and admission; no ROS/hardware here."""
import sqlite3
import time
from pathlib import Path
import uuid

from qbo_social.energy_behavior import valid_decision

PHRASES = {
    "RECHARGE": "Ma batterie est faible. Peux-tu me brancher sur mon chargeur ? Sans recharge, je risque de m'arrêter.",
    "BATTERY_CRITICAL": "Mon contrôleur signale une batterie critique. Je risque de m'arrêter. Vérifie mon alimentation, s'il te plaît.",
    "THERMAL_CRITICAL": "Mon contrôleur signale une température critique. J'ai besoin d'une intervention.",
    "TEST": "Ceci est un essai de ma surveillance énergétique. Si ma batterie devient faible, je te demanderai de la recharger.",
}
INTENT = "ENERGY_ANNOUNCE"
TEST_INTENT = "ENERGY_ANNOUNCE_TEST"
NOMINAL = {"NORMAL", "CHARGING", "EXTERNAL_POWER"}
RECHARGE_MIN_EXPLICIT_DELAY_S = 60
DEFAULT_SPEECH_COOLDOWN_S = 120


def speech_kind(row):
    """Select only a qualified existing management decision, not a second policy."""
    if not valid_decision(row) or row["confirmation_pending"]:
        return None
    codes = row["reason_codes"]
    if row["mode"] == "CRITICAL" and row["recommendation"] == "REQUEST_OPERATOR_ATTENTION":
        if "BATTERY_CONTROLLER_EMPTY" in codes:
            return "BATTERY_CRITICAL"
        if "JETSON_TEMPERATURE_DIAGNOSTIC_ERROR" in codes:
            return "THERMAL_CRITICAL"
    if (row["mode"] == "LOW_BATTERY" and row["recommendation"] == "REQUEST_RECHARGE"
            and row["observed"].get("source") == "BATTERY"
            and "BATTERY_CONTROLLER_LOW" in codes
            and not any(row.get(k) for k in ("missing", "contradictions", "critical"))):
        return "RECHARGE"
    return None


def voice_ready(row):
    if not valid_decision(row):
        return False
    profiles = row["observed"].get("active_profiles")
    return (isinstance(profiles, list) and all(isinstance(p, str) for p in profiles)
            and {"MINIMAL", "VOICE_OUTPUT"}.issubset(profiles))


def test_ready(row):
    return (voice_ready(row) and not row["confirmation_pending"] and row["mode"] in NOMINAL
            and not any(row.get(k) for k in ("missing", "contradictions", "critical", "warnings")))


class SpeechLedger:
    """Durably rate-limit attempts across service restarts in the same boot.

    Claims are written BEFORE any service call, including failure. Separate
    kind keys let a critical alert escalate immediately after a low warning.
    """
    def __init__(self, path=None, boot_id_file="/proc/sys/kernel/random/boot_id", clock=time.monotonic):
        self.path = Path(path) if path else Path.home() / ".local/state/qbo_social/energy_speech.sqlite3"
        self.boot_id_file, self.clock = Path(boot_id_file), clock

    def claim(self, kind, interval=None):
        if kind not in PHRASES:
            return False
        minimum = (RECHARGE_MIN_EXPLICIT_DELAY_S if kind == "RECHARGE"
                   else DEFAULT_SPEECH_COOLDOWN_S)
        interval = minimum if interval is None else max(minimum, interval)
        boot = self.boot_id_file.read_text(encoding="ascii").strip()
        if str(uuid.UUID(boot)) != boot:
            raise ValueError("Invalid Linux boot ID")
        self.path.parent.mkdir(parents=True, mode=0o700, exist_ok=True)
        now = self.clock()
        db = sqlite3.connect(self.path, timeout=1.0, isolation_level=None)
        try:
            db.execute("CREATE TABLE IF NOT EXISTS attempts (boot TEXT, kind TEXT, at REAL, PRIMARY KEY (boot, kind))")
            db.execute("BEGIN IMMEDIATE")
            last = db.execute("SELECT at FROM attempts WHERE boot=? AND kind=?", (boot, kind)).fetchone()
            if last is not None and (now < last[0] or now - last[0] < interval):
                db.rollback()
                return False
            db.execute("INSERT OR REPLACE INTO attempts VALUES (?, ?, ?)", (boot, kind, now))
            db.commit()
            return True
        finally:
            db.close()

