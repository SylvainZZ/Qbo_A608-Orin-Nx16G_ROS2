"""D5 speech selection and persistent rate-limit; isolated replay, no hardware."""
import tempfile
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from test_energy_policy import Replay, LOW, EMPTY, CHARGE_CC
from qbo_social.energy_speech import PHRASES, SpeechLedger, speech_kind, voice_ready, test_ready


VOICE = {"active_profiles_count": "2", "active_profiles": "MINIMAL, VOICE_OUTPUT",
         "tracked_profiles": "MINIMAL, VOICE_OUTPUT"}


class SpeechTest(unittest.TestCase):
    def test_low_requests_charge_and_critical_escalates(self):
        r = Replay()
        low = r.send(0, **LOW, profile=VOICE)
        self.assertEqual(speech_kind(low), "RECHARGE")
        self.assertTrue(voice_ready(low))
        self.assertIn("risque", PHRASES["RECHARGE"])
        critical = r.send(1, **EMPTY, profile=VOICE)
        self.assertEqual(speech_kind(critical), "BATTERY_CRITICAL")

    def test_declared_charge_does_not_repeat_recharge(self):
        row = Replay().send(0, battery={**CHARGE_CC, "Voltage": "12.10"},
                            battery_level=1, message="Battery Controller: Low battery", profile=VOICE)
        self.assertEqual(row["recommendation"], "MONITOR_DECLARED_CHARGE")
        self.assertIsNone(speech_kind(row))

    def test_temperature_critical_is_not_recharge(self):
        row = Replay().send(0, temp_level=2, profile=VOICE)
        self.assertEqual(speech_kind(row), "THERMAL_CRITICAL")

    def test_unknown_or_normal_does_not_speak(self):
        row = Replay().send(0, omit_groups=("battery",), profile=VOICE)
        self.assertIsNone(speech_kind(row))
        self.assertFalse(test_ready(row))
        row = Replay().stable(profile=VOICE)
        self.assertIsNone(speech_kind(row))
        self.assertTrue(test_ready(row))
        self.assertFalse(test_ready(Replay().stable()))

    def test_persistent_cooldown_and_critical_independent(self):
        with tempfile.TemporaryDirectory() as temp:
            path, boot = Path(temp)/"ledger.sqlite3", Path(temp)/"boot"
            boot.write_text("00000000-0000-4000-8000-000000000001")
            now = [0.]
            def make():
                return SpeechLedger(path, boot, lambda: now[0])
            self.assertTrue(make().claim("RECHARGE"))
            self.assertFalse(make().claim("RECHARGE"))
            self.assertTrue(make().claim("BATTERY_CRITICAL"))
            self.assertFalse(make().claim("bad"))
            now[0] = 59.99
            self.assertFalse(make().claim("RECHARGE"))
            self.assertFalse(make().claim("RECHARGE", interval=0))
            now[0] = 60.
            self.assertTrue(make().claim("RECHARGE"))
            self.assertFalse(make().claim("BATTERY_CRITICAL"))
            now[0] = 120.
            self.assertTrue(make().claim("RECHARGE"))
            self.assertTrue(make().claim("BATTERY_CRITICAL"))
            boot.write_text("00000000-0000-4000-8000-000000000002")
            self.assertTrue(make().claim("RECHARGE"))


if __name__ == "__main__":
    unittest.main()

