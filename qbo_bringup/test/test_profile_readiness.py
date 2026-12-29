"""D6 readiness from synthetic diagnostics (no ROS/power commands)."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace as N
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_bringup.profile_readiness import ProfileReadiness, CONTRACTS, dependent_ready


def diagnostic(profile, sec, changes=None, level=0, hardware=None, duplicate=False):
    expected_hw, name, fields = CONTRACTS[profile]
    values = {k: v[0] for k, v in fields.items()}
    for key, value in (changes or {}).items():
        if value is None:
            values.pop(key, None)
        else:
            values[key] = value
    status = N(hardware_id=hardware or expected_hw, name=name, level=bytes([level]),
               values=[N(key=k, value=v) for k,v in values.items()])
    return N(header=N(stamp=N(sec=sec, nanosec=0)), status=[status, status] if duplicate else [status])


class ReadinessTest(unittest.TestCase):
    def setUp(self):
        self.obs = ProfileReadiness()

    def ingest(self, profile, t, **kwargs):
        self.obs.ingest(diagnostic(profile, 100+t, **kwargs), t, (100+t)*10**9)

    def ready(self, profile, t):
        return self.obs.status(profile, t, (100+t)*10**9)[0]

    def test_requires_two_fresh_samples_and_expires(self):
        for profile in CONTRACTS:
            self.ingest(profile, 0)
            self.assertFalse(self.ready(profile, 0))
            self.ingest(profile, 1)
            self.assertTrue(self.ready(profile, 1))
            self.assertFalse(self.ready(profile, 5))

    def test_repeat_does_not_confirm_or_refresh(self):
        self.ingest("VOICE_OUTPUT", 0)
        self.obs.ingest(diagnostic("VOICE_OUTPUT", 100), 1, 101*10**9)
        self.assertFalse(self.ready("VOICE_OUTPUT", 1))
        self.ingest("VOICE_OUTPUT", 2)
        self.assertTrue(self.ready("VOICE_OUTPUT", 2))
        self.obs.ingest(diagnostic("VOICE_OUTPUT", 102), 5, 105*10**9)
        self.assertFalse(self.ready("VOICE_OUTPUT", 6))

    def test_bad_field_identity_duplicate_stale_and_recovery(self):
        profile = "VOICE_INPUT"
        self.ingest(profile, 0); self.ingest(profile, 1)
        self.assertTrue(self.ready(profile, 1))
        for t, kwargs in enumerate((
            dict(changes={"Transcript logging": "True"}), dict(changes={"Route verified": "False"}),
            dict(hardware="other"), dict(duplicate=True), dict(level=1),
            dict(changes={"Audio stream": None})), 2):
            self.ingest(profile, t, **kwargs)
            self.assertFalse(self.ready(profile, t))
        self.ingest(profile, 8)
        self.assertFalse(self.ready(profile, 8))
        self.ingest(profile, 9)
        self.assertTrue(self.ready(profile, 9))
        self.obs.reset()
        self.assertFalse(self.ready(profile, 9))

    def test_speaking_or_aiml_unavailable_inhibit(self):
        self.ingest("VOICE_OUTPUT", 0)
        self.ingest("VOICE_OUTPUT", 1, changes={"Active": "True"})
        self.assertFalse(self.ready("VOICE_OUTPUT", 1))
        self.ingest("CONVERSATION_ENGINE", 2)
        self.ingest("CONVERSATION_ENGINE", 3, changes={"Ready": "False"})
        self.assertFalse(self.ready("CONVERSATION_ENGINE", 3))

    def test_exact_prefix_gates(self):
        running = 2
        self.assertTrue(dependent_ready("VOICE_OUTPUT", {"MINIMAL": running}, running, {}))
        self.assertFalse(dependent_ready("VOICE_INPUT", {"MINIMAL": running}, running, {}))
        prefix = {"MINIMAL": running, "VOICE_OUTPUT": running}
        self.assertFalse(dependent_ready("VOICE_INPUT", prefix, running, {}))
        self.assertTrue(dependent_ready("VOICE_INPUT", prefix, running, {"VOICE_OUTPUT": True}))
        self.assertFalse(dependent_ready("CONVERSATION_ENGINE", prefix, running, {"VOICE_OUTPUT": True}))
        prefix["VOICE_INPUT"] = running
        self.assertFalse(dependent_ready("CONVERSATION_ENGINE", prefix, running, {"VOICE_OUTPUT": True}))
        self.assertTrue(dependent_ready("CONVERSATION_ENGINE", prefix, running,
                                        {"VOICE_OUTPUT": True, "VOICE_INPUT": True}))
        prefix["VISION"] = running
        self.assertFalse(dependent_ready("CONVERSATION_ENGINE", prefix, running,
                                         {"VOICE_OUTPUT": True, "VOICE_INPUT": True}))
        self.assertFalse(dependent_ready("NAVIGATION", {"MINIMAL": running}, running, {}))


if __name__ == "__main__":
    unittest.main(verbosity=2)
