"""Portable tests of the read-only A3 acquisition helper (no ROS required)."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace as N
import unittest

SPEC = importlib.util.spec_from_file_location(
    "probe_energy_a3", Path(__file__).resolve().parents[1] / "scripts" / "probe_energy_a3.py"
)
probe = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(probe)

KEY = ("Qboard_3", "Battery Status")


def sample(level=b"\x00", name="battery_ctrl: Battery Status", omit=()):
    values = [
        N(key=field, value="12.90" if field == "Voltage" else "test")
        for field in probe.GROUPS[KEY][1] if field not in omit
    ]
    return N(header=N(stamp=N(sec=1, nanosec=0)), status=[
        N(hardware_id=KEY[0], name=name, values=values, level=level)
    ])


class AcquisitionTest(unittest.TestCase):
    def setUp(self):
        self.records = {}

    def add(self, msg, now):
        probe.ingest(self.records, msg, now)

    def reason(self, now):
        return probe.acquisition_reason(KEY, self.records.get(KEY), now)

    def nominal(self):
        for now in range(3):
            self.add(sample(), now)

    def test_exact_identity_with_prefix(self):
        self.assertEqual(probe.identify(*KEY), KEY)
        self.assertEqual(probe.identify(KEY[0], "battery_ctrl: Battery Status"), KEY)
        self.assertIsNone(probe.identify("other", "battery_ctrl: Battery Status"))
        self.assertIsNone(probe.identify(KEY[0], "Not Battery Status"))

    def test_no_data(self):
        self.assertEqual(self.reason(0), "NO_MESSAGES")

    def test_insufficient_messages(self):
        self.add(sample(), 0)
        self.assertEqual(self.reason(0), "TOO_FEW_MESSAGES")

    def test_nominal_and_expired(self):
        self.nominal()
        self.assertEqual(self.reason(2), "PASS")
        self.assertEqual(self.reason(6), "RECEPTION_EXPIRED")

    def test_stale_not_a_valid_measurement(self):
        self.nominal()
        msg = sample(level=b"\x03")
        msg.status[0].values[0].value = "0.0"
        self.add(msg, 3)
        self.assertEqual(self.reason(3), "STALE_OR_INVALID_LEVEL")
        self.assertEqual(self.records[KEY]["ranges"]["Voltage"], (12.9, 12.9))

    def test_missing_fields_not_cached(self):
        self.nominal()
        self.add(sample(omit=("External Power",)), 3)
        self.assertEqual(self.reason(3), "MISSING_FIELDS:External Power")
        self.assertNotIn("External Power", self.records[KEY]["values"])

    def test_ambiguous_names(self):
        self.nominal()
        self.add(sample(name="second_controller: Battery Status"), 3)
        self.assertEqual(self.reason(3), "AMBIGUOUS_SOURCE")

    def test_humble_levels_and_numeric(self):
        self.assertEqual(probe.level_number(b"\x00"), 0)
        self.assertEqual(probe.level_number(b"\x03"), 3)
        self.assertIsNone(probe.level_number(b""))
        self.assertIsNone(probe.level_number(True))
        self.assertEqual(probe.numeric("6.8 W"), 6.8)
        self.assertIsNone(probe.numeric("nan W"))
        self.assertIsNone(probe.numeric("n/a"))


if __name__ == "__main__":
    unittest.main()
