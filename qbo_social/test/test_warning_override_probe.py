"""Portable checks of the explicit warning qualification, no ROS or hardware."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest

SPEC = importlib.util.spec_from_file_location(
    "probe_warning", Path(__file__).resolve().parents[1] / "scripts" / "probe_recharge_d6_5.py")
probe = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(probe)


def diag(**changes):
    values = {"Voltage": "13.10", "Warning Threshold V": "12.20",
              "Warning Threshold Requested V": "12.20", "Warning Threshold Baseline V": "12.20",
              "Warning Threshold Limit V": "14.20", "Critical Threshold V": "11.50",
              "Warning Threshold Valid": "True", "Warning Threshold Override": "False",
              "External Power": "False", "Charge Mode": "4"}
    values.update(changes)
    return SimpleNamespace(hardware_id="Qboard_3", name="battery_ctrl: Battery Status",
                           message="Battery Controller: Battery OK", level=b"\x00",
                           values=[SimpleNamespace(key=k, value=v) for k,v in values.items()])


class WarningProbeTest(unittest.TestCase):
    def test_select_only_above_measured_and_bounded(self):
        sample = probe.warning_fields(diag())
        target = probe.select_warning(sample)
        self.assertAlmostEqual(target, 13.3)
        self.assertGreater(target, sample["voltage"])
        self.assertLessEqual(target, sample["limit"])
        for bad in (diag(Voltage="12.20"), diag(Voltage="14.18"), diag(**{"External Power": "True"}),
                    diag(**{"Warning Threshold Override": "True"})):
            with self.assertRaises(RuntimeError):
                probe.select_warning(probe.warning_fields(bad))

    def test_reject_invalid_ambiguous_or_old_diagnostic(self):
        for bad in (diag(Voltage="NaN"), diag(**{"Warning Threshold Valid": "False"}),
                    diag(**{"Warning Threshold Requested V": "11.60"})):
            self.assertIsNone(probe.warning_fields(bad))
        sample = diag()
        sample.values.append(sample.values[0])
        self.assertIsNone(probe.warning_fields(sample))
        self.assertIsNone(probe.warning_fields(SimpleNamespace(hardware_id="other", name="battery_ctrl: Battery Status")))

    def test_indeterminate_set_still_marks_restore_needed(self):
        o = probe.WarningOverride.__new__(probe.WarningOverride)
        o.attempted = False
        o.current = lambda: probe.warning_fields(diag())
        o.parameters = lambda: (12.2, 11.5)
        def fail(_):
            raise RuntimeError("RPC timeout")
        o.set_warning = fail
        with self.assertRaises(RuntimeError):
            o.arm()
        self.assertTrue(o.attempted)
        calls = []
        o.set_warning = calls.append
        o.executor = SimpleNamespace(spin_once=lambda **_: None)
        self.assertTrue(o.restore())
        self.assertEqual(calls, [12.2])


if __name__ == "__main__":
    unittest.main(verbosity=2)
