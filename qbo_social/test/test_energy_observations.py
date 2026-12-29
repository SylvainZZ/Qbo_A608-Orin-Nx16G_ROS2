"""B1 portable regression tests based on the real A3 diagnostic contract."""
from pathlib import Path
import sys
from types import SimpleNamespace as N
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_social.energy_observations import EnergyObservations, GROUPS, identify

A3 = {
    "battery": {"Voltage": "12.90", "Type": "LiFePo4", "Nominal Voltage": "13.20",
                "Capacity": "10.00", "Status": "35", "Charge Mode": "4",
                "External Power": "False", "Power PC": "True", "Power Qboard": "True",
                "Charge Mode Description": "Battery operation"},
    "jetson_power": {"CPU W": "0.8 W", "SOC W": "2.6 W", "VDD_IN W": "6.8 W",
                     "VDD_IN Voltage": "5.072 V", "VDD_IN Current": "1.344 A",
                     "VDD_IN Average W": "6.8 W"},
    "jetson_temperature": dict(zip(
        ("CPU °C", "GPU °C", "SOC0 °C", "SOC1 °C", "SOC2 °C", "TJ °C"),
        ("51.6", "48.6", "50.6", "54.8", "50.1", "54.7"))),
    "jetson_load": {"FAN %": "24", "FAN RPM": "1732", "FAN Profile": "quiet",
                    "FAN Control": "close_loop", "FAN State": "Fan running", "RAM %": "13.8 %",
                    "RAM Average %": "13.7 %", "CPU %": "5.7 %", "CPU Average %": "5.3 %",
                    "GPU %": "0.0 %", "GPU Average %": "0.0 %"},
    "jetson_system": {"NVP Model": "MAXN", "Jetson Clocks": "OFF",
                      "Jtop State": "Fresh", "Jtop Age s": "0.46"},
    "profiles": {"active_profiles_count": "1", "active_profiles": "MINIMAL",
                 "tracked_profiles": "MINIMAL", "error_profiles": "none",
                 "available_profiles": "MINIMAL, VISION, VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE",
                 "disabled_profiles": "NAVIGATION", "minimal_bootstrap_state": "DISARMED",
                 "minimal_bootstrap_id": "none", "voice_bootstrap_state": "DISARMED",
                 "voice_bootstrap_id": "none",
                 **{prefix + suffix: "False" if suffix.endswith("_ready") else "PROFILE_NOT_RUNNING"
                    for prefix in ("voice", "input", "conversation")
                    for suffix in ("_bootstrap_ready", "_functional_ready", "_functional_reason")},
                 **{prefix + "_bootstrap_state": "DISARMED" for prefix in ("input", "conversation")},
                 **{prefix + "_bootstrap_id": "none" for prefix in ("input", "conversation")}},
    "controllers": {"_Controller " + name: "Disabled" if name in ("Audio", "Sensors") else "Enabled"
                    for name in ("Battery", "Base", "IMU", "LCD", "Nose", "Mouth", "Audio", "Sensors")},
}
PREFIX = {
    "battery": "battery_ctrl: ",
    "controllers": "qbo_arduqbo: ",
    **{key: "OrinA608Diag_node: " for key in A3 if key.startswith("jetson_")},
}


def status(key, updates=None, level=b"\x00", omit=(), name=None):
    group = GROUPS[key]
    values = {**A3[key], **(updates or {})}
    return N(hardware_id=group.hardware, name=name or PREFIX.get(key, "") + group.category,
             level=level, message="test", values=[
                 N(key=k, value=v) for k, v in values.items() if k not in omit
             ])


def array(items, sec=100):
    return N(header=N(stamp=N(sec=sec, nanosec=0)), status=items)


class ObservationsTest(unittest.TestCase):
    def setUp(self):
        self.obs = EnergyObservations()

    def ingest(self, items, received=0., sec=100, ros_sec=None):
        self.obs.ingest(array(items, sec), received, int((sec if ros_sec is None else ros_sec) * 1e9))

    def nominal(self):
        self.ingest([status(key) for key in A3])

    def group(self, key, now=0.):
        return self.obs.snapshot(now)["groups"][key]

    def field(self, key, field, now=0.):
        return self.group(key, now)["fields"][field]

    def test_startup_unknown_and_not_measured(self):
        snap = self.obs.snapshot(0)
        self.assertTrue(all(g["quality"] == "MISSING" for g in snap["groups"].values()))
        self.assertTrue(all(value is None for value in snap["unmeasured"].values()))

    def test_real_contract(self):
        self.nominal()
        self.assertTrue(all(g["quality"] == "VALID" for g in self.obs.snapshot(0)["groups"].values()))
        self.assertEqual(self.field("battery", "voltage_v")["value"], 12.9)
        self.assertIs(self.field("battery", "external_power")["value"], False)
        self.assertEqual(self.field("battery", "status_word")["value"], 35)
        self.assertEqual(self.field("jetson_power", "vdd_in_current_a")["value"], 1.344)
        self.assertEqual(self.field("jetson_temperature", "gpu_temp_c")["unit"], "°C")
        self.assertEqual(self.field("jetson_load", "gpu_pct")["value"], 0.0)
        self.assertEqual(self.field("profiles", "active_profiles")["value"], ["MINIMAL"])
        self.assertEqual(self.field("profiles", "error_profiles")["value"], [])
        self.assertIs(self.field("controllers", "base_enabled")["value"], True)

    def test_identity_exact(self):
        self.assertEqual(identify("Qboard_3", "battery_ctrl: Battery Status"), "battery")
        self.assertIsNone(identify("other", "battery_ctrl: Battery Status"))
        self.assertIsNone(identify("Qboard_3", "Fake Battery Status"))

    def test_warning_error_separate_from_quality(self):
        for i, level in enumerate((b"\x01", b"\x02"), start=1):
            self.ingest([status("battery", level=level)], received=i, sec=100+i)
            self.assertEqual(self.group("battery", i)["diagnostic_level"], i)
            self.assertEqual(self.field("battery", "voltage_v", i)["quality"], "VALID")

    def test_stale_status_invalidates_old_values(self):
        self.nominal()
        self.ingest([status("battery", level=b"\x03")], received=1, sec=101)
        self.assertEqual(self.group("battery", 1)["quality"], "STALE")
        self.assertIsNone(self.field("battery", "voltage_v", 1)["value"])

    def test_removal_of_key_not_cached(self):
        self.nominal()
        self.ingest([status("battery", omit=("Power PC",))], received=1, sec=101)
        self.assertEqual(self.field("battery", "power_pc", 1)["quality"], "MISSING")
        self.assertEqual(self.group("battery", 1)["quality"], "PARTIAL")

    def test_invalid_level(self):
        self.ingest([status("battery", level=b"\x04")])
        self.assertEqual(self.group("battery")["quality"], "INVALID")
        self.assertIsNone(self.group("battery")["diagnostic_level"])

    def test_bad_number_unit_boolean_and_zero(self):
        self.ingest([status("battery", {"Voltage": "NaN", "External Power": "maybe"}),
                     status("jetson_system"),
                     status("jetson_power", {"VDD_IN W": "6.8 kW", "CPU W": "0 W",
                                             "SOC W": "-1 W"})])
        self.assertEqual(self.field("battery", "voltage_v")["quality"], "INVALID")
        self.assertEqual(self.field("battery", "external_power")["quality"], "INVALID")
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w")["quality"], "INVALID")
        self.assertEqual(self.field("jetson_power", "soc_power_w")["quality"], "INVALID")
        self.assertEqual(self.field("jetson_power", "cpu_power_w")["value"], 0.0)

    def test_expiry_per_group(self):
        self.nominal()
        self.ingest([status("jetson_power"), status("jetson_system")], received=2, sec=102)
        self.assertEqual(self.field("battery", "voltage_v", 3)["quality"], "STALE")
        self.assertIsNone(self.field("battery", "voltage_v", 3)["value"])
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w", 3)["quality"], "VALID")
        self.assertEqual(self.group("profiles", 3)["quality"], "VALID")
        self.assertEqual(self.group("profiles", 6)["quality"], "STALE")

    def test_duplicate_stamp_does_not_refresh(self):
        self.nominal()
        self.ingest([status("battery", {"Voltage": "4.0"})], received=2, sec=100)
        self.assertEqual(self.field("battery", "voltage_v", 2)["value"], 12.9)
        self.assertEqual(self.group("battery", 3)["quality"], "STALE")

    def test_out_of_order_stamp_ignored(self):
        self.nominal()
        self.ingest([status("battery", {"Voltage": "4.0"})], received=1, sec=99)
        self.assertEqual(self.field("battery", "voltage_v", 1)["value"], 12.9)

    def test_old_source_stamp(self):
        self.ingest([status("battery")], ros_sec=104)
        self.assertEqual(self.group("battery")["quality"], "STALE")

    def test_future_or_zero_source_stamp(self):
        self.ingest([status("battery")], ros_sec=95)
        self.assertEqual(self.group("battery")["quality"], "INVALID")
        other = EnergyObservations()
        other.ingest(array([status("battery")], 0), 0., 100_000_000_000)
        self.assertEqual(other.snapshot(0)["groups"]["battery"]["quality"], "INVALID")

    def test_ambiguous_names_and_recovery(self):
        self.nominal()
        self.ingest([status("battery", name="other: Battery Status")], received=1, sec=101)
        self.assertEqual(self.group("battery", 1)["quality"], "AMBIGUOUS")
        self.ingest([status("battery")], received=4, sec=104)
        self.assertEqual(self.group("battery", 4)["quality"], "VALID")

    def test_duplicate_in_batch_and_duplicate_field(self):
        self.ingest([status("battery"), status("battery")])
        self.assertEqual(self.group("battery")["quality"], "AMBIGUOUS")
        duplicate = status("battery")
        duplicate.values.append(N(key="Voltage", value="1.0"))
        self.ingest([duplicate], received=1, sec=101)
        self.assertEqual(self.field("battery", "voltage_v", 1)["quality"], "INVALID")

    def test_loss_of_jtop_is_not_zero_and_cpu_ram_remain(self):
        self.ingest([status("jetson_system", {"Jtop State": "Unavailable"}),
                     status("jetson_power"), status("jetson_load")])
        self.assertEqual(self.field("jetson_system", "jtop_state")["value"], "Unavailable")
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w")["quality"], "UNAVAILABLE")
        self.assertEqual(self.field("jetson_load", "gpu_pct")["quality"], "UNAVAILABLE")
        self.assertEqual(self.field("jetson_load", "cpu_pct")["value"], 5.7)
        self.assertEqual(self.field("jetson_load", "ram_pct")["value"], 13.8)

    def test_jtop_missing_or_stamp_mismatch(self):
        self.ingest([status("jetson_power")])
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w")["quality"], "UNAVAILABLE")
        self.ingest([status("jetson_system")], received=1, sec=101)
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w", 1)["quality"], "UNAVAILABLE")
        self.ingest([status("jetson_system"), status("jetson_power")], received=2, sec=102)
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w", 2)["quality"], "VALID")

    def test_jtop_age_accumulates(self):
        self.ingest([status("jetson_system", {"Jtop Age s": "0.8"}), status("jetson_power")])
        self.assertEqual(self.field("jetson_power", "vdd_in_power_w", 2.3)["quality"], "STALE")

    def test_empty_profiles_vs_missing_and_snapshot_isolation(self):
        self.nominal()
        active = self.field("profiles", "active_profiles")
        active["value"].append("NAVIGATION")
        self.assertEqual(self.field("profiles", "active_profiles")["value"], ["MINIMAL"])
        self.ingest([status("profiles", {"active_profiles": "none"}, omit=("error_profiles",))],
                    received=1, sec=101)
        self.assertEqual(self.field("profiles", "active_profiles", 1)["value"], [])
        self.assertEqual(self.field("profiles", "error_profiles", 1)["quality"], "MISSING")


if __name__ == "__main__":
    unittest.main()
