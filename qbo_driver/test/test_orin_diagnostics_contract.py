"""Exercise the actual diagnostic callbacks with stand-ins for ROS and jtop."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

from qbo_driver.orin_metrics import OK, WARN, ERROR, Snapshot


class Status:
    def __init__(self):
        self.values = {}

    def add(self, key, value):
        self.values[key] = value

    def summary(self, level, message):
        # Reproduce the actual Humble DiagnosticStatus.level setter.
        if not isinstance(level, bytes) or len(level) != 1:
            raise AssertionError("DiagnosticStatus.level requires exactly one byte")
        self.level, self.message = level, message


class FakeNode:
    def __init__(self, name):
        self.name = name

    def declare_parameter(self, name, default):
        return types.SimpleNamespace(value=default)


class FakeUpdater:
    def __init__(self, node):
        self.tasks = {}

    def setHardwareID(self, hardware_id):
        self.hardware_id = hardware_id

    def add(self, name, callback):
        self.tasks[name] = callback


class FakeThread:
    def __init__(self, **kwargs):
        pass

    def start(self):
        pass


def load_node():
    fake_rclpy = types.ModuleType("rclpy")
    fake_node = types.ModuleType("rclpy.node")
    fake_node.Node = FakeNode
    fake_updater = types.ModuleType("diagnostic_updater")
    fake_updater.Updater = FakeUpdater
    fake_jtop = types.ModuleType("jtop")
    fake_jtop.jtop = None
    fake_psutil = types.ModuleType("psutil")
    fake_psutil.cpu_percent = lambda interval: 2.0
    fake_psutil.virtual_memory = lambda: types.SimpleNamespace(percent=12.5)
    fake_psutil.disk_usage = lambda path: types.SimpleNamespace(
        total=915*2**30, free=829*2**30, percent=5.0)
    fake_psutil.swap_memory = lambda: types.SimpleNamespace(used=0, total=7*2**30, percent=0)
    fake_psutil.boot_time = lambda: 0
    with patch.dict(sys.modules, {"rclpy": fake_rclpy, "rclpy.node": fake_node,
                                  "diagnostic_updater": fake_updater, "jtop": fake_jtop,
                                  "psutil": fake_psutil}):
        path = Path(__file__).resolve().parents[1] / "qbo_driver" / "hardwareOrinA608.py"
        spec = importlib.util.spec_from_file_location("orin_node_under_test", path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
    mod.Thread = FakeThread
    mod.network_info = lambda: ("wlan0", "192.0.2.1", True)
    return mod


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_node()
        self.node = self.mod.OrinA608Diagnostics()
        self.stats = {"Power VDD_CPU_GPU_CV": 1053, "Power VDD_SOC": 2633,
                      "Power TOT": 7100, "Temp cpu": 52.406, "Temp gpu": 49.406,
                      "GPU": 0.0, "Fan pwmfan0": 25.1, "nvp model": "MAXN"}
        self.fan = {"pwmfan": {"rpm": [1760], "speed": [25.1], "profile": "quiet"}}
        self.power = {"tot": {"volt": 5072, "curr": 1400, "avg": 6906}}
        self.now = 0.0
        self.node.cache.now = lambda: self.now
        self.node.cache.started = self.now

    def sample(self):
        self.node.cache.put(Snapshot(self.now, self.stats.copy(), self.fan, self.power, {}))

    def run_tasks(self, status_type=Status):
        result = {}
        for name, callback in self.node.updater.tasks.items():
            status = status_type()
            result[name] = callback(status)
        return result

    def test_existing_names_and_keys(self):
        self.sample()
        result = self.run_tasks()
        self.assertEqual(self.node.updater.hardware_id, "orin-nx-16g")
        for name, keys in {
            "A608 Power": ("CPU W", "SOC W", "VDD_IN W"),
            "A608 Temp": ("CPU °C", "GPU °C"),
            "A608 Fan/RAM/CPU": ("FAN %", "RAM %", "CPU %", "GPU %"),
            "A608 Network": ("Hostname", "IP Address"),
        }.items():
            self.assertEqual(result[name].level, bytes((OK,)))
            for key in keys:
                self.assertIn(key, result[name].values)
        self.assertEqual(result["A608 Power"].values["VDD_IN W"], "7.1 W")
        self.assertEqual(result["A608 Fan/RAM/CPU"].values["FAN RPM"], "1760")
        self.assertEqual(result["A608 System"].values["NVP Model"], "MAXN")
        self.assertEqual(result["A608 Storage"].level, bytes((OK,)))
        self.assertEqual(len(result), 6)

    def test_jtop_worker_reads_dict_like_fan(self):
        class GenericInterface:
            """jtop Fan exposes items() but does not inherit dict."""
            def __init__(self, data):
                self.data = data

            def items(self):
                return self.data.items()

        class Jetson:
            def __init__(jetson):
                jetson.stats = self.stats
                jetson.fan = GenericInterface(self.fan)
                jetson.power = self.power
                jetson.temperature = {}
                jetson.first = True

            def __enter__(jetson):
                return jetson

            def __exit__(jetson, *args):
                pass

            def ok(jetson):
                if jetson.first:
                    jetson.first = False
                    return True
                self.node.stop_event.set()
                return False

        self.mod.jtop = lambda **kwargs: Jetson()
        self.node._collect_jtop()
        result = self.run_tasks()["A608 Fan/RAM/CPU"]
        self.assertEqual(result.level, bytes((OK,)))
        self.assertEqual(result.values["FAN RPM"], "1760")
        self.assertEqual(result.values["FAN Profile"], "quiet")
        self.assertEqual(self.mod.as_dict(None), {})

    def test_missing_gpu_not_ok(self):
        del self.stats["GPU"]
        self.sample()
        status = self.run_tasks()["A608 Fan/RAM/CPU"]
        self.assertEqual(status.level, bytes((WARN,)))
        self.assertEqual(status.values["GPU %"], "n/a")

    def test_missing_or_stale_data_not_republished(self):
        self.sample()
        self.run_tasks()
        self.now = 11
        result = self.run_tasks()
        self.assertEqual(result["A608 Power"].level, bytes((ERROR,)))
        self.assertEqual(result["A608 Power"].values["VDD_IN W"], "n/a")
        self.assertEqual(result["A608 Temp"].values["CPU °C"], "n/a")
        self.assertEqual(result["A608 System"].values["Jtop State"], "Unavailable")
        self.assertEqual(result["A608 Storage"].level, bytes((OK,)))
        self.sample()
        self.assertEqual(self.run_tasks()["A608 Power"].level, bytes((OK,)))

    def test_missing_power_or_temperature(self):
        del self.stats["Power TOT"]
        del self.stats["Temp gpu"]
        self.sample()
        result = self.run_tasks()
        self.assertEqual(result["A608 Power"].level, bytes((ERROR,)))
        self.assertEqual(result["A608 Temp"].level, bytes((ERROR,)))

    def test_real_humble_diagnostic_message_when_available(self):
        try:
            from diagnostic_updater import DiagnosticStatusWrapper, Updater
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
            from builtin_interfaces.msg import Time
            from rclpy.serialization import serialize_message
        except ModuleNotFoundError as exc:
            self.skipTest(f"ROS 2 message integration unavailable: {exc}")

        # Exercise the installed Updater.publish implementation, which converts
        # wrapper subclasses into exact generated DiagnosticStatus messages.
        # A fake publisher serializes the real outgoing array, no ROS graph needed.
        def serialize_statuses(results):
            published = []

            def publish(message):
                self.assertIs(type(message), DiagnosticArray)
                self.assertTrue(all(type(msg) is DiagnosticStatus for msg in message.status))
                serialize_message(message)
                published.append(message)

            clock = types.SimpleNamespace(
                now=lambda: types.SimpleNamespace(to_msg=lambda: Time()))
            transport = types.SimpleNamespace(
                node=types.SimpleNamespace(get_clock=lambda: clock),
                node_name="OrinA608Diag_node",
                publisher=types.SimpleNamespace(publish=publish))
            for name, status in results.items():
                status.name = name
                status.hardware_id = self.node.updater.hardware_id
            Updater.publish(transport, list(results.values()))
            self.assertEqual(len(published), 1)
            self.assertEqual(len(published[0].status), len(results))

        # Real ROS objects, simulated inputs: no ROS executor or jtop required.
        self.sample()
        result = self.run_tasks(DiagnosticStatusWrapper)
        self.assertEqual(result["A608 Power"].level, bytes((OK,)))
        serialize_statuses(result)

        del self.stats["GPU"]
        self.sample()
        result = self.run_tasks(DiagnosticStatusWrapper)
        self.assertEqual(result["A608 Fan/RAM/CPU"].level, bytes((WARN,)))
        serialize_statuses(result)

        self.now = 11
        result = self.run_tasks(DiagnosticStatusWrapper)
        self.assertEqual(result["A608 Power"].level, bytes((ERROR,)))
        serialize_statuses(result)

    def test_gpu_zero_not_missing_and_duplicate_not_added(self):
        self.sample()
        self.run_tasks()
        self.run_tasks()
        self.assertEqual(len(self.node.histories["gpu"].values), 1)
        self.assertEqual(self.node.histories["gpu"].average(), 0.0)


if __name__ == "__main__":
    unittest.main()
