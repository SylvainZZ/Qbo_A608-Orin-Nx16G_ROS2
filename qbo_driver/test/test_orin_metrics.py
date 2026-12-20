"""Portable regression tests: python3 -m unittest discover -s test -p test_orin*.py."""
import unittest
from qbo_driver.orin_metrics import (
    OK, WARN, ERROR, FanMonitor, History, Snapshot, SnapshotCache,
    fan_feedback, high_level, number, validate_thresholds,
)


class MetricsTests(unittest.TestCase):
    def test_numeric_validation(self):
        for invalid in (None, True, "OFF", float("nan"), float("inf"), -1, 101):
            self.assertIsNone(number(invalid, upper=100))
        self.assertEqual(number(0), 0)
        self.assertEqual(number("25.1", upper=100), 25.1)
        self.assertEqual(number(-5, lower=-40), -5)

    def test_exact_threshold_boundaries(self):
        self.assertEqual(high_level(79.9, 80, 95), OK)
        self.assertEqual(high_level(80, 80, 95), WARN)
        self.assertEqual(high_level(95, 80, 95), ERROR)
        self.assertEqual(high_level(None, 80, 95), WARN)

    def test_fan_real_qbo_structure(self):
        fan = {"pwmfan": {"speed": [25.098039], "rpm": [1760],
                          "profile": "quiet", "control": "close_loop"}}
        self.assertEqual(fan_feedback({}, fan), (25.098039, 1760, "quiet", "close_loop"))
        self.assertEqual(fan_feedback({"Fan pwmfan0": 25}, {}), (25, None, "n/a", "n/a"))

    def test_fan_idle_and_running(self):
        monitor = FanMonitor()
        self.assertEqual(monitor.evaluate(0, 0, 0)[0], OK)
        self.assertEqual(monitor.evaluate(10, 800, 1)[0], OK)

    def test_fan_stall_delay_recovery(self):
        monitor = FanMonitor(5)
        self.assertEqual(monitor.evaluate(25, 0, 0)[0], WARN)
        self.assertEqual(monitor.evaluate(25, 0, 4.99)[0], WARN)
        self.assertEqual(monitor.evaluate(25, 0, 5)[0], ERROR)
        self.assertEqual(monitor.evaluate(25, 1760, 6)[0], OK)
        self.assertEqual(monitor.evaluate(25, 0, 7)[0], WARN)

    def test_missing_tach_resets_stall(self):
        monitor = FanMonitor()
        monitor.evaluate(25, 0, 0)
        self.assertEqual(monitor.evaluate(25, None, 4)[0], WARN)
        self.assertEqual(monitor.evaluate(25, 0, 8)[0], WARN)

    def test_history_window(self):
        history = History(60)
        self.assertEqual(history.update(0, 0), 0)
        self.assertEqual(history.update(100, 30), 50)
        self.assertEqual(history.update(None, 61), 100)
        self.assertIsNone(history.update(None, 91))

    def test_cache_timeout_and_recovery(self):
        t = [0.0]
        cache = SnapshotCache(lambda: t[0])
        self.assertEqual(cache.get(3, 10)[2], WARN)
        cache.put(Snapshot(0, {"GPU": 0.0}, {}, {}, {}))
        self.assertEqual(cache.get(3, 10)[2], OK)
        t[0] = 3
        self.assertIsNone(cache.get(3, 10)[0])
        self.assertEqual(cache.get(3, 10)[2], WARN)
        t[0] = 10
        self.assertEqual(cache.get(3, 10)[2], ERROR)
        cache.put(Snapshot(10, {"GPU": 0.0}, {}, {}, {}))
        self.assertEqual(cache.get(3, 10)[2], OK)

    def test_cache_disconnect_does_not_refresh_age(self):
        t = [0.0]
        cache = SnapshotCache(lambda: t[0])
        cache.put(Snapshot(0, {"GPU": 1}, {}, {}, {}))
        cache.fail("disconnected")
        self.assertEqual(cache.get(3, 10)[2], WARN)
        self.assertIsNone(cache.get(3, 10)[0])
        t[0] = 11
        cache.fail("retry failed")
        self.assertEqual(cache.get(3, 10)[2], ERROR)

    def test_validate_params(self):
        validate_thresholds([("cpu", 80, 95), ("power", 40, 60)], 3, 10, 5)
        for pairs, warning, error, delay in [
            ([("cpu", 95, 80)], 3, 10, 5),
            ([("cpu", 80, 101)], 3, 10, 5),
            ([], 10, 3, 5),
            ([], 3, 10, 0),
        ]:
            with self.assertRaises(ValueError):
                validate_thresholds(pairs, warning, error, delay)


if __name__ == "__main__":
    unittest.main()
