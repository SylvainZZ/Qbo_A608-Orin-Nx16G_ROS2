"""Bootstrap admission, independent of ROS and hardware."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_bringup.bootstrap_gate import BootstrapGate


class GateTest(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.gate = BootstrapGate(lambda: self.now)

    def test_initial_disarmed(self):
        self.assertEqual(self.gate.snapshot(), ("DISARMED", "none"))
        self.assertFalse(self.gate.consume("x", True))

    def test_one_shot(self):
        self.assertTrue(self.gate.arm(True))
        arm_id = self.gate.snapshot()[1]
        self.assertFalse(self.gate.arm(True))
        self.assertFalse(self.gate.consume("wrong", True))
        self.assertTrue(self.gate.consume(arm_id, True))
        self.assertFalse(self.gate.consume(arm_id, True))
        self.assertEqual(self.gate.snapshot()[0], "CONSUMED")

    def test_user_stop_cancels(self):
        self.gate.arm(True)
        arm_id = self.gate.snapshot()[1]
        self.gate.cancel()
        self.assertFalse(self.gate.consume(arm_id, True))
        self.assertEqual(self.gate.snapshot()[0], "CANCELED")
        self.assertTrue(self.gate.arm(True))
        self.assertNotEqual(self.gate.snapshot()[1], arm_id)
        self.assertFalse(self.gate.consume(arm_id, True))

    def test_expires(self):
        self.gate.arm(True)
        arm_id = self.gate.snapshot()[1]
        self.now = 120.0
        self.assertFalse(self.gate.consume(arm_id, True))
        self.assertEqual(self.gate.snapshot()[0], "EXPIRED")

    def test_non_idle_refuses_and_cancels(self):
        self.assertFalse(self.gate.arm(False))
        self.gate.arm(True)
        self.assertFalse(self.gate.consume(self.gate.snapshot()[1], False))
        self.assertEqual(self.gate.snapshot()[0], "CANCELED")

    def test_manager_restart_disarms(self):
        self.gate.arm(True)
        self.assertFalse(BootstrapGate().consume(self.gate.snapshot()[1], True))


if __name__ == "__main__":
    unittest.main()
