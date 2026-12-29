"""Boot admission tests, independent of ROS/systemd and physical hardware."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_bringup.boot_claim import BootClaimError, claim_boot_once, configure_bootstrap
from qbo_bringup.bootstrap_gate import BootstrapGate


class BootAdmissionTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.directory = self.root / "claims"
        self.boot = self.root / "boot_id"
        self.boot.write_text("00000000-0000-4000-8000-000000000001\n")
        self.now = 0.0

    def claim(self):
        return claim_boot_once(self.directory, self.boot)

    def configure(self, gate, enabled=True, idle=True):
        return configure_bootstrap(gate, enabled=enabled, idle=idle, claim=self.claim)

    def gate(self):
        return BootstrapGate(clock=lambda: self.now)

    def test_first_boot_then_manager_restart_does_not_arm(self):
        first, restarted = self.gate(), self.gate()
        self.assertEqual(self.configure(first), "ARMED_THIS_BOOT")
        self.assertEqual(first.origin, "BOOT")
        self.assertTrue(first.consume(first.snapshot()[1], True))
        self.assertEqual(self.configure(restarted), "ALREADY_CLAIMED_THIS_BOOT")
        self.assertEqual(restarted.snapshot(), ("DISARMED", "none"))

    def test_manual_stop_prevents_boot_restart_even_if_not_consumed(self):
        first = self.gate()
        self.configure(first)
        token = first.snapshot()[1]
        first.cancel()
        self.assertFalse(first.consume(token, True))
        self.assertEqual(self.configure(self.gate()), "ALREADY_CLAIMED_THIS_BOOT")

    def test_next_real_boot_is_eligible(self):
        self.assertEqual(self.configure(self.gate()), "ARMED_THIS_BOOT")
        self.boot.write_text("00000000-0000-4000-8000-000000000002\n")
        self.assertEqual(self.configure(self.gate()), "ARMED_THIS_BOOT")

    def test_disabled_first_manager_start_consumes_opportunity(self):
        gate = self.gate()
        self.assertEqual(self.configure(gate, enabled=False), "DISABLED_THIS_BOOT")
        self.assertEqual(gate.snapshot(), ("DISARMED", "none"))
        self.assertEqual(self.configure(self.gate()), "ALREADY_CLAIMED_THIS_BOOT")

    def test_not_eligible_consumes_opportunity(self):
        self.assertEqual(self.configure(self.gate(), idle=False), "NOT_ELIGIBLE_THIS_BOOT")
        self.assertEqual(self.configure(self.gate()), "ALREADY_CLAIMED_THIS_BOOT")

    def test_boot_id_invalid_or_missing_fails_closed(self):
        self.boot.write_text("../../bad")
        gate = self.gate()
        self.assertEqual(self.configure(gate), "CLAIM_UNAVAILABLE")
        self.assertEqual(gate.snapshot(), ("DISARMED", "none"))
        self.boot.unlink()
        self.assertEqual(self.configure(gate), "CLAIM_UNAVAILABLE")

    def test_storage_error_fails_closed(self):
        self.directory.write_text("not a directory")
        gate = self.gate()
        self.assertEqual(self.configure(gate), "CLAIM_UNAVAILABLE")
        self.assertEqual(gate.snapshot(), ("DISARMED", "none"))

    def test_exclusive_claim_concurrent(self):
        with ThreadPoolExecutor(max_workers=8) as pool:
            result = list(pool.map(lambda _: self.claim(), range(16)))
        self.assertEqual(result.count(True), 1)
        self.assertEqual(result.count(False), 15)

    def test_partial_claim_not_reused(self):
        with patch("qbo_bringup.boot_claim.os.fsync", side_effect=OSError("disk")):
            with self.assertRaises(BootClaimError):
                self.claim()
        self.assertFalse(self.claim())

    def test_boot_ttl_and_manual_ttl_are_distinct(self):
        gate = self.gate()
        self.configure(gate)
        self.now = 179.0
        self.assertEqual(gate.snapshot()[0], "ARMED")
        self.now = 180.0
        self.assertEqual(gate.snapshot()[0], "EXPIRED")
        self.assertTrue(gate.arm(True))
        self.assertEqual(gate.origin, "OPERATOR")
        self.now = 300.0
        self.assertEqual(gate.snapshot()[0], "EXPIRED")


if __name__ == "__main__":
    unittest.main()
