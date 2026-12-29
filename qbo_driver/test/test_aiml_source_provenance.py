"""No ROS, model load, or network: verify V2 source provenance and bank before build.

Run directly from a checkout. An audited source change must requalify its
witnesses; do not bypass the run-time integrity checks.
"""
from pathlib import Path
import ast
from dataclasses import asdict
import hashlib
import json
import sys
import unittest

ROOT = Path(__file__).resolve().parents[2]
DRIVER = ROOT / "qbo_driver"
sys.path.insert(0, str(DRIVER))
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter


class SourceProvenanceTest(unittest.TestCase):
    def test_witnesses_and_pinned_semantic_bank(self):
        config = DRIVER / "config"
        # UnifiedRouter independently verifies all action and diagnostic sources,
        # migration manifests and line-level witnesses before building aliases.
        base = UnifiedRouter(config / "knowledge_v2", config / "data_pairs", ROOT)
        router = DialogDisambiguationRouter(base, config / "data_pairs", None)
        # Read the runtime's literal pins without importing ML/ROS dependencies.
        parsed = ast.parse((DRIVER / "qbo_driver/qbo_aiml/runtime_v2.py").read_text(encoding="utf-8"))
        pins = {}
        for node in parsed.body:
            if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
                if node.targets[0].id in ("BANK_SIZE", "BANK_HASH"):
                    pins[node.targets[0].id] = ast.literal_eval(node.value)
        self.assertEqual(len(router.bank), pins["BANK_SIZE"])
        actual = hashlib.sha256(json.dumps(
            [asdict(item) for item in router.bank], ensure_ascii=False, sort_keys=True
        ).encode()).hexdigest()
        self.assertEqual(actual, pins["BANK_HASH"])
        print(f"V2 source witnesses verified; bank={len(router.bank)} sha256={actual}")


if __name__ == "__main__":
    unittest.main(verbosity=2)
