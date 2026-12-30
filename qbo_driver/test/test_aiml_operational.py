"""Operational default and failure containment, using the real node startup path."""
import builtins
from types import SimpleNamespace as NS
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

import numpy as np
from qbo_driver.qbo_aiml.runtime_v2 import DEFAULT_MODE, RuntimeV2, RequestScores
from qbo_driver.qbo_aiml.integration_contract import Reply
from test_aiml_contract import load_node_module


class FakeNode:
    overrides = {}

    def __init__(self, name):
        self.params = {}
        self.services = {}
        self.published = []
        self.log = Mock()

    def declare_parameter(self, name, default, descriptor=None):
        self.params[name] = self.overrides.get(name, default)

    def get_parameter(self, name):
        return NS(value=self.params[name])

    def get_logger(self):
        return self.log

    def get_clock(self):
        return NS(now=lambda: NS(to_msg=lambda: None))

    def create_service(self, typ, name, callback):
        self.services[name] = callback
        return callback

    def create_publisher(self, *args):
        return NS(publish=self.published.append)

    def create_timer(self, *args):
        return args

    def destroy_node(self):
        return True


def values(status):
    return {x.key: x.value for x in status.values}


class OperationalTests(unittest.TestCase):
    def setUp(self):
        FakeNode.overrides = {}
        self.mod = load_node_module(FakeNode)
        self.runtime = Mock()
        self.runtime.metrics.return_value = {"last_error": "None", "requests": 0}
        self.runtime.handle.return_value = Reply(True, "Qbo", "matched")

    def start(self, error=None):
        original = builtins.__import__
        def block_legacy(name, *args, **kwargs):
            if name == "faiss" or name.endswith((".qa_loader", ".llm_engine")):
                raise AssertionError("V2 imported rollback dependency")
            return original(name, *args, **kwargs)
        with patch("builtins.__import__", side_effect=block_legacy), \
             patch.object(self.mod, "IndexStore", side_effect=AssertionError("V2 created legacy store")), \
             patch.object(self.mod.RuntimeV2, "load", return_value=self.runtime, side_effect=error):
            return self.mod.AIMLNode()

    def test_default_and_yaml(self):
        self.assertEqual(DEFAULT_MODE, "v2")
        yaml = (Path(__file__).resolve().parents[1]/"config/qbo_aiml.yaml").read_text()
        self.assertIn('engine_mode: "v2"', yaml)
        node = self.start()
        self.assertEqual(node.engine_mode, "v2")
        self.assertIsNone(node.store)
        self.assertIsNone(node.bundle)
        self.assertIsNone(node.qa_loader)
        self.assertEqual(set(node.services), {"/aiml/generate_text", "/aiml/vectorize_index",
                                             "/aiml/dialogue_turn"})

    def test_ready_single_status_and_no_legacy_fields(self):
        node = self.start()
        status, = node.published[-1].status
        self.assertEqual((status.name,status.level,status.message),("qbo_aiml: AIML Status",b"\x00","OK"))
        v = values(status)
        self.assertEqual(v["State"], "READY")
        self.assertEqual(v["Bank passages"], "688")
        self.assertEqual(v["Dialogue contract version"], "1")
        self.assertEqual(v["Legacy index active"], "False")
        self.assertEqual(v["Legacy vectorization available"], "False")
        for key in ("Index ready", "Index directory", "Generation", "Main variants", "Diagnostic variants"):
            self.assertNotIn(key,v)

    def test_missing_model_services_fail_closed(self):
        node = self.start(FileNotFoundError("missing model"))
        status, = node.published[-1].status
        self.assertEqual(status.level,b"\x02")
        self.assertEqual(values(status)["State"],"UNAVAILABLE")
        self.assertEqual(values(status)["Bank passages"],"0")
        self.assertEqual(values(status)["Dialogue contract version"], "0")
        self.assertNotIn("/aiml/dialogue_turn", node.services)
        self.assertIn("missing model",values(status)["Last startup error"])
        req = NS(type="conversation",text="Qui es-tu ?",context_json="{}")
        response = node.services["/aiml/generate_text"](req,NS())
        self.assertEqual((response.success,response.response_text),(False,""))
        response = node.services["/aiml/vectorize_index"](None,NS())
        self.assertFalse(response.success)

    def test_typed_recharge_service_correlation_and_delays(self):
        node = self.start()
        callback = node.services["/aiml/dialogue_turn"]
        for phrase, delay in (("Oui, dans une minute.", 60), ("Oui, dans cinq minutes.", 300)):
            req = NS(version=1, exchange_id="a"*32, turn_id="b"*32, reply_to="c"*32,
                     question_kind="RECHARGE_REQUEST", text=phrase)
            response = callback(req, NS())
            self.assertTrue(response.success)
            self.assertEqual((response.version, response.exchange_id, response.turn_id, response.reply_to),
                             (1, req.exchange_id, req.turn_id, req.reply_to))
            self.assertEqual((response.reply_class, response.intent_id, response.defer_seconds),
                             ("DEFER", "RECHARGE_REQUEST", delay))
            self.assertEqual(response.response_text, "")
        # This contextual interpretation does not invoke the semantic V2 router.
        self.runtime.handle_structured.assert_not_called()
        req.version = 2
        self.assertFalse(callback(req, NS()).success)
        node.runtime = None
        self.assertFalse(callback(req, NS()).success)

    def test_failure_and_recovery_primary_diagnostic(self):
        node = self.start()
        self.runtime.metrics.return_value = {"last_error":"embedding_failure","internal_errors":1}
        node.publish_diagnostics()
        status, = node.published[-1].status
        self.assertEqual(status.level,b"\x01")
        self.assertEqual(values(status)["State"],"DEGRADED")
        # In-flight metric read retains latest observed health, without waiting.
        self.runtime.metrics.return_value = None
        node.publish_diagnostics()
        status, = node.published[-1].status
        self.assertEqual(status.level,b"\x01")
        self.assertEqual(values(status)["Metrics busy"],"True")
        self.runtime.metrics.return_value = {"last_error":"None","internal_errors":1}
        node.publish_diagnostics()
        status, = node.published[-1].status
        self.assertEqual(status.level,b"\x00")
        self.assertEqual(values(status)["internal_errors"],"1")

    def test_v2_ignores_legacy_index_path(self):
        FakeNode.overrides = {"index_dir": ""}
        self.assertIsNone(self.start().store)

    def test_v2_batch_validation(self):
        FakeNode.overrides = {"embedding_batch_size": 65}
        with self.assertRaises(ValueError):
            self.start()

    def test_response_policy_default_and_cycle(self):
        self.assertEqual(self.start().params["v2_response_policy"],"cycle")
        FakeNode.overrides = {"v2_response_policy":"fixed"}
        self.assertEqual(self.start().params["v2_response_policy"],"fixed")
        yaml = (Path(__file__).resolve().parents[1]/"config/qbo_aiml.yaml").read_text()
        self.assertIn('v2_response_policy: "cycle"', yaml)

    def test_invalid_response_policy(self):
        for overrides in ({"v2_response_policy":"random"},
                          {"engine_mode":"shadow","v2_response_policy":"cycle"},
                          {"engine_mode":"legacy","v2_response_policy":"cycle"}):
            FakeNode.overrides = overrides
            with self.assertRaises(ValueError):
                self.start()

    def test_invalid_engine_mode(self):
        FakeNode.overrides = {"engine_mode": "auto"}
        with self.assertRaises(ValueError):
            self.start()

    def test_shadow_failure_does_not_change_legacy_status(self):
        # Reuse the historical contract fixture without loading actual models.
        cls = self.mod.AIMLNode
        node = cls.__new__(cls)
        FakeNode.__init__(node,"test")
        node.engine_mode = "shadow"
        node.runtime = None
        node.dialogue_service = None
        node.shadow = None
        node.v2_error = "missing model"
        node.v2_metrics = {}
        node.bundle = NS(generation="test")
        node.qa_loader = NS(model_name="old",qa_pairs=[1])
        node.qa_diag = NS(qa_pairs=[2])
        node.store = NS(root="/legacy")
        node.batch_size = 32
        node.rebuilding = False
        node.last_index_error = ""
        node.rebuild_count = node.rebuild_failures = 0
        node.last_rebuild_s = 0
        node.diag_pub = NS(publish=node.published.append)
        node.publish_diagnostics()
        primary, candidate = node.published[-1].status
        self.assertEqual(primary.level,b"\x00")
        self.assertEqual(values(primary)["Index ready"],"True")
        self.assertEqual(candidate.level,b"\x02")
        self.assertEqual(values(candidate)["Ready"],"False")

    def test_shadow_worker_death(self):
        node = self.start()
        node.engine_mode = "shadow"
        node.bundle = NS()
        node.shadow = NS(metrics=lambda: {"worker_alive":False,"errors":0})
        status = node._v2_status(candidate=True)
        self.assertEqual(status.level,b"\x02")
        self.assertEqual(values(status)["Ready"],"False")
        self.assertEqual(values(status)["State"],"UNAVAILABLE")

    def test_real_missing_local_model_rejected_before_hf(self):
        root = Path(__file__).resolve().parents[1]
        source = root.parent
        if not (source/"qbo_msgs/msg/Nose.msg").exists():
            source /= "diag_sources"
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(ValueError, "Expected intfloat/multilingual-e5-small pinned snapshot"):
                RuntimeV2.load(root, source, Path(tmp)/"absent", 32)

    def test_real_humble_v2_status_when_available(self):
        try:
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
            from builtin_interfaces.msg import Time
            from rclpy.serialization import serialize_message
        except ImportError:
            self.skipTest("ROS2 messages not installed")
        node = self.start()
        self.mod.DiagnosticArray = DiagnosticArray
        self.mod.DiagnosticStatus = DiagnosticStatus
        self.mod.KeyValue = KeyValue
        node.get_clock = lambda: NS(now=lambda: NS(to_msg=Time))
        node.publish_diagnostics()
        self.assertTrue(serialize_message(node.published[-1]))

    def test_encoder_failure_not_cleared_by_exact_answer(self):
        arr = np.zeros((1,384),dtype=np.float32)
        arr[0,0] = 1
        provider = RequestScores(lambda *a:arr,arr)
        runtime = RuntimeV2(None, provider)
        runtime.adapter.handle = lambda *a: Reply(False,"","embedding_failure")
        runtime.handle("conversation","test","{}")
        runtime.adapter.handle = lambda *a: Reply(True,"Qbo","matched")
        runtime.handle("conversation","exact","{}")
        self.assertEqual(runtime.metrics()["last_error"],"embedding_failure")
        def recovered(*a):
            provider("semantic")
            return Reply(True,"Qbo","matched")
        runtime.adapter.handle = recovered
        runtime.handle("conversation","semantic","{}")
        self.assertEqual(runtime.metrics()["last_error"],"None")
        self.assertEqual(runtime.metrics()["internal_errors"],1)
