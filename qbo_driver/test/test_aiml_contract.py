"""Node service/diagnostic contracts without CUDA, ROS graph or model loading."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS, ModuleType
import unittest
from unittest.mock import patch

# Load numerical dependencies before temporary ROS module stubs.
from qbo_driver.qbo_aiml import qa_loader


def _module(name, **members):
    mod = ModuleType(name)
    mod.__dict__.update(members)
    return mod


class FakeArray:
    def __init__(self):
        self.header = NS(stamp=None)
        self.status = []


class FakeStatus:
    def __init__(self, *, level, name, message, hardware_id):
        assert isinstance(level, bytes) and len(level) == 1
        self.level, self.name, self.message = level, name, message
        self.hardware_id, self.values = hardware_id, []


def load_node_module(node_class=object):
    messages = _module("diagnostic_msgs.msg", DiagnosticArray=FakeArray,
                       DiagnosticStatus=FakeStatus, KeyValue=NS)
    stubs = {
        "faiss": _module("faiss"),
        "rclpy": _module("rclpy"),
        "rclpy.node": _module("rclpy.node", Node=node_class),
        "rclpy.executors": _module("rclpy.executors", ExternalShutdownException=RuntimeError),
        "ament_index_python": _module("ament_index_python"),
        "ament_index_python.packages": _module("ament_index_python.packages",
                                               get_package_share_directory=lambda name: "/tmp"),
        "diagnostic_msgs": _module("diagnostic_msgs"),
        "diagnostic_msgs.msg": messages,
        "rcl_interfaces": _module("rcl_interfaces"),
        "rcl_interfaces.msg": _module("rcl_interfaces.msg", ParameterDescriptor=NS),
        "qbo_msgs": _module("qbo_msgs"),
        "qbo_msgs.srv": _module("qbo_msgs.srv", GenerateText=object, DialogueTurn=object),
        "std_srvs": _module("std_srvs"),
        "std_srvs.srv": _module("std_srvs.srv", Trigger=object),
        "qbo_driver.qbo_aiml.llm_engine": _module("qbo_driver.qbo_aiml.llm_engine", LLMEngine=object),
    }
    spec = importlib.util.spec_from_file_location(
        "_aiml_unit_test", Path(__file__).resolve().parents[1] / "qbo_driver" / "aiml.py")
    mod = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(mod)
    return mod


class Logger:
    def info(self, message):
        pass
    def error(self, message):
        pass


class Loader:
    signature = {}
    model_name = "fake"
    def __init__(self):
        self.qa_pairs = []
    def activate(self, bundle, prefix):
        self.qa_pairs = bundle.pairs[prefix]
    def encode(self, texts):
        raise AssertionError("Unexpected encoding")
    def search_topk(self, *args, **kwargs):
        raise AssertionError("Unexpected search without indexes")


class ContractTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_node_module()
        self.node = self.mod.AIMLNode.__new__(self.mod.AIMLNode)
        self.node.engine_mode = "legacy"
        self.node.bundle = None
        self.node.qa_loader, self.node.qa_diag = Loader(), Loader()
        self.node.store = NS(root=Path("/index"))
        self.node.batch_size = 32
        self.node.rebuilding = False
        self.node.last_index_error = "missing"
        self.node.last_rebuild_s = 0.
        self.node.rebuild_count = self.node.rebuild_failures = 0
        self.node.get_logger = lambda: Logger()
        self.node.get_clock = lambda: NS(now=lambda: NS(to_msg=lambda: None))
        self.published = []
        self.node.diag_pub = NS(publish=self.published.append)

    def test_missing_index_requests_are_not_successful(self):
        for kind in ("conversation", "diagnostic"):
            response = self.node.generate_text_callback(
                NS(type=kind, text="hello", context_json="{}"), NS())
            self.assertFalse(response.success)
            self.assertEqual(response.response_text, "")

    def _active(self):
        from qbo_driver.qbo_aiml.index_store import read_corpus
        from qbo_driver.qbo_aiml.answer_policy import DEFAULT_THRESHOLDS, DEFAULT_MARGIN
        _, pairs = read_corpus(Path(__file__).resolve().parents[1] / "config/data_pairs")
        diag = [p for p in pairs if p["entry"]["meta"]["intent_kind"] == "diagnostic"]
        self.node._activate_bundle(NS(generation="test", pairs={"index": pairs, "diag": diag}))
        self.node.THRESHOLDS, self.node.margin = DEFAULT_THRESHOLDS, DEFAULT_MARGIN
        for loader in (self.node.qa_loader, self.node.qa_diag):
            def search(sentence, k, loader=loader):
                self.assertEqual(k, len(loader.qa_pairs))
                return [{"item": p["entry"], "score": .94} for p in loader.qa_pairs]
            loader.search_topk = search

    def _call(self, text, context="{}", kind="conversation"):
        class TypedResponse:
            success = False
            @property
            def response_text(self):
                return self._text
            @response_text.setter
            def response_text(self, value):
                assert isinstance(value, str)
                self._text = value
        return self.node.generate_text_callback(NS(type=kind, text=text, context_json=context), TypedResponse())

    def test_ready_conversation_and_missing_data(self):
        self._active()
        for text, context, fragment in [
            ("Qui es-tu ?", "{}", "Qbo"),
            ("Quelle est la capitale du Japon ?", "{}", "Je ne sais pas"),
            ("Quelle est la tension actuelle de la batterie ?", "{}", "Je ne dispose pas"),
            ("Quelle est la tension actuelle de la batterie ?", '{"params":{"voltage":12.63}}', "12.63"),
        ]:
            response = self._call(text, context)
            self.assertTrue(response.success)
            self.assertIn(fragment, response.response_text)
            self.assertNotIn("{", response.response_text)

    def test_ready_additional_conversation_cases(self):
        from qbo_driver.qbo_aiml.answer_policy import UNKNOWN, NOSE_STATUS_UNAVAILABLE, ACTION_UNCONFIRMED
        self._active()
        for text, expected, exact in [
            ("Présente-toi s'il te plaît", "Qbo", False),
            ("Quel est ton prénom ?", "Qbo", False),
            ("Quel est ton rôle dans la maison ?", UNKNOWN, True),
            ("Combien de volts possède ta batterie ?",
             "Je ne dispose pas actuellement de la tension de ma batterie.", True),
            ("Est-ce que ton nez fonctionne correctement ?", NOSE_STATUS_UNAVAILABLE, True),
            ("Quelle est la météo demain ?", UNKNOWN, True),
            ("Combien font deux plus deux ?", UNKNOWN, True),
            ("Ne mets pas ton nez en jaune", UNKNOWN, True),
            ("fais le test des leds", ACTION_UNCONFIRMED, True),
        ]:
            with self.subTest(text=text):
                response = self._call(text)
                self.assertTrue(response.success)
                if exact:
                    self.assertEqual(response.response_text, expected)
                else:
                    self.assertIn(expected, response.response_text)

    def test_ready_rejects_malformed_requests(self):
        self._active()
        for context in ("{", "[]", '{"params":[]}', '{"params":null}'):
            self.assertFalse(self._call("Qui es-tu ?", context).success)
        self.assertFalse(self._call(" ").success)
        self.assertFalse(self._call("test",kind="unsupported").success)

    def test_ready_diagnostic_routing(self):
        self._active()
        import json
        for axis, fragment in (("pan", "horizontalement"), ("tilt", "verticalement")):
            ctx = {"key":f"qbo_dynamixel|head_{axis}_joint", "severity":"error", "message":"Register read failed"}
            response = self._call("",json.dumps(ctx),"diagnostic")
            self.assertTrue(response.success)
            self.assertIn(fragment,response.response_text)
            ctx["message"] = "Register write failed"
            self.assertFalse(self._call("",json.dumps(ctx),"diagnostic").success)

    def test_missing_index_diagnostics(self):
        self.node.publish_diagnostics()
        status = self.published[-1].status[0]
        self.assertEqual(status.level, b"\x02")
        values = {v.key: v.value for v in status.values}
        self.assertEqual(values["State"], "UNAVAILABLE")
        self.assertEqual(values["Index ready"], "False")

    def test_rebuild_success_activates_both(self):
        bundle = NS(generation="test", pairs={"index": [1, 2], "diag": [2]})
        self.node.store.rebuild = lambda *a: bundle
        response = self.node.vectorize_callback(None, NS())
        self.assertTrue(response.success)
        self.assertEqual(self.node.qa_loader.qa_pairs, [1, 2])
        self.assertEqual(self.node.qa_diag.qa_pairs, [2])
        self.assertEqual(self.node.rebuild_count, 1)
        self.assertEqual([msg.status[0].level for msg in self.published], [b"\x01", b"\x00"])

    def test_rebuild_failure_preserves_active_bundle(self):
        bundle = NS(generation="old", pairs={"index": [1, 2], "diag": [2]})
        self.node._activate_bundle(bundle)
        def fail(*args):
            raise OSError("disk full")
        self.node.store.rebuild = fail
        response = self.node.vectorize_callback(None, NS())
        self.assertFalse(response.success)
        self.assertIs(self.node.bundle, bundle)
        self.assertEqual(self.node.qa_diag.qa_pairs, [2])
        self.assertEqual(self.node.rebuild_failures, 1)
        self.assertEqual(self.published[-1].status[0].level, b"\x01")

    def test_real_humble_diagnostic_message_when_available(self):
        try:
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
            from rclpy.serialization import serialize_message
        except ImportError:
            self.skipTest("ROS2 messages not installed")
        self.mod.DiagnosticArray = DiagnosticArray
        self.mod.DiagnosticStatus = DiagnosticStatus
        self.mod.KeyValue = KeyValue
        from builtin_interfaces.msg import Time
        self.node.get_clock = lambda: NS(now=lambda: NS(to_msg=Time))
        self.node.publish_diagnostics()
        self.assertTrue(serialize_message(self.published[-1]))


if __name__ == "__main__":
    unittest.main()
