"""Runtime boundary, bounded shadow and one-inference invariant."""
import threading
import time
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import numpy as np
from qbo_driver.qbo_aiml.runtime_v2 import RuntimeV2, RequestScores, ShadowEvaluator, checked_matrix, BANK_HASH
from qbo_driver.qbo_aiml.integration_contract import Reply
from qbo_driver.qbo_aiml.unified_routing import UnifiedRouter
from qbo_driver.qbo_aiml.dialog_disambiguation import DialogDisambiguationRouter
from qbo_driver.qbo_aiml.routing_benchmark import digest
from dataclasses import asdict
from test_aiml_contract import load_node_module


def vectors(n):
    x = np.zeros((n, 384), dtype=np.float32)
    x[:, 0] = 1
    return x


class RuntimeTests(unittest.TestCase):
    def test_matrix_checks(self):
        for matrix in (np.zeros((1,384)), np.ones((1,384)), np.zeros((1,3)),
                       np.full((1,384), float("nan"))):
            with self.assertRaises(ValueError):
                checked_matrix(matrix, 1)

    def test_score_cache_only_in_request(self):
        encode = Mock(return_value=vectors(1))
        p = RequestScores(encode, vectors(3))
        self.assertIs(p("a"), p("a"))
        self.assertEqual(encode.call_count, 1)
        with self.assertRaises(ValueError):
            p("b")
        p.clear()
        p("a")
        self.assertEqual(encode.call_count, 2)

    def test_failed_encode_not_retried(self):
        p = RequestScores(Mock(side_effect=RuntimeError), vectors(1))
        for _ in range(2):
            with self.assertRaises(Exception):
                p("a")
        self.assertEqual(p.attempts, 1)

    @classmethod
    def setUpClass(cls):
        config = Path(__file__).resolve().parents[1]/"config"
        source = config.parents[1]
        if not (source/"qbo_msgs/msg/Nose.msg").exists():
            source /= "diag_sources"
        cls.data = config/"data_pairs"
        cls.base = UnifiedRouter(config/"knowledge_v2", cls.data, source)

    def runtime(self):
        router = DialogDisambiguationRouter(self.base, self.data, None)
        self.assertEqual(len(router.bank), 688)
        self.assertEqual(digest([asdict(p) for p in router.bank]), BANK_HASH)
        p = RequestScores(Mock(return_value=vectors(1)), vectors(len(router.bank)))
        router.score_provider = p
        return RuntimeV2(router, p)

    def test_deterministic_never_encodes(self):
        runtime = self.runtime()
        for kind, text, ctx in (
            ("conversation","Qui es-tu ?","{}"),
            ("conversation","mets le nez en jaune","{}"),
            ("diagnostic","",'{"key":"Qboard_3|battery_ctrl: Battery Status","severity":"warn","message":"Battery Controller: Low battery"}'),
            ("diagnostic","",'{"key":"unknown|unknown","severity":"error","message":"bad"}'),
        ):
            runtime.handle(kind,text,ctx)
        self.assertEqual(runtime.metrics()["inferences"], 0)

    def test_rerank_and_request_scope(self):
        runtime = self.runtime()
        def fake(kind,text,ctx):
            runtime.provider(text)
            runtime.provider(text)
            return Reply(True, "test", "matched")
        runtime.adapter.handle = fake
        for _ in range(2):
            runtime.handle("conversation","test","{}")
        self.assertEqual(runtime.metrics()["inferences"], 2)
        self.assertIsNone(runtime.provider.query)

    def test_shadow_queue_is_bounded(self):
        entered, release = threading.Event(), threading.Event()
        def handle(*args):
            entered.set()
            release.wait(3)
            return Reply(True, "candidate", "matched")
        worker = ShadowEvaluator(NS(handle=handle))
        try:
            worker.submit("conversation","test","{}",True,"legacy")
            self.assertTrue(entered.wait(1))
            for _ in range(10):
                worker.submit("conversation","test","{}",True,"legacy")
            self.assertEqual(worker.metrics()["dropped"], 9)
            release.set()
            deadline = time.monotonic()+2
            while worker.metrics()["completed"] < 2 and time.monotonic()<deadline:
                time.sleep(.01)
            self.assertEqual(worker.metrics()["completed"], 2)
            self.assertEqual(worker.metrics()["same"], 0)
        finally:
            release.set()
            worker.close()
        self.assertFalse(worker.thread.is_alive())

    def test_node_v2_no_legacy_fallback(self):
        cls = load_node_module().AIMLNode
        node = cls.__new__(cls)
        node.engine_mode = "v2"
        node.runtime = None
        node._legacy_generate_text_callback = Mock(side_effect=AssertionError)
        req = NS(type="conversation",text="test",context_json="{}")
        self.assertFalse(node.generate_text_callback(req,NS()).success)
        node.runtime = NS(handle=lambda *args: Reply(True,"Je ne sais pas.","unrecognized"))
        self.assertEqual(node.generate_text_callback(req,NS()).response_text,"Je ne sais pas.")
        self.assertFalse(node._legacy_generate_text_callback.called)
        self.assertFalse(node.vectorize_callback(None,NS()).success)

    def test_node_shadow_returns_only_legacy(self):
        cls = load_node_module().AIMLNode
        node = cls.__new__(cls)
        node.engine_mode = "shadow"
        node.shadow = NS(submit=Mock())
        node._legacy_generate_text_callback = lambda req,resp: NS(success=True,response_text="legacy")
        req = NS(type="conversation",text="test",context_json="{}")
        self.assertEqual(node.generate_text_callback(req,NS()).response_text, "legacy")
        node.shadow.submit.assert_called_once_with("conversation","test","{}",True,"legacy")
