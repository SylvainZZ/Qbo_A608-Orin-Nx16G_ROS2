"""Operational V2 adapter. No ROS, writes, network, or action execution."""
from dataclasses import asdict
from pathlib import Path
import queue
import threading
import time

import numpy as np

from .dialog_disambiguation import DialogDisambiguationRouter
from .embedding_audit import encode_both
from .integration_contract import GenerateTextAdapter, Reply
from .response_quality import ResponseQuality
from .response_variation import ResponseVariation, DEFAULT_POLICY
from .structured_contract import StructuredAdapter, StructuredReply
from .multilingual_benchmark import MODEL_ID, REVISION, snapshot_path, file_hashes
from .routing_benchmark import digest
from .semantic_integration_benchmark import PINNED_HASHES
from .unified_routing import UnifiedRouter

DEFAULT_MODEL_DIR = ("~/.local/share/qbo/aiml/experiments/hf/hub/"
                     "models--intfloat--multilingual-e5-small/snapshots/" + REVISION)
BANK_HASH = "9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7"
BANK_SIZE = 688
MODES = ("legacy", "shadow", "v2")
DEFAULT_MODE = "v2"


def checked_matrix(matrix, rows):
    matrix = np.asarray(matrix, dtype=np.float32)
    if matrix.shape != (rows, 384) or not np.isfinite(matrix).all():
        raise ValueError("Invalid V2 embedding matrix")
    if not np.allclose(np.linalg.norm(matrix, axis=1), 1.0, atol=1e-4):
        raise ValueError("V2 embeddings are not normalized")
    return np.ascontiguousarray(matrix)


class RequestScores:
    """One encoder attempt per request, including disambiguation reranking."""
    def __init__(self, encoder, passages):
        self.encoder = encoder
        self.passages = checked_matrix(passages, len(passages))
        self.attempts = 0
        self.clear()

    def clear(self):
        self.query = None
        self.scores = None
        self.failed = False

    def __call__(self, query):
        if self.query is not None:
            if query != self.query or self.failed:
                raise ValueError("Unavailable request scores")
            return self.scores
        self.query = query
        self.attempts += 1
        self.failed = True
        vector = checked_matrix(self.encoder(["query: " + query], 1), 1)
        self.scores = (vector @ self.passages.T)[0]
        self.failed = False
        return self.scores


class RuntimeV2:
    def __init__(self, router, provider, load_s=0.0, bank_s=0.0, presentation=None, variation=None):
        self.adapter = GenerateTextAdapter(router)
        self.presentation = presentation
        self.variation = variation
        self.structured_adapter = StructuredAdapter(router, presentation)
        self.provider = provider
        self.load_s, self.bank_s = load_s, bank_s
        self.lock = threading.Lock()
        self.requests = self.failures = self.inferences = self.internal_errors = 0
        self.last_error = ""
        self.exact_requests = self.semantic_requests = 0
        self.last_s = self.total_s = self.max_s = 0.0

    @classmethod
    def load(cls, share_dir, source_root, model_dir, batch_size, *, response_policy=DEFAULT_POLICY):
        if not 1 <= batch_size <= 64:
            raise ValueError("V2 batch size must be in [1,64]")
        config = Path(share_dir) / "config"
        data = config / "data_pairs"
        base = UnifiedRouter(config / "knowledge_v2", data, Path(source_root).expanduser())
        router = DialogDisambiguationRouter(base, data, None)
        if len(router.bank) != BANK_SIZE or digest([asdict(p) for p in router.bank]) != BANK_HASH:
            raise ValueError("V2 semantic bank differs from validated report")
        presentation = ResponseQuality(config / "knowledge_v2/conversation/presentation.json", router)
        variation = ResponseVariation(config / "knowledge_v2/conversation/response_variants.json",
                                      base.dialog["intents"], response_policy)
        start = time.perf_counter()
        path = snapshot_path(model_dir)
        if file_hashes(path) != PINNED_HASHES:
            raise ValueError("V2 model fingerprint mismatch")
        from transformers import AutoModel, AutoTokenizer
        tokenizer = AutoTokenizer.from_pretrained(str(path), local_files_only=True,
                                                  use_fast=True, trust_remote_code=False)
        model = AutoModel.from_pretrained(str(path), local_files_only=True,
                                          use_safetensors=True, trust_remote_code=False).cpu().eval()
        if not tokenizer.is_fast or int(model.config.hidden_size) != 384:
            raise ValueError("Unexpected V2 tokenizer or model dimension")
        load_s = time.perf_counter() - start

        def encode(texts, batch):
            vectors, _ = encode_both(model, tokenizer, texts, batch)
            return vectors["mean"]

        start = time.perf_counter()
        provider = RequestScores(encode, encode(["passage: " + p.phrase for p in router.bank], batch_size))
        bank_s = time.perf_counter() - start
        router.score_provider = provider
        return cls(router, provider, load_s, bank_s, presentation, variation)

    def handle(self, kind, text, context_json):
        def call():
            reply = self.adapter.handle(kind, text, context_json)
            return self.presentation.apply(reply) if self.presentation is not None else reply
        return self._process(call, Reply)

    def handle_structured(self, request, *, snapshot=None):
        """In-process trusted adapter only; never exposed through GenerateText."""
        return self._process(lambda: self.structured_adapter.handle(request, snapshot=snapshot),
                             StructuredReply)

    def _process(self, call, reply_type):
        # Both contracts share the same lock, score cache and metrics.
        with self.lock:
            start = time.perf_counter()
            self.provider.clear()
            before = self.provider.attempts
            try:
                reply = call()
                if self.variation is not None:
                    reply = self.variation.apply(reply)
            except Exception:
                reply = reply_type(False, "", "runtime_failure")
            finally:
                self.provider.clear()
            elapsed = time.perf_counter() - start
            count = self.provider.attempts - before
            self.requests += 1
            self.failures += int(not reply.success)
            if reply.reason in ("embedding_failure", "router_failure", "runtime_failure", "invalid_route", "invalid_response", "unsupported_result", "invalid_clock"):
                self.internal_errors += 1
                self.last_error = reply.reason
            elif reply.success and (self.last_error != "embedding_failure" or count > 0):
                # Exact answers do not prove that a broken encoder has recovered.
                self.last_error = ""
            self.inferences += count
            self.semantic_requests += int(count != 0)
            self.exact_requests += int(count == 0)
            self.last_s = elapsed
            self.total_s += elapsed
            self.max_s = max(self.max_s, elapsed)
            return reply

    def metrics(self):
        # Nonblocking observation: shadow inference must not block ROS timers.
        if not self.lock.acquire(blocking=False):
            return None
        try:
            result = dict(requests=self.requests, unsuccessful=self.failures,
                        inferences=self.inferences, internal_errors=self.internal_errors,
                        last_error=self.last_error or "None", without_inference=self.exact_requests,
                        with_inference=self.semantic_requests, last_s=self.last_s,
                        mean_s=self.total_s / self.requests if self.requests else 0.0,
                        max_s=self.max_s, model_verify_load_s=self.load_s, bank_s=self.bank_s)
            if self.variation is not None:
                result.update(self.variation.metrics())
            return result
        finally:
            self.lock.release()


class ShadowEvaluator:
    """Bounded best-effort comparison; never returns candidate text to ROS."""
    def __init__(self, runtime):
        self.runtime = runtime
        self.queue = queue.Queue(maxsize=1)
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.counts = dict(submitted=0, dropped=0, completed=0, same=0, errors=0)
        self.thread = threading.Thread(target=self._run, name="aiml-shadow", daemon=True)
        self.thread.start()

    def submit(self, kind, text, context, success, answer):
        # Bound retained payload, even when legacy accepts a larger request.
        if self.stop.is_set():
            return
        with self.lock:
            if len(text) > 400 or len(context) > 16384 or len(answer) > 8192:
                self.counts["dropped"] += 1
                return
            try:
                self.queue.put_nowait((kind, text, context, success, answer))
                self.counts["submitted"] += 1
            except queue.Full:
                self.counts["dropped"] += 1

    def _run(self):
        while not self.stop.is_set():
            try:
                kind, text, context, success, answer = self.queue.get(timeout=0.1)
            except queue.Empty:
                continue
            if self.stop.is_set():
                self.queue.task_done()
                break
            try:
                candidate = self.runtime.handle(kind, text, context)
                with self.lock:
                    self.counts["completed"] += 1
                    self.counts["same"] += int((candidate.success, candidate.response_text) == (success, answer))
            except Exception:
                with self.lock:
                    self.counts["errors"] += 1
            finally:
                self.queue.task_done()

    def metrics(self):
        with self.lock:
            return dict(self.counts, worker_alive=self.thread.is_alive())

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2.0)
        # Discard any queued request; no ROS objects are owned by the worker.
        try:
            self.queue.get_nowait()
            self.queue.task_done()
        except queue.Empty:
            pass
