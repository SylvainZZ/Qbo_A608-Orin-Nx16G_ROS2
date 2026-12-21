"""Transactional persistence tests with a deterministic backend; no model downloads."""
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from qbo_driver.qbo_aiml.index_store import (
    EMBEDDING_FORMAT, IndexStore, read_corpus, _digest,
)


class FakeIndex:
    metric_type = 0

    def __init__(self, d):
        self.d = d
        self.vectors = []

    @property
    def ntotal(self):
        return len(self.vectors)

    def add(self, vectors):
        self.vectors.extend(vectors.tolist())


class FakeFaiss:
    METRIC_INNER_PRODUCT = 0
    IndexFlatIP = FakeIndex

    @staticmethod
    def write_index(index, path):
        Path(path).write_text(json.dumps({"d": index.d, "vectors": index.vectors}))

    @staticmethod
    def read_index(path):
        data = json.loads(Path(path).read_text())
        index = FakeIndex(data["d"])
        index.vectors = data["vectors"]
        return index


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.data = self.root / "qa"
        self.data.mkdir()
        self.source = self.data / "qa.json"
        self.source.write_text(json.dumps([
            {"question_variants": ["alpha", "beta", "gamma"], "answer": "one",
             "meta": {"intent_kind": "conversation"}},
            {"question_variants": ["fault", "error"], "answer": "two",
             "meta": {"intent_kind": "diagnostic"}},
        ]))
        self.store = IndexStore(self.root / "indexes", FakeFaiss)
        self.signature = {"model": "fake", "revision": "rev", "dimension": 3,
                          "format": EMBEDDING_FORMAT}
        self.calls = []

    def encode(self, texts):
        self.calls.append(texts)
        return np.tile(np.array([[1., 0., 0.]], dtype=np.float32), (len(texts), 1))

    def build(self, encode=None):
        return self.store.rebuild(self.signature, self.data, encode or self.encode, 2)

    def test_missing_index(self):
        with self.assertRaises(FileNotFoundError):
            self.store.load(self.signature, self.data)

    def test_round_trip_and_batch_size(self):
        result = self.build()
        self.assertEqual([len(c) for c in self.calls], [2, 2, 1])
        self.assertTrue(all(q.startswith("passage: ") for c in self.calls for q in c))
        self.assertEqual(result.indexes["index"].ntotal, 5)
        self.assertEqual(result.indexes["diag"].ntotal, 2)
        loaded = IndexStore(self.store.root, FakeFaiss).load(self.signature, self.data)
        self.assertEqual(loaded.generation, result.generation)
        self.assertEqual(loaded.pairs, result.pairs)
        self.assertEqual(loaded.pairs["diag"], loaded.pairs["index"][3:])

    def test_rebuild_distinct_generations(self):
        first, second = self.build(), self.build()
        self.assertNotEqual(first.generation, second.generation)
        self.assertTrue((self.store.root / first.generation).exists())
        self.assertEqual(self.store.load(self.signature, self.data).generation, second.generation)

    def test_failed_build_preserves_previous(self):
        first = self.build()
        calls = 0
        def fail(texts):
            nonlocal calls
            calls += 1
            if calls == 2:
                raise RuntimeError("embedding failure")
            return self.encode(texts)
        with self.assertRaises(RuntimeError):
            self.build(fail)
        self.assertEqual(self.store.load(self.signature, self.data).generation, first.generation)
        self.assertEqual(set(p.name for p in self.store.root.iterdir()),
                         {"current.json", first.generation})

    def test_second_index_write_failure_preserves_previous(self):
        first = self.build()
        original = FakeFaiss.write_index
        class FailingBackend(FakeFaiss):
            @staticmethod
            def write_index(index, path):
                if path.endswith("diag.faiss"):
                    raise OSError("disk full")
                original(index, path)
        self.store.backend = FailingBackend
        with self.assertRaises(OSError):
            self.build()
        self.assertEqual(self.store.load(self.signature, self.data).generation, first.generation)

    def test_corruption_rejected(self):
        generation = self.build().generation
        (self.store.root / generation / "diag.faiss").write_bytes(b"bad")
        with self.assertRaisesRegex(ValueError, "checksum"):
            self.store.load(self.signature, self.data)

    def test_missing_companion_rejected(self):
        generation = self.build().generation
        (self.store.root / generation / "diag.json").unlink()
        with self.assertRaises(FileNotFoundError):
            self.store.load(self.signature, self.data)

    def test_model_revision_and_format_change(self):
        self.build()
        for key, value in (("model", "different"), ("dimension", 4),
                           ("revision", "other"), ("format", "other")):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "embedding"):
                self.store.load(dict(self.signature, **{key: value}), self.data)

    def test_corpus_change_requires_rebuild(self):
        self.build()
        self.source.write_text(self.source.read_text() + "\n")
        with self.assertRaisesRegex(ValueError, "corpus"):
            self.store.load(self.signature, self.data)
        self.build()
        self.assertEqual(self.store.load(self.signature, self.data).indexes["diag"].ntotal, 2)

    def test_corpus_change_during_build_rejected(self):
        first = self.build()
        original = self.source.read_text()
        def mutate(texts):
            self.source.write_text(original + "\n")
            return self.encode(texts)
        with self.assertRaises(ValueError):
            self.build(mutate)
        self.source.write_text(original)
        self.assertEqual(self.store.load(self.signature, self.data).generation, first.generation)

    def test_bad_dimension_even_with_matching_hash(self):
        generation = self.build().generation
        directory = self.store.root / generation
        index = directory / "index.faiss"
        fake = json.loads(index.read_text())
        fake["d"] = 4
        index.write_text(json.dumps(fake))
        manifest = directory / "manifest.json"
        data = json.loads(manifest.read_text())
        data["files"]["index.faiss"] = _digest(index.read_bytes())
        manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "dimensions"):
            self.store.load(self.signature, self.data)

    def test_bad_count_even_with_matching_hash(self):
        generation = self.build().generation
        directory = self.store.root / generation
        index = directory / "diag.faiss"
        fake = json.loads(index.read_text())
        fake["vectors"].pop()
        index.write_text(json.dumps(fake))
        manifest = directory / "manifest.json"
        data = json.loads(manifest.read_text())
        data["files"]["diag.faiss"] = _digest(index.read_bytes())
        manifest.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "count"):
            self.store.load(self.signature, self.data)

    def test_invalid_pointer(self):
        self.build()
        (self.store.root / "current.json").write_text('{"generation":"../outside"}')
        with self.assertRaisesRegex(ValueError, "generation"):
            self.store.load(self.signature, self.data)

    def test_invalid_corpus_and_empty_diagnostics(self):
        for raw in ("{}", "[]", '[{"question":"x"}]', '[{"question":null}]'):
            self.source.write_text(raw)
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                read_corpus(self.data)

    def test_invalid_batch(self):
        for size in (0, 129, True):
            with self.subTest(size=size), self.assertRaises(ValueError):
                self.store.rebuild(self.signature, self.data, self.encode, size)

    def test_wrong_embedding_shape(self):
        with self.assertRaisesRegex(ValueError, "dimensions"):
            self.build(lambda texts: np.zeros((len(texts), 4), dtype=np.float32))
        self.assertFalse((self.store.root / "current.json").exists())

    def test_real_faiss_when_available(self):
        try:
            import faiss
        except ImportError:
            self.skipTest("FAISS not installed")
        self.store.backend = faiss
        result = self.build()
        self.assertEqual(result.indexes["index"].ntotal, 5)
        self.assertEqual(self.store.load(self.signature, self.data).indexes["diag"].ntotal, 2)


if __name__ == "__main__":
    unittest.main()
