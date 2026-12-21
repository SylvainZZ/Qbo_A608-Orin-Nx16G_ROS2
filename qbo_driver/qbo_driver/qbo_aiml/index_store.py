"""Versioned, transactional FAISS index storage for the two AIML search domains."""
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import uuid

DEFAULT_INDEX_DIR = "~/.local/share/qbo/aiml/index"
SCHEMA_VERSION = 1
EMBEDDING_FORMAT = "e5-cls-l2-ip-query-passage-v1"
PREFIXES = ("index", "diag")
FILES = tuple(f"{prefix}.{ext}" for prefix in PREFIXES for ext in ("faiss", "json"))


def _digest(data):
    return hashlib.sha256(data).hexdigest()


def _write_json(path, data):
    with path.open("w", encoding="utf-8") as stream:
        json.dump(data, stream, ensure_ascii=False, indent=2)
        stream.flush()
        os.fsync(stream.fileno())


def _sync_dir(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def _diagnostic(pair):
    return pair["entry"].get("meta", {}).get("intent_kind") == "diagnostic"


def read_corpus(data_dir):
    """Snapshot QA data once so both indexes describe exactly the same corpus."""
    hashes, pairs = {}, []
    for path in sorted(Path(data_dir).glob("*.json")):
        raw = path.read_bytes()
        hashes[path.name] = _digest(raw)
        entries = json.loads(raw)
        if not isinstance(entries, list):
            raise ValueError(f"{path.name}: expected a QA list")
        for entry in entries:
            if not isinstance(entry, dict) or not isinstance(entry.get("meta", {}), dict):
                raise ValueError(f"{path.name}: invalid QA entry")
            variants = entry.get("question_variants", [entry.get("question")])
            if not isinstance(variants, list) or not variants:
                raise ValueError(f"{path.name}: no question variants")
            for question in variants:
                if not isinstance(question, str) or not question.strip():
                    raise ValueError(f"{path.name}: invalid question variant")
                pairs.append({"question": question, "entry": entry})
    if not pairs or not any(map(_diagnostic, pairs)):
        raise ValueError("Corpus must contain questions and diagnostics")
    return hashes, pairs


@dataclass(frozen=True)
class IndexBundle:
    generation: str
    indexes: dict
    pairs: dict


class IndexStore:
    """Readers use a single committed generation. A failed build never switches it."""
    def __init__(self, path, backend):
        self.root = Path(path).expanduser().resolve()
        self.backend = backend

    def _checked_bundle(self, generation, signature, corpus_hashes, expected_pairs):
        if not isinstance(generation, str) or not re.fullmatch(r"[a-f0-9]{32}", generation):
            raise ValueError("Invalid index generation")
        directory = self.root / generation
        manifest = _read_json(directory / "manifest.json")
        if (manifest.get("schema") != SCHEMA_VERSION
                or manifest.get("generation") != generation
                or manifest.get("embedding") != signature
                or manifest.get("corpus") != corpus_hashes):
            raise ValueError("Index schema, embedding or QA corpus changed; rebuild required")
        hashes = manifest["files"]
        if set(hashes) != set(FILES):
            raise ValueError("Invalid index file manifest")
        for name in FILES:
            if _digest((directory / name).read_bytes()) != hashes[name]:
                raise ValueError(f"Index checksum mismatch: {name}")
        indexes, pairs = {}, {}
        expected = {"index": expected_pairs,
                    "diag": [pair for pair in expected_pairs if _diagnostic(pair)]}
        for prefix in PREFIXES:
            items = _read_json(directory / f"{prefix}.json")
            if items != expected[prefix]:
                raise ValueError(f"{prefix}: QA mapping differs from corpus")
            index = self.backend.read_index(str(directory / f"{prefix}.faiss"))
            if (not isinstance(index, self.backend.IndexFlatIP)
                    or index.metric_type != self.backend.METRIC_INNER_PRODUCT
                    or index.d != signature["dimension"]
                    or index.ntotal != len(items) or not items):
                raise ValueError(f"{prefix}: invalid index type, dimensions or count")
            indexes[prefix], pairs[prefix] = index, items
        return IndexBundle(generation, indexes, pairs)

    def load(self, signature, data_dir):
        hashes, pairs = read_corpus(data_dir)
        pointer = _read_json(self.root / "current.json")
        return self._checked_bundle(pointer["generation"], signature, hashes, pairs)

    def rebuild(self, signature, data_dir, encode, batch_size):
        if type(batch_size) is not int or not 1 <= batch_size <= 128:
            raise ValueError("Embedding batch size must be in [1, 128]")
        hashes, pairs = read_corpus(data_dir)
        generation = uuid.uuid4().hex
        self.root.mkdir(parents=True, exist_ok=True)
        directory = self.root / generation
        directory.mkdir(mode=0o700)
        pointer_tmp = self.root / f".current-{generation}.tmp"
        committed = False
        try:
            dim = signature["dimension"]
            indexes = {prefix: self.backend.IndexFlatIP(dim) for prefix in PREFIXES}
            diag_pairs = []
            for start in range(0, len(pairs), batch_size):
                batch = pairs[start:start + batch_size]
                vectors = encode(["passage: " + pair["question"] for pair in batch])
                if vectors.shape != (len(batch), dim):
                    raise ValueError("Unexpected embedding dimensions")
                indexes["index"].add(vectors)
                mask = [i for i, pair in enumerate(batch) if _diagnostic(pair)]
                if mask:
                    indexes["diag"].add(vectors[mask])
                    diag_pairs.extend(batch[i] for i in mask)
            for prefix, mapping in (("index", pairs), ("diag", diag_pairs)):
                path = directory / f"{prefix}.faiss"
                self.backend.write_index(indexes[prefix], str(path))
                with path.open("rb") as stream:
                    os.fsync(stream.fileno())
                _write_json(directory / f"{prefix}.json", mapping)
            _write_json(directory / "manifest.json", {
                "schema": SCHEMA_VERSION, "generation": generation,
                "embedding": signature, "corpus": hashes,
                "files": {name: _digest((directory / name).read_bytes()) for name in FILES},
            })
            # Reject changes during a build rather than publishing a stale snapshot.
            latest_hashes, latest_pairs = read_corpus(data_dir)
            bundle = self._checked_bundle(generation, signature, latest_hashes, latest_pairs)
            _sync_dir(directory)
            _sync_dir(self.root)
            _write_json(pointer_tmp, {"generation": generation})
            os.replace(pointer_tmp, self.root / "current.json")
            committed = True
            # The rename is the commit point; don't report a rollback after it.
            try:
                _sync_dir(self.root)
            except OSError:
                pass  # Atomic visibility is retained; durability on power loss is not guaranteed.
            return bundle
        finally:
            if not committed:
                try:
                    pointer_tmp.unlink(missing_ok=True)
                finally:
                    shutil.rmtree(directory, ignore_errors=True)
