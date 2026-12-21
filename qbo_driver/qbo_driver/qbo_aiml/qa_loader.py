"""Shared E5 embedding and search. Index publication is managed by IndexStore."""
import numpy as np

from qbo_driver.qbo_aiml.index_store import EMBEDDING_FORMAT, IndexStore


class QALoader:
    def __init__(self, model_name, logger, data_dir, index_dir):
        self.logger = logger
        self.data_dir = data_dir
        self.index_dir = index_dir
        self.model_name = model_name
        self.tokenizer = None
        self.model = None
        self.index = None
        self.qa_pairs = []

        if model_name:
            from transformers import AutoTokenizer, AutoModel
            self.logger.info(f"🔄 Chargement embedding model: {model_name}")
            self.tokenizer = AutoTokenizer.from_pretrained(model_name)
            self.model = AutoModel.from_pretrained(model_name).eval()
            self.logger.info("✅ Embedding model prêt.")
        else:
            self.logger.info("🔁 Embedding non chargé (partage attendu).")

    def share_embedding(self, other_loader):
        self.tokenizer = other_loader.tokenizer
        self.model = other_loader.model
        self.model_name = other_loader.model_name

    @property
    def signature(self):
        return {
            "model": self.model_name,
            "revision": getattr(self.model.config, "_commit_hash", None),
            "dimension": int(self.model.config.hidden_size),
            "format": EMBEDDING_FORMAT,
        }

    def encode(self, sentences):
        import torch
        inputs = self.tokenizer(sentences, return_tensors="pt", truncation=True, padding=True)
        with torch.no_grad():
            vectors = self.model(**inputs).last_hidden_state[:, 0].cpu().numpy()
        vectors = np.asarray(vectors, dtype=np.float32)
        norms = np.linalg.norm(vectors, axis=1, keepdims=True)
        if not np.isfinite(vectors).all() or not np.isfinite(norms).all() or (norms <= 0).any():
            raise ValueError("Invalid embedding vector")
        return np.ascontiguousarray(vectors / norms, dtype=np.float32)

    def activate(self, bundle, prefix):
        self.index = bundle.indexes[prefix]
        self.qa_pairs = bundle.pairs[prefix]

    def load_latest_index(self, prefix="index"):
        """Standalone test-engine compatibility; read only committed generations."""
        import faiss
        try:
            bundle = IndexStore(self.index_dir, faiss).load(self.signature, self.data_dir)
            self.activate(bundle, prefix)
            self.logger.info(f"✅ Index chargé : {bundle.generation} ({len(self.qa_pairs)} variantes)")
            return True
        except Exception as exc:
            self.logger.error(f"Index unavailable: {exc}")
            return False

    def search(self, sentence):
        candidates = self.search_topk(sentence, k=1)
        if not candidates:
            return None, 0.0
        return candidates[0]["item"], candidates[0]["score"]

    def search_topk(self, sentence, k=5):
        if self.model is None or self.tokenizer is None or self.index is None:
            self.logger.warn("⚠ Embedding ou index indisponible.")
            return []
        if k <= 0:
            return []
        qvec = self.encode(["query: " + sentence])
        scores, indices = self.index.search(qvec, min(k, len(self.qa_pairs)))
        return [
            {"item": self.qa_pairs[idx]["entry"], "score": float(score)}
            for idx, score in zip(indices[0], scores[0])
            if 0 <= idx < len(self.qa_pairs) and np.isfinite(score)
        ]
