"""Phase 3A: read-only embedding comparison, no ROS, no index writes."""
import argparse
import json
import os
from pathlib import Path
import time

import numpy as np

from qbo_driver.qbo_aiml.answer_policy import entry_identity, normalize
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, EMBEDDING_FORMAT, IndexStore


# (id, raw user query, group, accepted corpus variant, kind, domain).
# Labels are fixed before running; equivalent entries sharing the variant are accepted.
# The diagnostic queries use the production context format, but no hard routing.
CASES = (
    ("identity_exact", "Qui es-tu ?", "exact", "qui es-tu", "conversation", "dialog"),
    ("name", "Quel est ton prénom ?", "paraphrase", "qui es-tu", "conversation", "dialog"),
    ("intro", "Parle-moi un peu de toi", "paraphrase", "qui es-tu", "conversation", "dialog"),
    ("voltage_exact", "tension actuelle batterie", "exact", "tension actuelle batterie", "get", "battery"),
    ("voltage", "Combien de volts possède ta batterie ?", "paraphrase", "tension actuelle batterie", "get", "battery"),
    ("nominal", "À combien s'élève la tension nominale de ta batterie ?", "paraphrase", "quelle est la tension nominale", "get", "battery"),
    ("capacity", "Quelle capacité en ampères-heures stocke ta batterie ?", "paraphrase", "quelle est la capacite batterie", "get", "battery"),
    ("runtime", "Combien de temps peux-tu encore fonctionner sur batterie ?", "paraphrase", "quelle est l autonomie estimee", "get", "battery"),
    ("color_read", "De quelle couleur est actuellement ton nez ?", "paraphrase", "quelle est la couleur du nez", "get", "nose"),
    ("color_command", "allume le nez en jaune", "exact", "mets le nez en jaune", "set", "nose"),
    ("status", "Est-ce que ton nez fonctionne correctement ?", "paraphrase", "le nez est operationnel", "explain", "nose"),
    ("diag_battery", "diagnostic warn robot qbo hardware Qboard_3 component Battery Controller issue Battery Controller: Low battery", "diagnostic", "Battery Controller: Low battery", "diagnostic", "battery"),
    ("diag_pan", "diagnostic error robot qbo hardware qbo_dynamixel component head_pan_joint issue Register read failed", "diagnostic", "Register read failed", "diagnostic", "head_pan_joint"),
    ("diag_tilt", "diagnostic error robot qbo hardware qbo_dynamixel component head_tilt_joint issue Register read failed", "diagnostic", "Register read failed", "diagnostic", "head_tilt_joint"),
    ("japan", "Quelle est la capitale du Japon ?", "negative", None, None, None),
    ("weather", "Quelle est la météo demain ?", "negative", None, None, None),
    ("math", "Combien font deux plus deux ?", "negative", None, None, None),
    ("role", "Quel est ton rôle dans la maison ?", "negative", None, None, None),
    ("negation", "Ne mets pas ton nez en jaune", "negative", None, None, None),
    ("diag_unknown", "diagnostic error robot qbo hardware qbo_dynamixel component head_pan_joint issue Register write failed", "diagnostic_negative", None, None, None),
)


def unit_vectors(vectors):
    vectors = np.asarray(vectors, dtype=np.float32)
    if vectors.ndim != 2 or not np.isfinite(vectors).all():
        raise ValueError("Invalid embedding matrix")
    norms = np.linalg.norm(vectors, axis=1, keepdims=True)
    if not np.isfinite(norms).all() or (norms <= 0).any():
        raise ValueError("Invalid embedding norm")
    return np.ascontiguousarray(vectors / norms, dtype=np.float32)


def pool_hidden(hidden, mask):
    """Pool a single forward pass both ways, masking padding for the mean."""
    hidden, mask = np.asarray(hidden, dtype=np.float32), np.asarray(mask, dtype=bool)
    if hidden.ndim != 3 or mask.shape != hidden.shape[:2] or not hidden.shape[1]:
        raise ValueError("Invalid hidden state or attention mask shapes")
    if not mask[:, 0].all():
        raise ValueError("CLS must be a non-padding token")
    counts = mask.sum(axis=1, keepdims=True)
    if (counts == 0).any():
        raise ValueError("Empty attention mask")
    mean = np.where(mask[..., None], hidden, 0).sum(axis=1) / counts
    return {"cls": unit_vectors(hidden[:, 0, :]), "mean": unit_vectors(mean)}


def targets_for(case, pairs):
    _, _, _, variant, kind, domain = case
    if variant is None:
        return set()
    target = {entry_identity(p["entry"]) for p in pairs
              if p["entry"]["meta"].get("intent_kind") == kind
              and p["entry"]["meta"].get("domain") == domain
              and any(normalize(q) == normalize(variant) for q in p["entry"]["question_variants"])}
    if not target:
        raise ValueError(f"Missing ground-truth entry for {case[0]}: {variant}")
    return target


def rank_entries(scores, pairs):
    """Rank distinct corpus entries by their highest scoring variant."""
    scores = np.asarray(scores)
    if scores.shape != (len(pairs),) or not np.isfinite(scores).all():
        raise ValueError("Invalid retrieval scores")
    best = {}
    for pair, score in zip(pairs, scores):
        identity = entry_identity(pair["entry"])
        item = pair["entry"]
        row = dict(identity=identity, score=float(score), variant=pair["question"],
                   kind=item["meta"].get("intent_kind"), domain=item["meta"].get("domain"))
        if identity not in best or row["score"] > best[identity]["score"]:
            best[identity] = row
    return sorted(best.values(), key=lambda row: (-row["score"], row["identity"]))


def evaluate(case, scores, pairs):
    targets = targets_for(case, pairs)
    ranked = rank_entries(scores, pairs)
    if not ranked:
        raise ValueError("Empty search index")
    correct = [i for i, row in enumerate(ranked, 1) if row["identity"] in targets]
    wrong = [row for row in ranked if row["identity"] not in targets]
    rank = correct[0] if correct else None
    best_correct = ranked[rank - 1]["score"] if rank else None
    best_wrong = wrong[0]["score"] if wrong else None
    # Never present negative scores as a probability or a false acceptance rate.
    return dict(case=case[0], group=case[2], query=case[1],
                target_variant=case[3], target_kind=case[4], target_domain=case[5],
                rank=rank, top_score=ranked[0]["score"],
                correct_score=best_correct, wrong_score=best_wrong,
                separation=best_correct-best_wrong if rank and best_wrong is not None else None,
                top=[{k: v for k, v in row.items() if k != "identity"} for row in ranked[:5]])


def summarize(rows):
    report = {}
    for group in ("exact", "paraphrase", "diagnostic", "negative", "diagnostic_negative"):
        subset = [r for r in rows if r["group"] == group]
        if not subset:
            continue
        scores = np.array([r["top_score"] for r in subset])
        result = dict(count=len(subset), top_score_min=float(scores.min()),
                      top_score_median=float(np.median(scores)), top_score_max=float(scores.max()))
        if group in ("exact", "paraphrase", "diagnostic"):
            result.update(top1=sum(r["rank"] == 1 for r in subset),
                          top5=sum(r["rank"] is not None and r["rank"] <= 5 for r in subset),
                          mrr=sum(1/r["rank"] if r["rank"] else 0 for r in subset)/len(subset),
                          median_separation=float(np.median([r["separation"] for r in subset])))
        report[group] = result
    return report


def encode_both(model, tokenizer, texts, batch_size):
    import torch
    output = {"cls": [], "mean": []}
    start = time.perf_counter()
    for i in range(0, len(texts), batch_size):
        inputs = tokenizer(texts[i:i+batch_size], return_tensors="pt",
                           padding=True, truncation=True, max_length=512)
        with torch.no_grad():
            hidden = model(**inputs).last_hidden_state.cpu().numpy()
        vectors = pool_hidden(hidden, inputs["attention_mask"].cpu().numpy())
        for method in output:
            output[method].append(vectors[method])
    return {k: np.concatenate(v) for k,v in output.items()}, time.perf_counter()-start


def run(args):
    # Explicit offline mode and local_files_only: no downloads or dependency updates.
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    import faiss
    import torch
    import transformers
    from transformers import AutoModel, AutoTokenizer

    start = time.perf_counter()
    tokenizer = AutoTokenizer.from_pretrained(args.model, local_files_only=True)
    model = AutoModel.from_pretrained(args.model, local_files_only=True).cpu().eval()
    model_load_s = time.perf_counter()-start
    signature = dict(model=args.model, revision=getattr(model.config, "_commit_hash", None),
                     dimension=int(model.config.hidden_size), format=EMBEDDING_FORMAT)
    store = IndexStore(args.index_dir, faiss)
    before = (store.root / "current.json").read_bytes()
    bundle = store.load(signature, args.data_dir)
    pairs = bundle.pairs["index"]
    diag_pairs = bundle.pairs["diag"]
    diag_ids = [i for i,p in enumerate(pairs) if p["entry"]["meta"].get("intent_kind") == "diagnostic"]
    if [pairs[i] for i in diag_ids] != diag_pairs:
        raise ValueError("Diagnostic mapping mismatch")
    for case in CASES:
        targets_for(case, diag_pairs if case[2].startswith("diagnostic") else pairs)

    # Reference matrices are copies reconstructed from read-only loaded indexes.
    stored = {key: np.asarray(index.reconstruct_n(0, index.ntotal), dtype=np.float32)
              for key,index in bundle.indexes.items()}
    for key, matrix in stored.items():
        if matrix.shape != (len(bundle.pairs[key]), signature["dimension"]) or not np.isfinite(matrix).all():
            raise ValueError("Invalid persisted matrix")
    questions = [p["question"] for p in pairs]
    queries = [c[1] if c[2].startswith("diagnostic") else c[1].lower() for c in CASES]
    corpus, query, timings = {}, {}, {}
    for prefix in ("passage: ", "query: ", ""):
        corpus[prefix], timings["corpus_"+(prefix.strip() or "none")] = encode_both(
            model,tokenizer,[prefix+q for q in questions],args.batch_size)
    # Individual queries reproduce the production single-query batch shape.
    for prefix in ("query: ", ""):
        query[prefix], timings["queries_"+(prefix.strip() or "none")] = encode_both(
            model,tokenizer,[prefix+q for q in queries],1)
    padding_text = "query: "+queries[0]
    solo, _ = encode_both(model,tokenizer,[padding_text],1)
    padded, _ = encode_both(model,tokenizer,[padding_text,"query: "+("une question plus longue " * 20)],2)

    # Compare one variable at a time: pooling or prefix. The no-prefix case is a control.
    configs = {
        "persisted_cls_qp": (stored["index"], stored["diag"], query["query: "]["cls"]),
        "recomputed_cls_qp": (corpus["passage: "]["cls"], None, query["query: "]["cls"]),
        "mean_qp": (corpus["passage: "]["mean"], None, query["query: "]["mean"]),
        "mean_qq": (corpus["query: "]["mean"], None, query["query: "]["mean"]),
        "mean_no_prefix": (corpus[""]["mean"], None, query[""]["mean"]),
    }
    methods = {}
    for name,(matrix,diag_matrix,qvectors) in configs.items():
        if diag_matrix is None:
            diag_matrix = matrix[diag_ids]
        rows = [evaluate(case, (diag_matrix if case[2].startswith("diagnostic") else matrix) @ qvectors[i],
                         diag_pairs if case[2].startswith("diagnostic") else pairs)
                for i,case in enumerate(CASES)]
        methods[name] = dict(summary=summarize(rows), cases=rows)
    diffs = {}
    for key, reconstructed in (("index",corpus["passage: "]["cls"]),
                               ("diag",corpus["passage: "]["cls"][diag_ids])):
        original = stored[key]
        diffs[key] = dict(max_abs=float(np.max(np.abs(original-reconstructed))),
                          min_cosine=float(np.min(np.sum(unit_vectors(original)*reconstructed, axis=1))),
                          norm_min=float(np.min(np.linalg.norm(original, axis=1))),
                          norm_max=float(np.max(np.linalg.norm(original, axis=1))))
    unchanged = before == (store.root/"current.json").read_bytes()
    if not unchanged:
        raise RuntimeError("Index generation changed externally during audit; repeat with node stopped")
    # Revalidate manifest and all file digests, including corpus, at the end.
    if store.load(signature,args.data_dir).generation != bundle.generation:
        raise RuntimeError("Index generation changed during audit")

    return dict(generation=bundle.generation, signature=signature, device="cpu",
                versions=dict(torch=str(torch.__version__), transformers=transformers.__version__,
                              numpy=np.__version__, faiss=getattr(faiss,"__version__","unknown")),
                corpus_variants=len(pairs), diagnostic_variants=len(diag_pairs),
                distinct_entries=len({entry_identity(p["entry"]) for p in pairs}),
                model_load_s=model_load_s, batch_size=args.batch_size, timings_s=timings,
                persisted_comparison=diffs, pointer_unchanged=unchanged,
                padding_test={k:float(np.max(np.abs(solo[k][0]-padded[k][0]))) for k in solo},
                methods=methods)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", required=True, type=Path)
    parser.add_argument("--index-dir", default=DEFAULT_INDEX_DIR)
    parser.add_argument("--model", default="intfloat/e5-small-v2")
    parser.add_argument("--batch-size", type=int, default=32, choices=range(1,65), metavar="1..64")
    parser.add_argument("--json", action="store_true", help="Full JSON report on stdout; no file writes")
    args = parser.parse_args()
    report = run(args)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
        return
    print("=== AIML EMBEDDING AUDIT — read only ===")
    print("Generation:",report["generation"], "| Device:",report["device"])
    print("Model:",report["signature"], "| load s:",round(report["model_load_s"],3))
    print("Variants:",report["corpus_variants"],"diag:",report["diagnostic_variants"],
          "entries:",report["distinct_entries"])
    print("Persisted comparison:",report["persisted_comparison"])
    print("Padding max abs:",report["padding_test"])
    for name,method in report["methods"].items():
        print("\n===",name,"===")
        for group,metrics in method["summary"].items():
            print(group, json.dumps(metrics,ensure_ascii=False))
        for row in method["cases"]:
            top=row["top"][0]
            print(f"{row['case']:16} rank={str(row['rank']):4} score={row['top_score']:.4f} "
                  f"gap={str(round(row['separation'],4)) if row['separation'] is not None else '-':>7} "
                  f"| {top['kind']}/{top['domain']} | {top['variant']}")
    print("\nTimings s (both pooling modes computed together):",report["timings_s"])
    print("Index unchanged and revalidated:",report["pointer_unchanged"])


if __name__ == "__main__":
    main()
