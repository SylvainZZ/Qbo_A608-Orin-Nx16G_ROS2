"""Phase 3C: offline English vs multilingual E5, no production index writes."""
import argparse
import gc
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

from qbo_driver.qbo_aiml import answer_policy as policy
from qbo_driver.qbo_aiml import semantic_benchmark as benchmark
from qbo_driver.qbo_aiml.benchmark_cases import CASES
from qbo_driver.qbo_aiml.embedding_audit import encode_both
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, IndexStore


MODEL_ID = "intfloat/multilingual-e5-small"
REVISION = "4a4cddf9cf6d77a61cc1c73f824ec2127773db85"
REQUIRED_FILES = ("config.json", "model.safetensors", "tokenizer.json",
                  "tokenizer_config.json", "special_tokens_map.json")
FORMAT = "e5-mean-l2-ip-query-passage-experimental"


def snapshot_path(directory):
    """Require the dedicated pinned snapshot, not an arbitrary model or URL."""
    path = Path(directory).expanduser().resolve()
    if (path.name != REVISION or path.parent.name != "snapshots"
            or path.parent.parent.name != "models--intfloat--multilingual-e5-small"):
        raise ValueError(f"Expected {MODEL_ID} pinned snapshot {REVISION}")
    for filename in REQUIRED_FILES:
        file = path / filename
        if not file.is_file() or file.stat().st_size == 0:
            raise ValueError(f"Incomplete local model: {file}")
    return path


def file_hashes(path):
    out = {}
    for filename in REQUIRED_FILES:
        h = hashlib.sha256()
        with (path / filename).open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                h.update(chunk)
        out[filename] = h.hexdigest()
    return out


def compare_rows(reference, candidate):
    """Paired rank/decision transitions, never infer correctness from cosine."""
    if len(reference) != len(candidate) or not reference:
        raise ValueError("Incompatible benchmark sizes")
    records = []
    for a, b in zip(reference, candidate):
        if any(a[k] != b[k] for k in ("id", "group", "query", "expected_outcome", "target")):
            raise ValueError("Benchmark case mismatch")
        if a["raw"]["target_present"] != b["raw"]["target_present"]:
            raise ValueError("Benchmark target mismatch")
        ar, br = a["raw"]["rank"], b["raw"]["rank"]
        positive = a["raw"]["target_present"]
        if positive and (ar is None or br is None):
            raise ValueError("Missing annotated retrieval rank")
        if not positive and (ar is not None or br is not None):
            raise ValueError("Unexpected rank for unknown target")
        ap, bp = a["policy"]["passed"], b["policy"]["passed"]
        records.append(dict(id=a["id"], group=a["group"], query=a["query"],
                            target_present=positive, previous_rank=ar, candidate_rank=br,
                            rank_change=("improved" if br < ar else "regressed" if br > ar else "same")
                                if positive else "not_applicable",
                            top1_gain=positive and br == 1 and ar != 1,
                            top1_loss=positive and ar == 1 and br != 1,
                            policy_change="gained" if bp and not ap else "lost" if ap and not bp else "same",
                            previous_outcome=a["policy"]["outcome"], candidate_outcome=b["policy"]["outcome"]))
    return records


def paired_summary(records):
    out = {}
    for group in ["all"] + list(dict.fromkeys(r["group"] for r in records)):
        subset = [r for r in records if group == "all" or r["group"] == group]
        out[group] = dict(count=len(subset), targets=sum(r["target_present"] for r in subset),
                          rank_improved=sum(r["rank_change"]=="improved" for r in subset),
                          rank_regressed=sum(r["rank_change"]=="regressed" for r in subset),
                          top1_gained=sum(r["top1_gain"] for r in subset),
                          top1_lost=sum(r["top1_loss"] for r in subset),
                          policy_gained=sum(r["policy_change"]=="gained" for r in subset),
                          policy_lost=sum(r["policy_change"]=="lost" for r in subset))
    return out


def score_summary(rows):
    """Descriptive score distributions only, not a threshold calibration."""
    out = {}
    for group in ["all"] + list(dict.fromkeys(r["group"] for r in rows)):
        subset = [r for r in rows if group == "all" or r["group"] == group]
        for label, positive in (("target", True), ("no_target", False)):
            scores = [r["raw"]["top_score"] for r in subset if r["raw"]["target_present"] == positive]
            if scores:
                out.setdefault(group, {})[label] = dict(count=len(scores), min=float(np.min(scores)),
                    median=float(np.median(scores)), max=float(np.max(scores)))
    return out


def evaluate_candidate(bundle, model, tokenizer, batch_size, faiss):
    main, diag = bundle.pairs["index"], bundle.pairs["diag"]
    benchmark.validate_cases(CASES, main, diag)
    diag_ids = [i for i,p in enumerate(main) if policy.kind(p["entry"]) == "diagnostic"]
    if [main[i] for i in diag_ids] != diag:
        raise ValueError("Diagnostic mapping mismatch")
    raw = [c["query"] if c["group"]=="diagnostic" else c["query"].lower() for c in CASES]
    routed = [c["query"] if c["group"]=="diagnostic" else policy.query_text(c["query"]).lower() for c in CASES]
    unique = list(dict.fromkeys(raw+routed))
    qloc = {q:i for i,q in enumerate(unique)}
    q, qt = encode_both(model, tokenizer, ["query: "+s for s in unique], 1)
    corpus, ct = encode_both(model, tokenizer, ["passage: "+p["question"] for p in main], batch_size)
    # No IndexStore.rebuild/activate/write_index: only in-process matrices.
    dim = int(model.config.hidden_size)
    indexes = {}
    for key, matrix in (("index",corpus["mean"]),("diag",corpus["mean"][diag_ids])):
        index = faiss.IndexFlatIP(dim)
        index.add(np.ascontiguousarray(matrix,dtype=np.float32))
        indexes[key] = index
    rows = []
    for i, c in enumerate(CASES):
        key = "diag" if c["group"]=="diagnostic" else "index"
        pairs = bundle.pairs[key]
        scores = benchmark.faiss_scores(indexes[key],q["mean"][qloc[raw[i]]],len(pairs))
        pscores = scores if raw[i]==routed[i] else benchmark.faiss_scores(
            indexes[key],q["mean"][qloc[routed[i]]],len(pairs))
        rows.append(dict(id=f"B{i+1:03d}",group=c["group"],query=c["query"],
                         expected_outcome=c["outcome"],target=c["variant"],
                         raw=benchmark.raw_result(c,scores,pairs),
                         policy=benchmark.policy_result(c,benchmark.candidates(pscores,pairs),pairs)))
    return dict(summary=benchmark.summarize(rows),cases=rows,corpus_encode_s=ct,
                query_encode_s=qt,unique_queries=len(unique))


def run(args):
    # Keep the default English model in its existing cache. Candidate is
    # loaded by absolute local path. Both model loaders are offline.
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    path = snapshot_path(args.candidate_dir)
    hashes = file_hashes(path)
    import faiss
    from transformers import AutoModel, AutoTokenizer
    store = IndexStore(args.index_dir, faiss)
    before = (store.root/"current.json").read_bytes()
    baseline = benchmark.run(argparse.Namespace(data_dir=args.data_dir,index_dir=args.index_dir,
                                               model="intfloat/e5-small-v2",batch_size=args.batch_size))
    gc.collect()
    bundle = store.load(baseline["signature"],args.data_dir)
    if bundle.generation != baseline["generation"]:
        raise RuntimeError("Generation changed after baseline")
    start = time.perf_counter()
    tokenizer = AutoTokenizer.from_pretrained(str(path),local_files_only=True,use_fast=True,
                                               trust_remote_code=False)
    if not tokenizer.is_fast:
        raise ValueError("Fast tokenizer required; no new dependencies should be needed")
    model = AutoModel.from_pretrained(str(path),local_files_only=True,use_safetensors=True,
                                      trust_remote_code=False).cpu().eval()
    load_s = time.perf_counter()-start
    if int(model.config.hidden_size) != 384:
        raise ValueError("Unexpected candidate embedding dimension")
    result = evaluate_candidate(bundle,model,tokenizer,args.batch_size,faiss)
    result["model_load_s"] = load_s
    result["signature"] = dict(model=MODEL_ID,revision=REVISION,dimension=384,format=FORMAT,
                               file_sha256=hashes)
    if hashes != file_hashes(path):
        raise RuntimeError("Candidate model files changed during benchmark")
    if (before != (store.root/"current.json").read_bytes()
            or store.load(baseline["signature"],args.data_dir).generation != bundle.generation):
        raise RuntimeError("Production index changed during benchmark")
    methods = baseline["methods"]
    methods["multilingual_mean_qp"] = result
    for name in methods:
        methods[name]["score_distributions"] = score_summary(methods[name]["cases"])
    # The English mean comparison isolates model change, not pooling.
    comparisons = {}
    for name in ("current_cls_qp","experimental_mean_qp"):
        records = compare_rows(methods[name]["cases"],result["cases"])
        comparisons[name+"_to_multilingual"] = dict(summary=paired_summary(records),cases=records)
    baseline.update(methods=methods,comparisons=comparisons,pointer_unchanged=True,
                    benchmark_phase="3C",candidate_dir=str(path))
    return baseline


def print_report(report):
    print("=== AIML Phase 3C — offline read only ===")
    print("Generation:",report["generation"],"Fixture:",report["fixture_sha256"])
    print("Device:",report["device"],"Thresholds:",report["thresholds"],"margin:",report["margin"])
    print("English model:",report["signature"])
    print("Candidate:",report["methods"]["multilingual_mean_qp"]["signature"])
    for name, method in report["methods"].items():
        print("\n===",name,"===")
        for group,m in method["summary"].items():
            print(f"{group:12} top1={m['top1']}/{m['retrieval_targets']} top5={m['top5']}/{m['retrieval_targets']} "
                  f"MRR={m['mrr']} policy={m['policy_pass']}/{m['count']} "
                  f"failed_abstentions={m['failed_abstentions']}/{m['expected_abstentions']} {m['policy_outcomes']}")
        print("Score distributions:",json.dumps(method["score_distributions"],ensure_ascii=False))
    for name,comparison in report["comparisons"].items():
        print("\n=== PAIRWISE",name,"===")
        for group,metrics in comparison["summary"].items():
            print(group,metrics)
        for row in comparison["cases"]:
            if row["rank_change"] in {"improved","regressed"} or row["policy_change"]!="same":
                print(row["id"],row["previous_rank"],"->",row["candidate_rank"],row["rank_change"],
                      "policy",row["previous_outcome"],"->",row["candidate_outcome"],"|",row["query"])
    print("\nIndex unchanged and revalidated:",report["pointer_unchanged"])
    print("English model/corpus/queries s:",report["model_load_s"],report["corpus_encode_s"],report["query_encode_s"])
    c=report["methods"]["multilingual_mean_qp"]
    print("Multilingual model/corpus/queries s:",c["model_load_s"],c["corpus_encode_s"],c["query_encode_s"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir",type=Path,required=True)
    parser.add_argument("--candidate-dir",type=Path,required=True,
                        help="Pinned multilingual snapshot in isolated cache")
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args = parser.parse_args()
    report = run(args)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    else:
        print_report(report)


if __name__ == "__main__":
    main()
