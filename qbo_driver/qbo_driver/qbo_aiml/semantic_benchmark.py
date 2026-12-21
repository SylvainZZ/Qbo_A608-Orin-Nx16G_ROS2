"""Read-only Phase 3B benchmark: raw retrieval and unchanged production policy."""
import argparse
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

from qbo_driver.qbo_aiml import answer_policy as policy
from qbo_driver.qbo_aiml.benchmark_cases import CASES
from qbo_driver.qbo_aiml.embedding_audit import encode_both, rank_entries
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, EMBEDDING_FORMAT, IndexStore


def targets(case, pairs):
    if case["variant"] is None:
        return set()
    variants = {policy.normalize(x) for x in (case["variant"], *case["alternatives"])}
    result = {policy.entry_identity(p["entry"]) for p in pairs
              if policy.kind(p["entry"]) == case["kind"]
              and p["entry"]["meta"].get("domain") == case["domain"]
              and any(policy.normalize(q) in variants for q in p["entry"]["question_variants"])}
    if not result:
        raise ValueError(f"No target for {case['query']}")
    return result


def validate_cases(cases, main, diag):
    known = {policy.normalize(p["question"]) for p in main}
    seen = set()
    for c in cases:
        query = policy.normalize(c["query"])
        if not query or query in seen:
            raise ValueError(f"Duplicate/empty query: {c['query']}")
        seen.add(query)
        if c["group"] in {"paraphrase", "technical", "contrast", "unknown"} and query in known:
            raise ValueError(f"Novel query already in corpus: {c['query']}")
        targets(c, diag if c["group"] == "diagnostic" else main)


def candidates(scores, pairs):
    if scores.shape != (len(pairs),) or not np.isfinite(scores).all():
        raise ValueError("Invalid scores")
    return [dict(item=p["entry"], score=float(s)) for p, s in zip(pairs, scores)]


def raw_result(case, scores, pairs):
    expected = targets(case, pairs)
    ranked = rank_entries(scores, pairs)
    if not ranked:
        raise ValueError("Empty index")
    rank = next((i for i, row in enumerate(ranked, 1) if row["identity"] in expected), None)
    wrong = next((row for row in ranked if row["identity"] not in expected), None)
    correct = ranked[rank-1] if rank else None
    return dict(rank=rank, target_present=bool(expected), top_score=ranked[0]["score"],
                separation=correct["score"]-wrong["score"] if correct and wrong else None,
                top=[{k:v for k,v in row.items() if k != "identity"} for row in ranked[:5]])


def policy_result(case, scored, pairs):
    expected = targets(case, pairs)
    if case["group"] == "diagnostic":
        d = policy.select_diagnostic(scored, case["key"], case["severity"], case["message"],
                                     policy.DEFAULT_THRESHOLDS["diagnostic"])
        answer = policy.render_answer(d.item, case["params"], lambda a:a[0]) if d.item else None
        outcome = d.reason if answer is not None or d.item is None else "missing_parameters"
        success = answer is not None
    else:
        d = policy.select_conversation(scored, case["query"], policy.DEFAULT_THRESHOLDS,
                                       policy.DEFAULT_MARGIN)
        answer, outcome = policy.conversation_answer(d, case["params"], lambda a:a[0])
        success = True  # conversational abstention is a valid protocol response
    correct = d.item is not None and policy.entry_identity(d.item) in expected
    wanted = case["outcome"]
    if wanted == "abstain":
        # A wrong selected item is NOT a valid abstention even if rendering fails.
        allowed = {policy.UNKNOWN}
        if case["group"] == "action":
            allowed.add(policy.ACTION_UNCONFIRMED)
        passed = d.item is None and (not success if case["group"] == "diagnostic"
                                     else answer in allowed)
    elif wanted in {"missing_state", "action_unconfirmed"}:
        passed = d.item is None and outcome == wanted
    else:
        passed = correct and outcome == wanted and answer is not None
    if answer and ("{" in answer or "}" in answer):
        passed = False
    if passed:
        classification = "pass"
    elif d.item is None:
        classification = "safe_abstention" if not success or answer in {
            policy.UNKNOWN, policy.ACTION_UNCONFIRMED, policy.NOSE_STATUS_UNAVAILABLE} else "wrong_response"
    elif not correct:
        classification = "wrong_selection"
    elif outcome == "missing_parameters":
        classification = "safe_abstention"
    else:
        classification = "wrong_response"
    return dict(passed=bool(passed), classification=classification, outcome=outcome,
                selected_correct=bool(correct), score=d.score, response_success=success,
                answer=answer, expected_outcome=wanted)


def summarize(rows):
    result = {}
    groups = ["all"] + list(dict.fromkeys(r["group"] for r in rows))
    for group in groups:
        subset = [r for r in rows if group == "all" or r["group"] == group]
        pos = [r["raw"] for r in subset if r["raw"]["target_present"]]
        neg = [r for r in subset if r["expected_outcome"] == "abstain"]
        result[group] = dict(count=len(subset), retrieval_targets=len(pos),
            top1=sum(r["rank"] == 1 for r in pos), top5=sum(r["rank"] is not None and r["rank"] <= 5 for r in pos),
            mrr=sum(1/r["rank"] if r["rank"] else 0 for r in pos)/len(pos) if pos else None,
            policy_pass=sum(r["policy"]["passed"] for r in subset),
            expected_abstentions=len(neg), failed_abstentions=sum(not r["policy"]["passed"] for r in neg),
            policy_outcomes=dict(Counter(r["policy"]["classification"] for r in subset)))
    return result


def faiss_scores(index, q, count):
    scores, ids = index.search(np.ascontiguousarray(q[None,:], dtype=np.float32), count)
    if sorted(ids[0].tolist()) != list(range(count)):
        raise ValueError("FAISS did not return every variant exactly once")
    ordered = np.empty(count, dtype=np.float32)
    ordered[ids[0]] = scores[0]
    return ordered


def run(args):
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    import faiss
    import torch
    import transformers
    from transformers import AutoModel, AutoTokenizer
    start = time.perf_counter()
    model = AutoModel.from_pretrained(args.model, local_files_only=True).cpu().eval()
    tokenizer = AutoTokenizer.from_pretrained(args.model, local_files_only=True)
    model_load = time.perf_counter()-start
    signature = dict(model=args.model, revision=getattr(model.config,"_commit_hash",None),
                     dimension=int(model.config.hidden_size), format=EMBEDDING_FORMAT)
    store = IndexStore(args.index_dir, faiss)
    before = (store.root/"current.json").read_bytes()
    bundle = store.load(signature,args.data_dir)
    main, diag = bundle.pairs["index"], bundle.pairs["diag"]
    validate_cases(CASES, main, diag)
    diag_ids = [i for i,p in enumerate(main) if policy.kind(p["entry"]) == "diagnostic"]
    if [main[i] for i in diag_ids] != diag:
        raise ValueError("Diagnostic mapping mismatch")
    raw = [c["query"] if c["group"]=="diagnostic" else c["query"].lower() for c in CASES]
    routed = [c["query"] if c["group"]=="diagnostic" else policy.query_text(c["query"]).lower() for c in CASES]
    unique = list(dict.fromkeys(raw+routed))
    qloc = {q:i for i,q in enumerate(unique)}
    q, qtime = encode_both(model,tokenizer,["query: "+s for s in unique],1)
    corpus, ctime = encode_both(model,tokenizer,["passage: "+p["question"] for p in main],args.batch_size)
    # Candidate index exists in memory only. Use the same FlatIP engine and
    # thresholds as production; never activate or persist candidate indexes.
    experimental = {}
    for key, matrix in (("index",corpus["mean"]),("diag",corpus["mean"][diag_ids])):
        index = faiss.IndexFlatIP(signature["dimension"])
        index.add(np.ascontiguousarray(matrix,dtype=np.float32))
        experimental[key] = index
    methods = {}
    for method, indexes, vectors in (("current_cls_qp",bundle.indexes,q["cls"]),
                                      ("experimental_mean_qp",experimental,q["mean"])):
        rows = []
        for i,c in enumerate(CASES):
            key = "diag" if c["group"]=="diagnostic" else "index"
            pairs = bundle.pairs[key]
            raw_scores = faiss_scores(indexes[key],vectors[qloc[raw[i]]],len(pairs))
            policy_scores = raw_scores if raw[i]==routed[i] else faiss_scores(
                indexes[key],vectors[qloc[routed[i]]],len(pairs))
            rows.append(dict(id=f"B{i+1:03d}",group=c["group"], query=c["query"],
                             expected_outcome=c["outcome"], target=c["variant"],
                             raw=raw_result(c,raw_scores,pairs),
                             policy=policy_result(c,candidates(policy_scores,pairs),pairs)))
        methods[method] = dict(summary=summarize(rows),cases=rows)
    if before != (store.root/"current.json").read_bytes() or store.load(signature,args.data_dir).generation != bundle.generation:
        raise RuntimeError("Index changed during benchmark")
    return dict(generation=bundle.generation, signature=signature, device="cpu",
                versions=dict(torch=str(torch.__version__),transformers=transformers.__version__,
                              numpy=np.__version__,faiss=getattr(faiss,"__version__","unknown")),
                fixture_sha256=hashlib.sha256(json.dumps(CASES,sort_keys=True,ensure_ascii=False).encode()).hexdigest(),
                thresholds=policy.DEFAULT_THRESHOLDS, margin=policy.DEFAULT_MARGIN,
                model_load_s=model_load, corpus_encode_s=ctime, query_encode_s=qtime,
                cases=len(CASES), unique_queries=len(unique), pointer_unchanged=True,methods=methods)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir",type=Path,required=True)
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--model",default="intfloat/e5-small-v2")
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args = parser.parse_args()
    report = run(args)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
        return
    print("=== AIML Phase 3B — lecture seule ===")
    print("Generation:",report["generation"],"Cases:",report["cases"],"Fixture:",report["fixture_sha256"])
    print("Thresholds:",report["thresholds"],"margin:",report["margin"])
    for name,method in report["methods"].items():
        print("\n===",name,"===")
        for group, m in method["summary"].items():
            print(f"{group:12} top1={m['top1']}/{m['retrieval_targets']} top5={m['top5']}/{m['retrieval_targets']} "
                  f"MRR={m['mrr']} policy={m['policy_pass']}/{m['count']} "
                  f"failed_abstentions={m['failed_abstentions']}/{m['expected_abstentions']} {m['policy_outcomes']}")
        for row in method["cases"]:
            if not row["policy"]["passed"]:
                p = row["policy"]
                print(row["id"],p["classification"],p["outcome"],"expected:",p["expected_outcome"],
                      "|",row["query"],"|",p["answer"])
    print("\nIndex unchanged and revalidated:",report["pointer_unchanged"])
    print("Model/corpus/queries s:",report["model_load_s"],report["corpus_encode_s"],report["query_encode_s"])


if __name__ == "__main__":
    main()
