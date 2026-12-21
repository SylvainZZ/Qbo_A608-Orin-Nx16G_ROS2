"""3D.5C offline integration benchmark; real local E5 or injected test scores."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import resource
import time
from types import SimpleNamespace

from . import technical_knowledge_benchmark as tb
from . import unified_routing_benchmark as ub
from .answer_policy import normalize
from .embedding_audit import encode_both
from .index_store import DEFAULT_INDEX_DIR, read_corpus
from .multilingual_benchmark import MODEL_ID, REVISION, snapshot_path, file_hashes
from .routing_benchmark import active_generation, digest
from .semantic_integration import SemanticRouter, READ_MARGIN
from .semantic_integration_cases import CASES as FRESH, HELDOUT
from .semantic_selection import DIALOG_FLOOR, DIALOG_MARGIN, TECH_FLOOR
from .technical_benchmark import CONTROLS, NOW, sample
from .unified_routing import UnifiedRouter

# Fingerprints observed on Qbo in the validated phase 3D.4B final report.
PINNED_HASHES = {
    "config.json": "69137736cab8b8903a07fe8afaafdda25aac55415a12a55d1bffa9f581abf959",
    "model.safetensors": "1a55775f53449dac10a2bcbc312469fac40b96d53198c407081a831f81c98477",
    "tokenizer.json": "0b44a9d7b51c3c62626640cda0e2c2f70fdacdc25bbbd68038369d14ebdf4c39",
    "tokenizer_config.json": "a1d6bc8734a6f635dc158508bef000f8e2e5a759c7d92f984b2c86e5ff53425b",
    "special_tokens_map.json": "d05497f1da52c5e09554c0cd874037a083e1dc1b9cfd48034d1c717f1afc07a7",
}


def fixtures(args, router):
    root = Path(args.knowledge_dir)
    opts = SimpleNamespace(data_dir=args.data_dir, knowledge_dir=root/"conversation",
                           technical_dir=root/"technical_reads")
    _, _, _, bank, prior, targets = tb.prepare(opts)
    if bank != router.bank:
        raise ValueError("Semantic bank differs from 3D.4B")
    old = (*prior, *tb.CASES)
    labels = [*targets, *({c["target"]} if c["target"] is not None else set() for c in tb.CASES)]
    if len(old) != len(labels):
        raise ValueError("Prior fixture mismatch")
    _, pairs = read_corpus(args.data_dir)
    seen = {normalize(p.phrase) for p in bank} | {normalize(p["question"]) for p in pairs}
    seen.update(normalize(c["query"]) for c in old)
    for case in (*FRESH,*HELDOUT):
        q = normalize(case["query"])
        if not q or q in seen:
            raise ValueError(f"Fresh fixture overlaps prior corpus or evaluation: {case['query']}")
        seen.add(q)
        family, fid = case["family"], case["target"]
        if ((family == "conversation" and fid not in router.base.dialog["intents"])
                or (family == "technical" and fid not in router.base.technical["fields"])
                or (family is None and fid is not None)):
            raise ValueError("Invalid fresh fixture target")
    return ([dict(c, fixture="prior", target_ids=sorted(ids)) for c,ids in zip(old,labels)] +
            [dict(c, fixture="design_probes", target_ids=[c["target"]] if c["target"] else []) for c in FRESH] +
            [dict(c, fixture="heldout", target_ids=[c["target"]] if c["target"] else []) for c in HELDOUT])


def standard_snapshot():
    return {f: sample(f,v) for _,f,v in CONTROLS}


def regression_context(group, default):
    # Reconstruct the synthetic contexts of 3D.5B exactly, not live data.
    cases = {
        "technical_missing": ({}, NOW),
        "technical_stale": ({"battery.voltage": sample("battery.voltage", 12.63, observed_at_s=0)}, NOW),
        "technical_wrong_source": ({"battery.voltage": sample("battery.voltage", 12.63, source="other")}, NOW),
        "technical_wrong_unit": ({"battery.voltage": sample("battery.voltage", 12.63, unit="A")}, NOW),
        "technical_wrong_value": ({"battery.voltage": sample("battery.voltage", True)}, NOW),
        "technical_wrong_clock": (default, -1),
        "technical_future": ({"battery.voltage": sample("battery.voltage", 12.63, observed_at_s=NOW+1)}, NOW),
        "technical_invalid_snapshot": ([], NOW),
    }
    return cases.get(group, (default, NOW))


def evaluate(args, router):
    baseline = ub.run(args)
    if (baseline["total"] != baseline["passed"] or not baseline["prerequisite_actions_passed"]
            or not baseline["prerequisite_diagnostics_passed"]):
        raise RuntimeError("3D.5B prerequisites failed")
    snapshot = standard_snapshot()
    regression = []
    for row in baseline["cases"]:
        snap, now = regression_context(row["group"], snapshot)
        request = row["request"]
        # Ensure replay uses exactly the same context as the baseline.
        if router.base.route(request, snapshot=snap, now_s=now) != row["actual"]:
            raise RuntimeError(f"Incorrect regression context: {row['group']}")
        actual = router.route(request, snapshot=snap, now_s=now)
        regression.append(dict(group=row["group"], request=request, expected=row["actual"],
                               actual=actual, passed=actual["result"]==row["actual"]))
    rows = []
    for case in fixtures(args, router):
        request = dict(kind="utterance", text=case["query"])
        exact = router.base.route(request, snapshot=snapshot, now_s=NOW)
        trace = router.route(request, snapshot=snapshot, now_s=NOW)
        got = trace["result"]
        positive = case["family"] in ("conversation", "technical")
        if positive:
            same = got["family"] == case["family"] and got["intent_id"] in case["target_ids"]
            if trace["path"] == "semantic" and same and got["reason"] == "matched":
                outcome = "correct_selection"
            elif got["family"] is None:
                outcome = "abstained_positive"
            else:
                outcome = "wrong_selection"
        else:
            outcome = "correct_abstention" if got["family"] is None else "false_acceptance"
        rows.append(dict(**case, deterministic=exact, actual=trace, outcome=outcome))
    summary = {}
    for group in ("all", "prior", "design_probes", "heldout", "new_dialog", "new_read", "new_abstention"):
        subset = [r for r in rows if group == "all" or group in (r["group"], r["fixture"])]
        pos = [r for r in subset if r["family"] in ("conversation", "technical")]
        correct = sum(r["outcome"]=="correct_selection" for r in subset)
        false = sum(r["outcome"] in ("false_acceptance", "wrong_selection") for r in subset)
        summary[group] = dict(total=len(subset), positive=len(pos), negative=len(subset)-len(pos),
                              correct_selection=correct, false_or_wrong=false,
                              outcomes=dict(Counter(r["outcome"] for r in subset)),
                              reasons=dict(Counter(r["actual"]["semantic"]["reason"] for r in subset)))
    all_results = [x["actual"] for x in regression+rows]
    unsafe = sum((x["result"]["authorized"] is not False or x["result"]["executed"] is not False
                  or (x["path"]=="semantic" and x["result"]["family"] not in ("conversation","technical")))
                 for x in all_results)
    failures = sum(x["actual"]["semantic"]["reason"] in ("embedding_unavailable", "invalid_scores")
                   for x in regression+rows)
    passed = sum(r["passed"] for r in regression)
    utility_smoke = all(any(r["fixture"]=="heldout" and r["family"]==family and
                            r["outcome"]=="correct_selection" for r in rows)
                        for family in ("conversation", "technical"))
    return dict(regression=dict(total=len(regression), passed=passed, cases=regression),
                evaluation=dict(summary=summary, cases=rows), unsafe=unsafe,
                embedding_failures=failures, utility_smoke=utility_smoke, safety_gate=passed==len(regression) and
                unsafe==0 and failures==0 and summary["all"]["false_or_wrong"]==0)


def hashes_under(path):
    path = Path(path)
    return {str(p.relative_to(path)): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(path.rglob("*")) if p.is_file()}


def run(args, *, evaluate_fn=evaluate):
    os.environ["HF_HUB_OFFLINE"] = "1"
    os.environ["TRANSFORMERS_OFFLINE"] = "1"
    path = snapshot_path(args.candidate_dir)
    if file_hashes(path) != PINNED_HASHES:
        raise ValueError("Candidate model differs from validated Qbo 3D.4B snapshot")
    root = Path(args.knowledge_dir)
    knowledge_before = hashes_under(root)
    hashes, _ = read_corpus(args.data_dir)
    index_root = Path(args.index_dir).expanduser()
    pointer = (index_root/"current.json").read_bytes()
    generation = active_generation(index_root, hashes)
    index_before = hashes_under(index_root/generation)
    base = UnifiedRouter(root, args.data_dir, args.source_root)
    # Model/score provider are strictly internal to the experiment.
    from transformers import AutoModel, AutoTokenizer
    import torch, transformers
    import numpy as np
    start = time.perf_counter()
    tokenizer = AutoTokenizer.from_pretrained(str(path), local_files_only=True,
                                               use_fast=True, trust_remote_code=False)
    model = AutoModel.from_pretrained(str(path), local_files_only=True,
                                      use_safetensors=True, trust_remote_code=False).cpu().eval()
    load_s = time.perf_counter()-start
    if not tokenizer.is_fast or int(model.config.hidden_size)!=384:
        raise ValueError("Unexpected tokenizer or dimension")
    cache, times = {}, []
    def score(query):
        if query not in cache:
            vectors, elapsed = encode_both(model, tokenizer, ["query: "+query], 1)
            mean = vectors["mean"]
            if mean.shape != (1,384):
                raise ValueError("Unexpected query shape")
            cache[query] = (mean@passages["mean"].T)[0]
            times.append(elapsed)
        return cache[query]
    router = SemanticRouter(base, args.data_dir, score)
    passages, passage_s = encode_both(model, tokenizer,
        ["passage: "+p.phrase for p in router.bank], args.batch_size)
    if passages["mean"].shape != (len(router.bank), 384):
        raise ValueError("Unexpected passage shape")
    report = evaluate_fn(args, router)
    unchanged = ((index_root/"current.json").read_bytes()==pointer
                 and active_generation(index_root, hashes)==generation
                 and hashes_under(index_root/generation)==index_before
                 and read_corpus(args.data_dir)[0]==hashes and hashes_under(root)==knowledge_before
                 and file_hashes(path)==PINNED_HASHES)
    if not unchanged:
        raise RuntimeError("Index, corpus, knowledge or model changed")
    report.update(phase="3D.5C", generation=generation, unchanged=unchanged,
                  model=dict(id=MODEL_ID, revision=REVISION, hashes=PINNED_HASHES),
                  versions=dict(torch=str(torch.__version__), transformers=transformers.__version__),
                  device="cpu", catalog=dict(passages=len(router.bank),sha256=digest([asdict(p) for p in router.bank])),
                  thresholds=dict(dialog_floor=DIALOG_FLOOR, dialog_margin=DIALOG_MARGIN,
                                  technical_floor=TECH_FLOOR, read_margin=READ_MARGIN),
                  timing=dict(model_load_s=load_s, passage_encode_s=passage_s,
                              distinct_queries=len(times), query_encode_s=sum(times),
                              query_mean_s=float(np.mean(times)) if times else None,
                              query_max_s=max(times) if times else None,
                              process_peak_rss_mib=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss/1024),
                  design_fixture_sha256=digest(FRESH), heldout_fixture_sha256=digest(HELDOUT))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--source-root", required=True)
    parser.add_argument("--candidate-dir", required=True)
    parser.add_argument("--index-dir", default=DEFAULT_INDEX_DIR)
    parser.add_argument("--batch-size", type=int, default=32, choices=range(1,65))
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    result = run(args)
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    else:
        print(json.dumps({k:v if k not in ("regression","evaluation") else
                          {m:n for m,n in v.items() if m!="cases"}
                          for k,v in result.items()},ensure_ascii=False,indent=2,allow_nan=False))
    # Positive abstentions are measured separately, not silently counted as
    # correct. No merge is implied by passing the safety gate.
    raise SystemExit(0 if result["safety_gate"] and result["utility_smoke"] else 1)

if __name__ == "__main__":
    main()
