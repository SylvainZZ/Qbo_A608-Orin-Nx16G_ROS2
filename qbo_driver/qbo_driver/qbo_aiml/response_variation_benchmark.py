"""3D.8D: fixed historical replay plus reviewed cycle through both contracts."""
import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path
import time

from .runtime_v2 import RuntimeV2, DEFAULT_MODEL_DIR
from .response_variation import ResponseVariation
from .structured_contract import Utterance
from .structured_contract_benchmark import evaluate, load_reference, wire


def exercise(runtime, variation, reference=()):
    """Single-threaded benchmark only; swaps the policy in this offline runtime."""
    runtime.variation = variation
    rows = []
    intents = runtime.adapter.router.base.dialog["intents"]

    def check(group, name, call, expected, n):
        before = runtime.provider.attempts
        start = time.perf_counter()
        actual = call()
        count = runtime.provider.attempts - before
        rows.append(dict(group=group, case=name, actual=asdict(actual),
                         inferences=count, elapsed_s=time.perf_counter()-start,
                         passed=bool(actual == expected and count == n)))

    # Capture baseline without variation; only presentation may change.
    for fid, item in intents.items():
        q = item["question_variants"][0]
        canonical, alternate = item["response_variants"]
        runtime.variation = None
        base_wire = runtime.handle("conversation", q, "{}")
        base_typed = runtime.handle_structured(Utterance(q))
        runtime.variation = variation
        assert base_wire.intent_id == base_typed.intent_id == fid
        assert base_wire.response_text == base_typed.response_text == canonical
        expected_alt = alternate if fid in variation.choices else canonical
        group = "cycle" if fid in variation.choices else "fixed_excluded"
        for k, (call, expected) in enumerate((
            (lambda: runtime.handle("conversation", q, "{}"), base_wire),
            (lambda: runtime.handle_structured(Utterance(q)), replace(base_typed,response_text=expected_alt)),
            (lambda: runtime.handle("conversation", q, "{}"), base_wire),
            (lambda: runtime.handle_structured(Utterance(q)), replace(base_typed,response_text=expected_alt)),
        )):
            check(group, f"{fid}/{k+1}", call, expected, 0)

    # Every historical deterministic non-conversation result stays identical.
    for i, row in enumerate(reference):
        expected = row["actual"]
        if row["inferences"] == 0 and expected["family"] != "conversation":
            from .integration_contract import Reply
            check("guard_unchanged", str(i), lambda: runtime.handle(*wire(row)),
                  Reply(**expected), 0)

    # One real semantic conversation match, sharing the same memory with exact calls.
    for row in reference:
        a = row["actual"]
        fid = a["intent_id"]
        if a["family"] == "conversation" and a["path"] == "semantic" and fid in variation.choices:
            from .integration_contract import Reply
            # Four previous calls left the next variant at index zero.
            canonical, alternate = variation.choices[fid]
            check("semantic_cycle", fid+"/semantic", lambda: runtime.handle(*wire(row)), Reply(**a), 1)
            q = intents[fid]["question_variants"][0]
            check("semantic_cycle", fid+"/exact", lambda: runtime.handle("conversation", q, "{}"),
                  Reply(True,alternate,"matched","conversation",fid,"deterministic"), 0)
            break
    if reference and not any(r["group"] == "semantic_cycle" for r in rows):
        raise ValueError("No reviewed semantic conversation reference")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("share", "source-root", "previous-report"):
        parser.add_argument("--"+name, required=True)
    parser.add_argument("--model-dir", default=DEFAULT_MODEL_DIR)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    reference = load_reference(args.previous_report)
    runtime = RuntimeV2.load(args.share, args.source_root, args.model_dir, args.batch_size)
    fixed = evaluate(runtime, reference)
    initial_metrics = runtime.metrics()
    variation = ResponseVariation(Path(args.share)/"config/knowledge_v2/conversation/response_variants.json",
                                  runtime.adapter.router.base.dialog["intents"], "cycle")
    rows = exercise(runtime, variation, reference)
    totals = Counter(r["group"] for r in rows)
    passed = Counter(r["group"] for r in rows if r["passed"])
    metrics = runtime.metrics()
    report = dict(phase="3D.8D", fixed_safety_gate=fixed["safety_gate"],
                  fixed_summary=fixed["summary"], fixed_metrics=initial_metrics,
                  summary={g:dict(total=n,passed=passed[g]) for g,n in totals.items()},
                  reviewed_intents=95, reviewed_formulations=190,
                  cyclic_intents=len(variation.choices), fixed_intents=95-len(variation.choices),
                  metrics=metrics, safety_gate=fixed["safety_gate"] and all(r["passed"] for r in rows)
                  and metrics["internal_errors"]==0 and len(variation.memory.snapshot())==len(variation.choices))
    if args.json:
        report.update(fixed_cases=fixed["cases"], cases=rows)
    print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] else 1)

if __name__ == "__main__":
    main()
