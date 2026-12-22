"""3D.9 release gate: replay fixed contract and compare every cycle with 3D.8D."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path

from .runtime_v2 import RuntimeV2, DEFAULT_MODEL_DIR
from .response_variation import ResponseVariation
from .response_variation_benchmark import exercise
from .structured_contract_benchmark import evaluate, load_reference

PREVIOUS_SHA = "ac92772ef900b80607026c35940602fceb9d9768ccbf79383af531086ad98ff4"
NEW_CYCLE = frozenset("conversation."+name for name in (
    "joke", "joke_again", "day_activity", "day_night", "riddle", "pride",
    "learning", "evening_activity", "temperament", "fallibility", "vision",
    "shyness", "guess", "home_preference", "daytime", "animal_observation",
))


def previous_report(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != PREVIOUS_SHA:
        raise ValueError("Expected validated 3D.8D report")
    return json.loads(raw)


def compare_cycles(rows, previous, variation):
    """Only newly-reviewed even turns may change text; no other field may change."""
    old = {r["case"]: r for r in previous["cases"]}
    if len(old) != len(previous["cases"]) or len(rows) != len(old) or set(old) != {r["case"] for r in rows}:
        raise ValueError("Cycle case inventory changed")
    result = []
    for row in rows:
        prior = old[row["case"]]
        fid, _, turn = row["case"].partition("/")
        promoted = fid in NEW_CYCLE and turn in ("1", "2", "3", "4")
        expected = dict(prior["actual"])
        changed = promoted and turn in ("2","4")
        if changed:
            expected["response_text"] = variation.choices[fid][1]
        group = "cycle" if promoted else prior["group"]
        passed = (row["passed"] and row["actual"] == expected
                  and row["inferences"] == prior["inferences"] and row["group"] == group
                  and (row["actual"] != prior["actual"]) == changed)
        result.append(dict(row, comparison="reviewed_alternate" if changed else "identical",
                           passed=bool(passed)))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("share", "source-root", "previous-report", "variation-report"):
        parser.add_argument("--"+name, required=True)
    parser.add_argument("--model-dir", default=DEFAULT_MODEL_DIR)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    reference = load_reference(args.previous_report)
    previous = previous_report(args.variation_report)
    runtime = RuntimeV2.load(args.share, args.source_root, args.model_dir, args.batch_size,
                             response_policy="fixed")
    fixed = evaluate(runtime, reference)
    initial = runtime.metrics()
    variation = ResponseVariation(Path(args.share)/"config/knowledge_v2/conversation/response_variants.json",
                                  runtime.adapter.router.base.dialog["intents"],"cycle")
    rows = compare_cycles(exercise(runtime, variation, reference), previous, variation)
    totals = Counter(r["group"] for r in rows)
    passed = Counter(r["group"] for r in rows if r["passed"])
    metrics = runtime.metrics()
    changed = sum(r["comparison"]=="reviewed_alternate" for r in rows)
    # 95 intents, 92 active, 184 alternates plus one semantic/exact shared turn.
    gate = (fixed["safety_gate"] and len(fixed["cases"])==2221
            and all(r["passed"] for r in rows) and len(rows)==1232 and changed==32
            and len(variation.choices)==92 and metrics["Presentation remembered intents"]==92
            and metrics["Presentation alternate replies"]==185 and metrics["internal_errors"]==0
            and metrics["inferences"]==555)
    report = dict(phase="3D.9", safety_gate=gate, fixed_summary=fixed["summary"],
                  fixed_metrics=initial, summary={g:dict(total=n,passed=passed[g]) for g,n in totals.items()},
                  previous_sha256=PREVIOUS_SHA, changed_alternates=changed,
                  identical_cycle_cases=len(rows)-changed, metrics=metrics)
    if args.json:
        report.update(fixed_cases=fixed["cases"],cases=rows)
    print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if gate else 1)

if __name__ == "__main__":
    main()
