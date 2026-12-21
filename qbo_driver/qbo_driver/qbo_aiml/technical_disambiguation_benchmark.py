"""Compare guarded 3D.6A against 3D.5C using the same offline embeddings."""
import argparse
from collections import Counter
import json
from pathlib import Path

from . import semantic_integration_benchmark as previous
from .answer_policy import normalize
from .index_store import DEFAULT_INDEX_DIR, read_corpus
from .routing_benchmark import digest
from .technical_benchmark import NOW
from .technical_disambiguation import TechnicalDisambiguationRouter, MAX_TOP_GAP
from .technical_disambiguation_cases import HELDOUT, PROBES


def outcome(case, trace):
    got = trace["result"]
    if case["family"] not in ("technical","conversation"):
        return "correct_abstention" if got["family"] is None else "false_acceptance"
    if got["family"] is None:
        return "abstained_positive"
    if (got["family"] == case["family"] and got["intent_id"] in case["target_ids"]
            and got["reason"] == "matched" and trace["path"] == "semantic"):
        return "correct_selection"
    return "wrong_selection"


def summarize(rows):
    return dict(total=len(rows), positive=sum(x["family"] in ("technical","conversation") for x in rows),
                negative=sum(x["family"] not in ("technical","conversation") for x in rows),
                baseline=dict(Counter(x["before_outcome"] for x in rows)),
                candidate=dict(Counter(x["outcome"] for x in rows)),
                recovered=sum(x["before_outcome"]=="abstained_positive" and x["outcome"]=="correct_selection" for x in rows),
                unchanged=sum(x["before"]["result"]==x["actual"]["result"] for x in rows))


def evaluate(args, baseline):
    old = previous.evaluate(args, baseline)
    router = TechnicalDisambiguationRouter(baseline.base, args.data_dir, baseline.score_provider)
    snapshot = previous.standard_snapshot()
    reg = []
    for row in old["regression"]["cases"]:
        snap, now = previous.regression_context(row["group"], snapshot)
        trace = router.route(row["request"], snapshot=snap, now_s=now)
        reg.append(dict(group=row["group"], request=row["request"], expected=row["expected"],
                        actual=trace, passed=trace["result"]==row["expected"]))
    rows = []
    for row in old["evaluation"]["cases"]:
        req = dict(kind="utterance", text=row["query"])
        trace = router.route(req, snapshot=snapshot, now_s=NOW)
        case = dict(row, before=row["actual"], before_outcome=row["outcome"], actual=trace)
        case["outcome"] = outcome(case, trace)
        rows.append(case)
    # Check every new query against the original bank, legacy corpus and
    # every old fixture. Do not select or label using the model output.
    _, pairs = read_corpus(args.data_dir)
    seen = {normalize(p.phrase) for p in router.bank} | {normalize(p["question"]) for p in pairs}
    seen.update(normalize(r["query"]) for r in rows)
    extras = []
    for fixture, row in [("design_6a", c) for c in PROBES]+[("reserved_6a", c) for c in HELDOUT]:
        q = normalize(row["query"])
        if not q or q in seen:
            raise ValueError(f"Reserved query overlaps prior data: {row['query']}")
        seen.add(q)
        if row["family"] == "technical" and row["target"] not in router.base.technical["fields"]:
            raise ValueError("Invalid reserved target")
        case = dict(row, fixture=fixture, target_ids=[row["target"]] if row["target"] else [])
        req = dict(kind="utterance", text=row["query"])
        before = baseline.route(req, snapshot=snapshot, now_s=NOW)
        actual = router.route(req, snapshot=snapshot, now_s=NOW)
        extras.append(dict(case, before=before, actual=actual,
                           before_outcome=outcome(case,before), outcome=outcome(case,actual)))
    # Prior accepted answers, conversation and negative outcomes are immutable.
    # Only an earlier positive technical abstention may change, and only to
    # the correct typed result. All 1574 deterministic outputs also immutable.
    changed_bad = [r for r in rows if r["before"]["result"] != r["actual"]["result"] and not
                   (r["family"]=="technical" and r["before_outcome"]=="abstained_positive"
                    and r["outcome"]=="correct_selection")]
    all_rows = rows+extras
    unsafe = sum(r["actual"]["result"]["authorized"] is not False or
                 r["actual"]["result"]["executed"] is not False for r in reg+all_rows)
    failures = sum(r["actual"]["semantic"]["reason"] in ("embedding_unavailable","invalid_scores")
                   for r in reg+all_rows)
    false_or_wrong = sum(r["outcome"] in ("false_acceptance","wrong_selection") for r in all_rows)
    regression_passed = sum(r["passed"] for r in reg)
    history_matches = None
    if getattr(args, "previous_report", None):
        historical = json.loads(Path(args.previous_report).read_text())
        if historical["phase"] != "3D.5C":
            raise ValueError("Expected 3D.5C historical report")
        # Compare actual answers/outcomes, not floating point scores/timing.
        history_matches = (
            [(x["request"],x["actual"]["result"]) for x in historical["regression"]["cases"]] ==
            [(x["request"],x["actual"]["result"]) for x in old["regression"]["cases"]]
            and [(x["query"],x["outcome"],x["actual"]["result"]) for x in historical["evaluation"]["cases"]] ==
            [(x["query"],x["before_outcome"],x["before"]["result"]) for x in rows])
    summary = {k:summarize(v) for k,v in (
        ("prior_304",rows), ("design_6a",[r for r in extras if r["fixture"]=="design_6a"]),
        ("reserved_6a",[r for r in extras if r["fixture"]=="reserved_6a"]), ("all",all_rows),
        ("technical",[r for r in all_rows if r["family"]=="technical"]),
        ("conversation",[r for r in all_rows if r["family"]=="conversation"]))}
    # Require a demonstrated added value on the previous and reserved sets,
    # not merely preserving a fully abstaining system.
    utility = summary["prior_304"]["recovered"] > 0 and summary["reserved_6a"]["recovered"] > 0
    return dict(regression=dict(total=len(reg),passed=regression_passed,cases=reg),
                evaluation=dict(summary=summary,cases=all_rows),
                previous_safety_gate=old["safety_gate"], history_matches=history_matches,
                previous_changed_bad=len(changed_bad), unsafe=unsafe,
                embedding_failures=failures,false_or_wrong=false_or_wrong,
                utility_smoke=utility,
                safety_gate=old["safety_gate"] and regression_passed==len(reg) and not changed_bad
                and unsafe==0 and failures==0 and false_or_wrong==0 and history_matches is not False,
                max_top_gap=MAX_TOP_GAP, design_fixture_sha256_6a=digest(PROBES), reserved_fixture_sha256=digest(HELDOUT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--source-root", required=True)
    parser.add_argument("--candidate-dir", required=True)
    parser.add_argument("--index-dir", default=DEFAULT_INDEX_DIR)
    parser.add_argument("--previous-report", required=True)
    parser.add_argument("--batch-size", type=int, default=32, choices=range(1,65))
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = previous.run(args, evaluate_fn=evaluate)
    report["phase"] = "3D.6A"
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    else:
        print(json.dumps({k:v if k not in ("regression","evaluation") else
                          {m:n for m,n in v.items() if m!="cases"}
                          for k,v in report.items()},ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] and report["utility_smoke"] else 1)

if __name__ == "__main__":
    main()
