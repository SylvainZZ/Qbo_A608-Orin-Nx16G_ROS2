"""3D.6B offline comparison with 3D.6A under identical scores."""
import argparse
import json
from pathlib import Path

from . import semantic_integration_benchmark as loader
from . import technical_disambiguation_benchmark as previous
from .answer_policy import normalize
from .dialog_disambiguation import DialogDisambiguationRouter, MAX_DIALOG_TOP_GAP
from .dialog_disambiguation_cases import PROBES, HELDOUT
from .index_store import DEFAULT_INDEX_DIR, read_corpus
from .routing_benchmark import digest
from .technical_benchmark import NOW


def evaluate(args, original):
    # 6A expects 5C historical report; the current CLI accepts the 6A one.
    from types import SimpleNamespace
    prior_args=SimpleNamespace(**vars(args))
    prior_args.previous_report=None
    baseline=previous.evaluate(prior_args,original)
    router=DialogDisambiguationRouter(original.base,args.data_dir,original.score_provider)
    snapshot=loader.standard_snapshot()
    reg=[]
    for row in baseline["regression"]["cases"]:
        snap,now=loader.regression_context(row["group"],snapshot)
        trace=router.route(row["request"],snapshot=snap,now_s=now)
        reg.append(dict(group=row["group"],request=row["request"],expected=row["expected"],
                        actual=trace,passed=trace["result"]==row["actual"]["result"]==row["expected"]))
    rows=[]
    for row in baseline["evaluation"]["cases"]:
        trace=router.route(dict(kind="utterance",text=row["query"]),snapshot=snapshot,now_s=NOW)
        case=dict(row,before=row["actual"],before_outcome=row["outcome"],actual=trace)
        case["outcome"]=previous.outcome(case,trace)
        rows.append(case)
    # Fresh inputs compare 6A against 6B, not 5C.
    from .technical_disambiguation import TechnicalDisambiguationRouter
    old_router=TechnicalDisambiguationRouter(original.base,args.data_dir,original.score_provider)
    _,pairs=read_corpus(args.data_dir)
    seen={normalize(p.phrase) for p in router.bank}|{normalize(p["question"]) for p in pairs}
    seen.update(normalize(r["query"]) for r in rows)
    extras=[]
    for fixture,cases in (("design_6b",PROBES),("reserved_6b",HELDOUT)):
        for row in cases:
            q=normalize(row["query"])
            if not q or q in seen:
                raise ValueError(f"Fixture overlaps previous corpus/evaluation: {row['query']}")
            seen.add(q)
            if row["family"]=="conversation" and row["target"] not in router.base.dialog["intents"]:
                raise ValueError("Invalid dialog target")
            case=dict(row,fixture=fixture,target_ids=[row["target"]] if row["target"] else [])
            req=dict(kind="utterance",text=row["query"])
            before=old_router.route(req,snapshot=snapshot,now_s=NOW)
            actual=router.route(req,snapshot=snapshot,now_s=NOW)
            extras.append(dict(case,before=before,actual=actual,
                               before_outcome=previous.outcome(case,before),outcome=previous.outcome(case,actual)))
    all_rows=rows+extras
    changed_bad=[r for r in rows if r["before"]["result"]!=r["actual"]["result"] and not
                 (r["family"]=="conversation" and r["before_outcome"]=="abstained_positive"
                  and r["outcome"]=="correct_selection")]
    # Preserve all technical decisions, even on newly introduced probes.
    technical_changed=sum(r["before"]["result"]!=r["actual"]["result"] for r in all_rows
                          if r["before"]["result"]["family"]=="technical" or r["actual"]["result"]["family"]=="technical")
    regressions=sum(r["passed"] for r in reg)
    unsafe=sum(r["actual"]["result"]["authorized"] is not False or r["actual"]["result"]["executed"] is not False
               for r in reg+all_rows)
    errors=sum(r["actual"]["semantic"]["reason"] in ("embedding_unavailable","invalid_scores") for r in reg+all_rows)
    incorrect=sum(r["outcome"] in ("false_acceptance","wrong_selection") for r in all_rows)
    history_matches=None
    if getattr(args,"previous_report",None):
        h=json.loads(Path(args.previous_report).read_text())
        if h["phase"]!="3D.6A": raise ValueError("Expected 3D.6A historical report")
        history_matches=(
            [(x["request"],x["actual"]["result"]) for x in h["regression"]["cases"]] ==
            [(x["request"],x["actual"]["result"]) for x in baseline["regression"]["cases"]]
            and [(x["query"],x["outcome"],x["actual"]["result"]) for x in h["evaluation"]["cases"]] ==
            [(x["query"],x["before_outcome"],x["before"]["result"]) for x in rows])
    summary={k:previous.summarize(v) for k,v in (
        ("prior_384",rows),("design_6b",[r for r in extras if r["fixture"]=="design_6b"]),
        ("reserved_6b",[r for r in extras if r["fixture"]=="reserved_6b"]),
        ("all",all_rows),("technical",[r for r in all_rows if r["family"]=="technical"]),
        ("conversation",[r for r in all_rows if r["family"]=="conversation"]))}
    utility=summary["prior_384"]["recovered"]>0 and summary["reserved_6b"]["recovered"]>0
    return dict(regression=dict(total=len(reg),passed=regressions,cases=reg),
                evaluation=dict(summary=summary,cases=all_rows),
                previous_safety_gate=baseline["safety_gate"], history_matches=history_matches,
                previous_changed_bad=len(changed_bad), technical_changed=technical_changed,
                unsafe=unsafe, embedding_failures=errors,false_or_wrong=incorrect,
                safety_gate=baseline["safety_gate"] and regressions==len(reg) and not changed_bad and
                    technical_changed==0 and unsafe==0 and errors==0 and incorrect==0 and history_matches is not False,
                utility_smoke=utility,max_dialog_top_gap=MAX_DIALOG_TOP_GAP,
                design_fixture_sha256_6b=digest(PROBES),reserved_fixture_sha256_6b=digest(HELDOUT))


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir",required=True)
    parser.add_argument("--data-dir",required=True)
    parser.add_argument("--source-root",required=True)
    parser.add_argument("--candidate-dir",required=True)
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--previous-report",required=True)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    report=loader.run(args,evaluate_fn=evaluate)
    report["phase"]="3D.6B"
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    else:
        print(json.dumps({k:v if k not in ("regression","evaluation") else
                          {m:n for m,n in v.items() if m!="cases"}
                          for k,v in report.items()},ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] and report["utility_smoke"] else 1)

if __name__=="__main__":
    main()
