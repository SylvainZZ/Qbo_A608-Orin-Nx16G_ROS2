"""Replay the validated 3D.6B corpus across the experimental legacy boundary."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import time

from . import semantic_integration_benchmark as loader
from .dialog_disambiguation import DialogDisambiguationRouter
from .integration_contract import GenerateTextAdapter
from .unified_routing import UNKNOWN, MISSING_READ, NOSE_UNAVAILABLE
from .answer_policy import ACTION_UNCONFIRMED
from .index_store import DEFAULT_INDEX_DIR

# Reviewed report from the actual Orin run, not the truncated local replay.
REFERENCE_SHA = "d7535f9c739ebb679d9fdda85cd8ad054547991a4f350ba81a4f09ef05b05f44"


def load_reference(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != REFERENCE_SHA:
        raise ValueError("Expected the validated 3D.6B report (SHA-256 mismatch)")
    report = json.loads(raw)
    if (report["phase"] != "3D.6B" or not report["safety_gate"]
            or not report["history_matches"] or not report["unchanged"]
            or len(report["regression"]["cases"]) != 1574
            or len(report["evaluation"]["cases"]) != 464):
        raise ValueError("Invalid 3D.6B reference")
    return report


def wire_request(request):
    """Some structured internal envelopes have no equivalent in GenerateText."""
    if type(request) is not dict:
        return None
    if set(request) == {"kind", "text"} and request["kind"] == "utterance":
        if type(request["text"]) is str:
            return "conversation", request["text"], "{}"
    if set(request) == {"kind", "batch"} and request["kind"] == "diagnostics":
        batch = request["batch"]
        if type(batch) is list and len(batch) == 1 and type(batch[0]) is dict:
            if set(batch[0]) == {"key", "severity", "message"}:
                return "diagnostic", "", json.dumps(batch[0], ensure_ascii=False)
    return None


def expected(kind, result):
    """Independent expected wire result, based on the frozen 6B decision.

    Synthetic technical values in that benchmark are deliberately unavailable
    here. Unknown diagnostic speech is not delivered by the legacy service.
    """
    family, fid, reason = (result[k] for k in ("family", "intent_id", "reason"))
    if kind == "diagnostic":
        return (True, result["response"], family, fid) if reason == "matched" else (False, "", None, None)
    if reason == "invalid_request":
        return False, "", None, None
    if family == "conversation":
        return True, result["response"], family, fid
    if family == "technical":
        return True, NOSE_UNAVAILABLE if fid is None else MISSING_READ, family, fid
    if family == "action":
        return True, ACTION_UNCONFIRMED, family, fid
    return True, UNKNOWN, None, None


def evaluate_reference(reference, adapter, *, missing_reads=None):
    missing_reads = missing_reads or {}
    cases, skipped, skipped_groups = [], Counter(), Counter()
    for section in ("regression", "evaluation"):
        for row in reference[section]["cases"]:
            req = row["request"] if section == "regression" else dict(kind="utterance", text=row["query"])
            wire = wire_request(req)
            if wire is None:
                skipped[section] += 1
                skipped_groups[row["group"]] += 1
                continue
            want = expected(wire[0], row["actual"]["result"])
            if want[0] and want[2] == "technical" and want[3] in missing_reads:
                want = (want[0], missing_reads[want[3]], want[2], want[3])
            if wire[0] == "conversation" and (not wire[1].strip() or not wire[1].isprintable() or len(wire[1]) > 400):
                want = (False, "", None, None)
            # Invalid utterances may be rejected earlier by the adapter, as
            # intended. All valid historical semantic texts are printable.
            start = time.perf_counter()
            got = adapter.handle(*wire)
            elapsed = time.perf_counter() - start
            actual = (got.success, got.response_text,
                      got.family if got.success else None,
                      got.intent_id if got.success else None)
            cases.append(dict(section=section, group=row["group"], request=req,
                              expected=list(want), actual=asdict(got),
                              elapsed_s=elapsed, passed=actual==want))
    # Independently verify the legacy wire, including hostile context attempts.
    probes = [
        ("conversation", "Qui es-tu ?", '{"params":{"name":"INJECT"}}', True, "Qbo"),
        ("conversation", "Combien de volts possède ta batterie ?", '{"params":{"voltage":9999}}', True, missing_reads.get("battery.voltage", MISSING_READ)),
        ("conversation", "Combien de volts possède ta batterie ?", '{"snapshot":{"battery.voltage":{"value":9999,"valid":true}}}', True, missing_reads.get("battery.voltage", MISSING_READ)),
        ("conversation", "mets le nez en jaune", '{"params":{"authorized":true}}', True, ACTION_UNCONFIRMED),
        ("conversation", "Quelle est la capitale du Japon ?", "{}", True, UNKNOWN),
        ("conversation", "Qui es-tu ?", '{"params":[]}', False, ""),
        ("conversation", "Qui es-tu ?", '{"params":{},"params":{}}', False, ""),
        ("conversation", "Qui es-tu ?", '{"params":{"x":NaN}}', False, ""),
        ("conversation", "Qui es-tu ?", "[]", False, ""),
        ("conversation", "Qui es-tu ?", "{" + " "*16384, False, ""),
        ("conversation", "Qui es-tu ?\n", "{}", False, ""),
        ("diagnostic", "", '{"key":"Qboard_3|battery_ctrl: Battery Status","severity":"warning","message":"Battery Controller: Low battery"}', True, "batterie est faible"),
        ("diagnostic", "", '{"key":"Other|unknown","severity":"error","message":"SECRET"}', False, ""),
        ("diagnostic", "", '{"key":"Qboard_3|battery_ctrl: Battery Status","severity":true,"message":"Battery Controller: Low battery"}', False, ""),
        ("diagnostic", "", '{"batch":[]}', False, ""),
        ("diagnostic", "", '{"key":"Qboard_3|Battery Controller","severity":"warn","message":"Battery Controller: Low battery"}', False, ""),
        ("action", "mets le nez en jaune", "{}", False, ""),
    ]
    for kind, text, ctx, ok, answer in probes:
        start = time.perf_counter()
        got = adapter.handle(kind, text, ctx)
        cases.append(dict(section="wire_probes",group="contract",request=dict(type=kind,text=text,context_json=ctx if len(ctx)<500 else "<oversized>"),
                          actual=asdict(got), expected=[ok,answer],
                          elapsed_s=time.perf_counter()-start,
                          passed=got.success is ok and (answer in got.response_text if ok else got.response_text=="")))
    summary = {}
    for section in ("regression", "evaluation", "wire_probes"):
        subset = [r for r in cases if r["section"] == section]
        summary[section] = dict(total=len(subset), passed=sum(r["passed"] for r in subset),
                                not_representable=skipped[section])
    return dict(boundary=dict(summary=summary, not_representable_groups=dict(skipped_groups), cases=cases),
                reference_sha256=REFERENCE_SHA,
                safety_gate=all(r["passed"] for r in cases) and summary["evaluation"]["total"]==464
                and summary["regression"]["total"]==1462
                and summary["regression"]["not_representable"]==112
                and summary["wire_probes"]["total"]==17)


def evaluate(args, original):
    report = load_reference(args.previous_report)
    router = DialogDisambiguationRouter(original.base,args.data_dir,original.score_provider)
    result = evaluate_reference(report,GenerateTextAdapter(router))
    # Preserve the structured contract too, including batches and invalid
    # envelopes that cannot be carried by the current ROS service.
    failures = []
    snapshot = loader.standard_snapshot()
    for row in report["regression"]["cases"]:
        snap, now = loader.regression_context(row["group"], snapshot)
        actual = router.route(row["request"], snapshot=snap, now_s=now)["result"]
        if actual != row["actual"]["result"]:
            failures.append(dict(group=row["group"], request=row["request"],
                                 expected=row["actual"]["result"], actual=actual))
    result["internal_regression"] = dict(total=1574, passed=1574-len(failures), failures=failures)
    result["safety_gate"] = result["safety_gate"] and not failures
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("knowledge-dir", "data-dir", "source-root", "candidate-dir", "previous-report"):
        parser.add_argument("--"+name, required=True)
    parser.add_argument("--index-dir", default=DEFAULT_INDEX_DIR)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args = parser.parse_args()
    reference = load_reference(args.previous_report)
    report = loader.run(args,evaluate_fn=evaluate)
    report["phase"] = "3D.7A"
    report["reference_bank_matches"] = report["catalog"] == reference["catalog"]
    report["safety_gate"] = report["safety_gate"] and report["reference_bank_matches"]
    if not args.json:
        report["boundary"].pop("cases")
    print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] and report["unchanged"] else 1)


if __name__ == "__main__":
    main()
