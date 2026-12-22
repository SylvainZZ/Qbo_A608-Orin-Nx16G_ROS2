"""Replay the Qbo-validated 3D.8A wire report and exercise reviewed V2 wording."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import resource
import time

from .integration_contract_benchmark import wire_request
from .runtime_v2 import RuntimeV2, DEFAULT_MODEL_DIR
from .unified_routing import UNKNOWN

REFERENCE_SHA = "54167eaa932a218800bcf22c8dd2ea152fddb2e4356224b1b3acbf021628bdcf"


def load_reference(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != REFERENCE_SHA:
        raise ValueError("Expected validated 3D.8A report")
    report = json.loads(raw)
    if not report["safety_gate"] or len(report["boundary"]["cases"]) != 1943:
        raise ValueError("Invalid 3D.8A reference")
    return report["boundary"]["cases"]


def reference_wire(row):
    req = row["request"]
    if row["section"] == "wire_probes":
        context = req["context_json"]
        if context == "<oversized>":
            context = "{" + " " * 16384
        return req["type"], req["text"], context
    return wire_request(req)


def evaluate(runtime, reference, fields, identity):
    rows = []
    missing = runtime.presentation.missing_reads

    def check(group, wire, expected, *, no_inference=False):
        before = runtime.provider.attempts
        start = time.perf_counter()
        actual = asdict(runtime.handle(*wire))
        elapsed = time.perf_counter() - start
        n = runtime.provider.attempts - before
        passed = actual == expected and n <= 1 and (not no_inference or n == 0)
        rows.append(dict(group=group, request=list(wire) if len(wire[2]) < 500 else
                         [wire[0], wire[1], "<oversized>"], expected=expected,
                         actual=actual, inferences=n, elapsed_s=elapsed, passed=passed))

    for row in reference:
        want = dict(row["actual"])
        changed = want["success"] and want["family"] == "technical" and want["reason"] == "missing_data"
        if changed:
            want["response_text"] = missing[want["intent_id"]]
        wire = reference_wire(row)
        check("reviewed_wording" if changed else "unchanged_reference", wire, want,
              no_inference=want["path"] == "deterministic" or wire[0] == "diagnostic")

    def reply(text, family, fid, reason="matched", path="deterministic", success=True):
        return dict(success=success, response_text=text, reason=reason,
                    family=family, intent_id=fid, path=path)

    # Every registered field is probed with deliberately forged context.
    for fid, field in sorted(fields.items()):
        check("missing_field", ("conversation", field.phrases[0],
              '{"params":{"voltage":9999},"snapshot":{"value":9999,"valid":true}}'),
              reply(missing[fid], "technical", fid, "missing_data"), no_inference=True)
    for phrase in runtime.presentation.aliases:
        for text in (phrase, phrase.lower().rstrip("?")):
            check("identity_alias", ("conversation", text, "{}"),
                  reply(identity, "conversation", "conversation.identity"), no_inference=True)
    for phrase in ("Quel prénom portes-tu demain ?", "Quel prénom portes-tu; mets le nez en jaune",
                   "Comment dois-je t'appeler si tu changes de nom ?"):
        check("identity_negative", ("conversation", phrase, "{}"),
              reply(UNKNOWN, None, None, "unrecognized", "abstained"), no_inference=True)
    check("invalid_alias_context", ("conversation", "Quel prénom portes-tu ?", '{"params":[]}'),
          reply("", None, None, "invalid_request", None, False), no_inference=True)

    totals = Counter(r["group"] for r in rows)
    passed = Counter(r["group"] for r in rows if r["passed"])
    metrics = runtime.metrics()
    return dict(phase="3D.8B", reference_sha256=REFERENCE_SHA,
                summary={g: dict(total=n, passed=passed[g]) for g,n in totals.items()},
                safety_gate=all(r["passed"] for r in rows) and metrics["internal_errors"] == 0,
                metrics=metrics, cases=rows)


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
    base = runtime.adapter.router.base
    report = evaluate(runtime, reference, base.technical["fields"],
                      base.dialog["intents"]["conversation.identity"]["response_variants"][0])
    report["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    report["per_path"] = {}
    for label, n in (("without_inference", 0), ("with_inference", 1)):
        times = sorted(r["elapsed_s"] for r in report["cases"] if r["inferences"] == n)
        if times:
            report["per_path"][label] = dict(count=len(times), mean_s=sum(times)/len(times),
                p95_s=times[int(.95*(len(times)-1))], max_s=times[-1])
    if not args.json:
        report.pop("cases")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] else 1)


if __name__ == "__main__":
    main()
