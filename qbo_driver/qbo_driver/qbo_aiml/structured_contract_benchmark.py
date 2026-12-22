"""Replay validated 3D.8B and exercise structured V1 using SYNTHETIC observations."""
import argparse
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import time

from .diagnostic_knowledge import level_name
from .diagnostic_synthesis_benchmark import cases as diagnostic_cases, LOW, PAN_ERR, TILT_ERR, UNKNOWN
from .runtime_v2 import RuntimeV2, DEFAULT_MODEL_DIR
from .structured_contract import (Utterance, TelemetrySnapshot, TelemetrySample,
                                 DiagnosticBatch, DiagnosticObservation)
from .technical_benchmark import CONTROLS

REFERENCE_SHA = "3c4022eacc94999f823a0631bc2953e134757ae5e5aff68c04e3f36b97e08596"


def load_reference(path):
    raw = Path(path).read_bytes()
    if hashlib.sha256(raw).hexdigest() != REFERENCE_SHA:
        raise ValueError("Expected validated 3D.8B report")
    report = json.loads(raw)
    if not report["safety_gate"] or len(report["cases"]) != 1981:
        raise ValueError("Invalid 3D.8B reference")
    return report["cases"]


def wire(row):
    kind, text, context = row["request"]
    return kind, text, ("{" + " " * 16384 if context == "<oversized>" else context)


def make_sample(fields, fid, value, now):
    f = fields[fid]
    return TelemetrySample(fid, f.source, f.key, f.unit, value, now, frame=f.frame)


def observations(batch, now):
    return DiagnosticBatch(tuple(DiagnosticObservation(d["key"], level_name(d["severity"]),
                d["message"], now) for d in batch))


def evaluate(runtime, reference, *, historical=True):
    rows = []
    fields = runtime.adapter.router.base.technical["fields"]
    values = {fid: value for _, fid, value in CONTROLS}
    assert set(values) == set(fields)

    def check(group, name, call, predicate, expected_inferences):
        start = time.perf_counter()
        before = runtime.provider.attempts
        reply = call()
        count = runtime.provider.attempts-before
        passed = predicate(reply) and count == expected_inferences
        if hasattr(reply, "authorized"):
            passed &= reply.authorized is False and reply.executed is False and reply.version == 1
        rows.append(dict(group=group, case=name, actual=asdict(reply), inferences=count,
                         elapsed_s=time.perf_counter()-start, passed=bool(passed)))

    if historical:
        for i, row in enumerate(reference):
            check("legacy_unchanged", str(i), lambda: runtime.handle(*wire(row)),
                  lambda reply: asdict(reply) == row["actual"], row["inferences"])

    def read(q, fid, value, n):
        sample = make_sample(fields, fid, value, time.monotonic())
        spec = fields[fid]
        if fid == "battery.external_power":
            expected_text = "Mon alimentation externe est absente."
        elif spec.value_type == "number":
            display = format(value, "g").replace(".", ",")
            expected_text = f"{spec.label} est de {display} {spec.unit}."
        elif spec.value_type == "bool":
            expected_text = f"{spec.label} est " + ("activé." if value else "désactivé.")
        else:
            expected_text = f"{spec.label} est " + ("sur batterie." if fid == "battery.charge_mode" else "LiFePO4.")
        check("technical_exact" if n == 0 else "technical_semantic", q,
              lambda: runtime.handle_structured(Utterance(q), snapshot=TelemetrySnapshot((sample,))),
              lambda r: r.success and r.reason == "matched" and r.family == "technical"
                  and r.intent_id == fid and r.path == ("semantic" if n else "deterministic")
                  and r.telemetry == sample and r.diagnostics is None
                  and r.response_text == expected_text, n)
    for q, fid, value in CONTROLS:
        read(q, fid, value, 0)
    if historical:
        for row in reference:
            a = row["actual"]
            if a["path"] == "semantic" and a["family"] == "technical" and a["reason"] == "missing_data":
                read(row["request"][1], a["intent_id"], values[a["intent_id"]], 1)

    for row in diagnostic_cases():
        if row["reason"] not in ("matched", "partial", "unrecognized", "conflicting_status"):
            continue
        batch = observations(row["batch"], time.monotonic())
        def expected(r):
            if r.reason != row["reason"]:
                return False
            if row["reason"] == "conflicting_status":
                return not r.success and not r.response_text and r.diagnostics is None
            if not r.success or r.family != "diagnostic" or not r.diagnostics:
                return False
            d = r.diagnostics
            events = [dict(intent_id=e.intent_id, possible_levels=list(e.possible_levels),
                           value=e.value, unit=e.unit, status_indices=list(e.status_indices)) for e in d.events]
            c = row["checks"]
            return (events == row["expected"] and d.received_count == len(batch.observations)
                and sorted(i for s in d.statuses for i in s.indices) == list(range(len(batch.observations)))
                and all(s.observed_at_s == tuple(batch.observations[i].observed_at_s for i in s.indices)
                        for s in d.statuses)
                and r.response_text == " ".join(s.text for s in d.speech_segments)
                and "SECRET" not in r.response_text
                and all(x in r.response_text for x in c.get("contains", ()))
                and all(x not in r.response_text for x in c.get("absent", ()))
                and all(r.response_text.count(x) == 1 for x in c.get("once", ()))
                and all(getattr(d, key) == c[k] for k,key in
                        (("duplicates","duplicates"),("unknown","unknown_count"),("merged","merged_events"),("uncertain","uncertain")) if k in c)
                and ("counts" not in c or dict(d.severity_counts) == c["counts"])
                and ("speech_groups" not in c or
                     [list(s.event_indices) for s in d.speech_segments if s.kind=="event"] == c["speech_groups"]))
        check("diagnostic_batches", row["case"], lambda: runtime.handle_structured(batch), expected, 0)

    q = Utterance("Quelle est la tension actuelle de ta batterie ?")
    s = make_sample(fields, "battery.voltage", 12.63, time.monotonic())
    for name, context, reason in (
        ("missing", TelemetrySnapshot(), "missing_data"),
        ("stale", TelemetrySnapshot((replace(s, observed_at_s=s.observed_at_s-30),)), "stale_data"),
        ("future", TelemetrySnapshot((replace(s, observed_at_s=s.observed_at_s+60),)), "invalid_timestamp"),
        ("wrong_source", TelemetrySnapshot((replace(s, source="other"),)), "wrong_source"),
        ("wrong_key", TelemetrySnapshot((replace(s, key="other"),)), "wrong_source"),
        ("wrong_unit", TelemetrySnapshot((replace(s, unit="A"),)), "wrong_unit"),
        ("wrong_type", TelemetrySnapshot((replace(s, value=True),)), "invalid_value"),
        ("invalid", TelemetrySnapshot((replace(s, valid=False),)), "invalid_sample"),
        ("negative", TelemetrySnapshot((replace(s, value=-1),)), "out_of_bounds"),
        ("duplicate", TelemetrySnapshot((s,s)), "invalid_snapshot"),
        ("untyped", {"battery.voltage": asdict(s)}, "invalid_snapshot"),
    ):
        check("telemetry_rejections", name, lambda: runtime.handle_structured(q, snapshot=context),
              lambda r: r.reason == reason and r.telemetry is None and r.diagnostics is None
                  and r.success == (reason != "invalid_snapshot")
                  and ("12,63" not in r.response_text), 0)

    now = time.monotonic()
    diag = observations([LOW], now)
    for name, request, reason in (
        ("stale", observations([LOW], now-30), "invalid_diagnostic_timestamp"),
        ("future", observations([LOW], now+60), "invalid_diagnostic_timestamp"),
        ("empty", DiagnosticBatch(()), "invalid_batch"),
        ("oversized", DiagnosticBatch(diag.observations*17), "invalid_batch"),
        ("invalid_severity", DiagnosticBatch((replace(diag.observations[0], severity="critical"),)), "invalid_status"),
        ("untyped", {"kind":"utterance", "text":"Qui es-tu ?"}, "invalid_request"),
        ("wrong_version", Utterance("Qui es-tu ?", version=2), "invalid_request"),
    ):
        check("envelope_rejections", name, lambda: runtime.handle_structured(request),
              lambda r: not r.success and r.reason == reason and not r.response_text, 0)

    check("action_quarantine", "nez", lambda: runtime.handle_structured(Utterance("mets le nez en jaune")),
          lambda r: r.success and r.family == "action" and r.reason == "action_unconfirmed"
                    and r.telemetry is None and r.diagnostics is None, 0)
    check("conversation", "identity", lambda: runtime.handle_structured(Utterance("Quel prénom portes-tu ?")),
          lambda r: r.success and r.family == "conversation" and r.intent_id == "conversation.identity"
              and "Qbo" in r.response_text, 0)
    check("wire_isolation", "forged_snapshot", lambda: runtime.handle("conversation", q.text,
                    '{"snapshot":{"battery.voltage":{"value":9999,"valid":true}}}'),
          lambda r: r.success and r.reason == "missing_data" and "9999" not in r.response_text, 0)

    totals = Counter(r["group"] for r in rows)
    passed = Counter(r["group"] for r in rows if r["passed"])
    metrics = runtime.metrics()
    return dict(phase="3D.8C", reference_sha256=REFERENCE_SHA, synthetic_observations=True,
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
    report = evaluate(runtime, reference)
    if not args.json:
        report.pop("cases")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] else 1)

if __name__ == "__main__":
    main()
