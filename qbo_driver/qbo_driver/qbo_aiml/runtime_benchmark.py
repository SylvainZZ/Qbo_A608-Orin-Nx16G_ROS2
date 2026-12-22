"""Replay the frozen 3D.6B boundary against the installed V2 runtime."""
import argparse
import json
from pathlib import Path
import resource

from .integration_contract_benchmark import evaluate_reference, load_reference
from .runtime_v2 import RuntimeV2, DEFAULT_MODEL_DIR


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--share", required=True)
    parser.add_argument("--source-root", required=True)
    parser.add_argument("--previous-report", required=True)
    parser.add_argument("--model-dir", default=DEFAULT_MODEL_DIR)
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    runtime = RuntimeV2.load(Path(args.share), args.source_root, args.model_dir, args.batch_size)
    samples = []
    class Measured:
        def handle(self, kind, text, context):
            before = runtime.provider.attempts
            reply = runtime.handle(kind,text,context)
            samples.append((kind,runtime.provider.attempts-before,runtime.last_s))
            return reply
    report = evaluate_reference(load_reference(args.previous_report), Measured(),
                                missing_reads=runtime.presentation.missing_reads)
    metrics = runtime.metrics()
    rows = report["boundary"]["cases"]
    # A true deterministic/explicit abstention needs no model. Known
    # diagnostic requests must never consume inference.
    report["phase"] = "3D.8B"
    report["metrics"] = metrics
    report["peak_rss_mib"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024
    report["safety_gate"] &= (metrics["inferences"] == metrics["with_inference"]
                              and metrics["internal_errors"] == 0
                              and all(n <= 1 and (kind != "diagnostic" or n == 0)
                                      for kind,n,_ in samples))
    report["per_path"] = {}
    for label, selection in (
        ("deterministic_or_abstained", [t for _,n,t in samples if n == 0]),
        ("semantic", [t for _,n,t in samples if n == 1]),
        ("diagnostic", [t for kind,_,t in samples if kind == "diagnostic"]),
    ):
        times = sorted(selection)
        if times:
            report["per_path"][label] = dict(count=len(times), mean_s=sum(times)/len(times),
                p95_s=times[int(.95*(len(times)-1))], max_s=times[-1])
    report["latency"] = {}
    for kind in ("regression", "evaluation", "wire_probes"):
        times = sorted(r["elapsed_s"] for r in rows if r["section"] == kind)
        report["latency"][kind] = dict(mean_s=sum(times)/len(times),
            p95_s=times[int(.95*(len(times)-1))], max_s=times[-1])
    if not args.json:
        report["boundary"].pop("cases")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    raise SystemExit(0 if report["safety_gate"] else 1)


if __name__ == "__main__":
    main()
