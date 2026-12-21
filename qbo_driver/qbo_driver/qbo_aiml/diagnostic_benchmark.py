"""Phase 3D.1, reproducible diagnostic-only benchmark, standard library only."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import time

from qbo_driver.qbo_aiml.answer_policy import entry_identity
from qbo_driver.qbo_aiml.benchmark_cases import CASES
from qbo_driver.qbo_aiml.deterministic_diagnostics import DiagnosticLookup, canonical, keys_for
from qbo_driver.qbo_aiml.index_store import read_corpus


def active_generation(index_dir, hashes):
    root = Path(index_dir).expanduser()
    generation = json.loads((root / "current.json").read_text())["generation"]
    if not isinstance(generation, str) or not re.fullmatch(r"[a-f0-9]{32}", generation):
        raise ValueError("Invalid active generation")
    manifest = json.loads((root / generation / "manifest.json").read_text())
    if manifest.get("generation") != generation or manifest.get("corpus") != hashes:
        raise ValueError("Active generation differs from benchmark corpus")
    return generation


def run(data_dir, index_dir=None):
    hashes, pairs = read_corpus(data_dir)
    generation = active_generation(index_dir, hashes) if index_dir else None
    started = time.perf_counter()
    lookup = DiagnosticLookup(pairs)
    build_s = time.perf_counter() - started
    rows = []
    started = time.perf_counter()
    for i, case in enumerate(CASES, 1):
        if case["group"] != "diagnostic":
            continue
        result = lookup.resolve(case["key"], case["severity"], case["message"], case["params"])
        if case["outcome"] == "matched":
            passed = (result.reason == "matched" and result.item["meta"]["domain"] == case["domain"]
                      and canonical(case["variant"]) in {canonical(x) for x in result.item["question_variants"]}
                      and bool(result.answer))
        else:
            passed = result.item is None and result.answer is None
        rows.append(dict(id=f"B{i:03}", key=case["key"], severity=case["severity"],
                         message=case["message"], expected=case["outcome"],
                         reason=result.reason, answer=result.answer, passed=passed))
    query_s = time.perf_counter() - started
    # Exhaustive corpus variants, all explicit route aliases, plus wrong levels.
    # This is coverage of registered events, not evidence that emitted events
    # from newer controllers are all represented.
    coverage = dict(known=0, known_passed=0, wrong_level=0, wrong_level_rejected=0)
    failures = []
    for pair in pairs:
        item, message = pair["entry"], pair["question"]
        if item["meta"].get("intent_kind") != "diagnostic":
            continue
        severity = item["meta"]["severity_min"]
        for hw, cat in keys_for(item, message):
            key = hw + "|" + cat
            result = lookup.resolve(key, severity, message)
            coverage["known"] += 1
            if result.item and entry_identity(result.item) == entry_identity(item):
                coverage["known_passed"] += 1
            else:
                failures.append([key, severity, message, result.reason])
            for wrong in ("info", "warn", "error"):
                if wrong == severity:
                    continue
                coverage["wrong_level"] += 1
                result = lookup.resolve(key, wrong, message)
                if result.item is None and result.answer is None:
                    coverage["wrong_level_rejected"] += 1
                else:
                    failures.append([key, wrong, message, "accepted_wrong_level"])
    if index_dir and active_generation(index_dir, hashes) != generation:
        raise ValueError("Active generation changed during benchmark")
    if read_corpus(data_dir)[0] != hashes:
        raise ValueError("Corpus changed during benchmark")
    return dict(phase="3D.1", generation=generation, corpus_hashes=hashes,
                fixture_sha256=hashlib.sha256(json.dumps(CASES, sort_keys=True, ensure_ascii=False).encode()).hexdigest(),
                entries=lookup.entry_count, variants=lookup.variant_count,
                keys=lookup.key_count, collisions=lookup.collision_count,
                build_s=build_s, query_s=query_s, cases=rows, coverage=coverage,
                coverage_failures=failures, passed=all(row["passed"] for row in rows) and
                not failures and lookup.collision_count == 0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--index-dir", help="Optional read-only active generation/corpus check")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = run(args.data_dir, args.index_dir)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print("Generation:", report["generation"], "| entries:", report["entries"],
              "| variants:", report["variants"], "| collisions:", report["collisions"])
        for row in report["cases"]:
            print("PASS" if row["passed"] else "FAIL", row["id"], row["reason"], "|", row["answer"] or "-")
        print("Coverage:", report["coverage"])
        print("Build/query seconds:", report["build_s"], report["query_s"])
        for failure in report["coverage_failures"]:
            print("FAIL", failure)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
