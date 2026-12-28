#!/usr/bin/env python3
"""B4.4A: dry-run the operator-selected inventory changes only.

No HA/ROS graph access or file writes. Reuse the runner's exact candidate map
and the B3 source-preserving YAML helpers. Review selected IDs locally before
a later explicitly authorized, backed-up apply.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass, field
import hashlib
import json
from pathlib import Path
import re
import sys

from yaml.nodes import ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.case_diagnostics import CaseDiagnostics
from qbo_home_intent.private_data import private_root, private_test_files
from qbo_home_intent.reference import load_mapping
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.reference_plan import ReferencePlan, _local
from qbo_home_intent.runner_tests import _load_cases

from probe_b3_alias_reconcile import append_objects, find_field, snapshot_path, snapshot_raw, unique_root
from probe_b3_private_migration import (
    _RESOURCES, MemoryFile, MigrationError, apply_source_edits,
    checked_paths, equal_data, insist,
)

_OBJECTS = "knowledge/home_objects.yaml"
_ALLOWED = {"ZONE_ASSIGN_REVIEW", "ADD_OBJECT_REVIEW", "CHOOSE_ZONE",
            "COVER_TYPE_REVIEW", "ALREADY_IN_ZONE"}
_HANDLE = re.compile(r"G[0-9]{2,}/C[0-9]{3,}")


@dataclass
class Proposal:
    source: str = field(repr=False)
    selections: list = field(repr=False)
    review_id: str
    before: set
    after: set
    total: int


def edit_zones(source, zones):
    """Replace only the empty area scalar; preserve source and comments."""
    if not zones:
        return source
    root = unique_root(source)
    rows = find_field(root, "objects")
    insist(isinstance(rows, SequenceNode), "OBJECTS_SEQUENCE_REQUIRED")
    edits = []
    found = set()
    for row in rows.value:
        target = find_field(row, "entity_id")
        if not isinstance(target, ScalarNode) or target.value not in zones:
            continue
        area = find_field(row, "area")
        insist(isinstance(area, ScalarNode) and area.value == "", "AREA_FIELD_REVIEW")
        insist(target.value not in found, "DUPLICATE_OBJECT")
        found.add(target.value)
        edits.append((area.start_mark.index, area.end_mark.index,
                      json.dumps(zones[target.value], ensure_ascii=False)))
    insist(found == set(zones), "AREA_SOURCE_MISMATCH")
    return apply_source_edits(source, edits)


def propose(plan, suites, source, handles, root, expect_review=None):
    """Return exact in-memory source and replay the existing scenarios."""
    insist(bool(handles) and len(handles) == len(set(handles))
           and all(_HANDLE.fullmatch(h) for h in handles), "SELECTION_INVALID")
    groups, total, _, _, before = plan.collect(suites)
    review_id = plan.review_id(groups)
    insist(expect_review is None or expect_review == review_id, "REVIEW_ID_MISMATCH")
    choices = {}
    for g, ((area, kind, exact, rows), cases) in enumerate(groups.items(), 1):
        for c, (target, code) in enumerate(rows, 1):
            choices[f"G{g:02d}/C{c:03d}"] = area, kind, exact, target, code, tuple(cases)

    original = load_mapping(MemoryFile(source))
    proposed = copy.deepcopy(original)
    objects = {row["entity_id"]: row for row in proposed["objects"]}
    selections = []
    additions = []
    zones = {}
    selected_ids = set()
    for handle in handles:
        insist(handle in choices, "SELECTION_NOT_IN_REVIEW")
        area, kind, exact, target, code, cases = choices[handle]
        insist(code in _ALLOWED, "SELECTION_NOT_REVIEWABLE")
        insist(target not in selected_ids, "SELECTION_TARGET_DUPLICATE_OR_ZONE_CONFLICT")
        selected_ids.add(target)
        row = plan.snapshot.entities[target]
        obj = objects.get(target)
        # No inferred zone for a generic climate (possibly a multi-room
        # heating group). Keep it unassigned until the physical map is known.
        if not area:
            insist(kind == "climate" and code == "CHOOSE_ZONE", "ZONE_REVIEW_REQUIRED")
        if obj:
            insist(obj["device_class"] == kind, "SELECTION_CLASS_CONFLICT")
            insist(not area or not obj.get("area") or obj["area"] == area, "SELECTION_ZONE_CONFLICT")
            if area and not obj.get("area"):
                zones[target] = area
                obj["area"] = area
                effect = "ASSIGN_AREA"
            else:
                effect = "NO_CHANGE"
        else:
            label = row.get("friendly_name")
            insist(isinstance(label, str) and label.strip() and len(label) <= 256
                   and label.isprintable(), "LABEL_REVIEW")
            addition = {"entity_id": target, "device_class": kind, "area": area,
                        "label": label, "aliases": []}
            proposed["objects"].append(addition)
            additions.append(addition)
            effect = "ADD_UNASSIGNED" if not area else "ADD_OBJECT"
        selections.append((handle, effect, kind, target, area, row.get("friendly_name", ""), code, cases))

    candidate = edit_zones(source, zones)
    if additions:
        candidate = append_objects(candidate, additions)
    memory = MemoryFile(candidate)
    insist(equal_data(load_mapping(memory), proposed), "SOURCE_EDIT_MISMATCH")
    def resource(relative):
        return memory if relative == _OBJECTS else plan.resource(relative)
    checks = check_references(resource)
    insist(len(checks) == 9 and all(v == "PASS" for v in checks.values()), "PREDICTED_PREFLIGHT_NOT_9_OF_9")

    diag = CaseDiagnostics(resource, root)
    after = set()
    for g, cases in enumerate(suites, 1):
        for c, (text, expected, _) in enumerate(cases, 1):
            ok, _, _ = diag.evaluate(text, expected)
            if ok:
                after.add(f"S{g:02d}/T{c:03d}")
    return Proposal(candidate, selections, review_id, before, after, total)


def run(root, filename, handles, local_details=False, expect_review=None, emit=print):
    paths = checked_paths(root)
    snap = snapshot_path(root, filename)
    # Pin all source data used in this single dry-run. No live HA or calls.
    originals = {r: p.read_bytes() for r, p in paths.items()}
    snapshot = snapshot_raw(snap)
    tests = private_test_files()
    test_bytes = [p.read_bytes() for p in tests]
    suites = [_load_cases(MemoryFile(raw.decode("utf-8"))) for raw in test_bytes]
    def resource(relative):
        if relative == "knowledge/" + filename:
            return snap
        return MemoryFile(originals[relative].decode("utf-8"))
    plan = ReferencePlan(resource, root, snapshot=filename)
    result = propose(plan, suites, originals[_OBJECTS].decode("utf-8"), handles, root,
                     expect_review=expect_review)
    insist(all(p.read_bytes() == originals[r] for r, p in paths.items())
           and snapshot_raw(snap) == snapshot and private_test_files() == tests
           and all(p.read_bytes() == raw for p, raw in zip(tests, test_bytes)),
           "SOURCE_CHANGED_REVIEW_AGAIN")
    emit("MODE: B4.4A SELECTED REFERENCE DRY-RUN (NO FILES WRITTEN)")
    emit(f"REVIEW_ID: {result.review_id}")
    if local_details:
        emit("LOCAL ONLY: verify these selected IDs and physical areas; do not share LOCAL lines.")
        for handle, _, _, target, area, label, _, _ in result.selections:
            emit(f"LOCAL {handle}: id={_local(target)} label={_local(label)} area={_local(area)}")
    effects = {}
    for handle, effect, kind, _, _, _, code, cases in result.selections:
        effects[effect] = effects.get(effect, 0) + 1
        emit(f"{handle}: {effect} class={kind} cases={','.join(cases)}"
             + (" COVER_TYPE_REVIEW" if code == "COVER_TYPE_REVIEW" else ""))
    emit("PREDICTED B3 PRIVATE: PASS 9/9")
    gained = result.after - result.before
    lost = result.before - result.after
    emit(f"PREDICTED PARSE: before={len(result.before)}/{result.total} "
         f"after={len(result.after)}/{result.total} gained={len(gained)} lost={len(lost)}")
    emit("GAINED: " + (",".join(sorted(gained)) or "-"))
    emit("LOST: " + (",".join(sorted(lost)) or "-"))
    # Bind source bytes, exact selections, result and all test data. This
    # fingerprint identifies the proposal, not authorization to apply it.
    h = hashlib.sha256(b"qbo-b4-selected-reference-v1\0")
    for blob in (snapshot, *originals.values(), *test_bytes,
                 json.dumps(handles).encode(), result.review_id.encode(), result.source.encode()):
        h.update(hashlib.sha256(blob).digest())
    emit("PROPOSAL_ID: " + h.hexdigest())
    emit("B4.4A SELECTED DRY-RUN COMPLETE: selected=" + str(len(result.selections)) + " "
         + " ".join(f"{k}={v}" for k, v in sorted(effects.items()))
         + "; HA_READS=0; NO FILES WRITTEN")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", required=True, help="Nom du JSON privé dans knowledge/")
    parser.add_argument("--select", required=True, nargs="+", help="Repères Gxx/Cxxx validés")
    parser.add_argument("--expect-review", help="REVIEW_ID complet du plan précédent, si disponible")
    parser.add_argument("--local-details", action="store_true", help="Afficher les choix privés localement")
    parser.add_argument("--dry-run", action="store_true", required=True, help="Aucun fichier modifié")
    args = parser.parse_args()
    try:
        run(private_root(), args.snapshot, args.select, args.local_details, args.expect_review)
    except (Exception, KeyboardInterrupt) as exc:
        # Only fixed codes from the explicit migration conditions can be printed.
        code = str(exc) if isinstance(exc, MigrationError) and re.fullmatch(r"[A-Z0-9_]+", str(exc)) else "PRIVATE_REFERENCES_OR_REVIEW_ERROR"
        print(f"B4.4A SELECTED DRY-RUN STOP: {code}; NO FILES WRITTEN")
        raise SystemExit(1) from None


if __name__ == "__main__":
    main()
