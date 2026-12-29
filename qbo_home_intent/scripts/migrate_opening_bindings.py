#!/usr/bin/env python3
"""B4.4D: approved step-by-step bindings, offline dry-run and backed-up apply.

No HA/ROS calls. A raw indication is never promoted to a qualified position.
Only explicit operator choices, no entity discovery by resemblance.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import re
import sys

from yaml.nodes import MappingNode, ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_interfaces.msg import HomeIntent
from qbo_home_intent.case_diagnostics import CaseDiagnostics
from qbo_home_intent.opening_review import OpeningReview
from qbo_home_intent.private_data import private_root
from qbo_home_intent.reference import load_mapping, entity_id
from qbo_home_intent.runner_tests import _load_cases

from migrate_archived_queries import append_mapping, test_paths, pass_references, outcomes
from migrate_reference_plan import archive_sources, backup_originals, _error_code
from probe_b3_alias_reconcile import append_objects, find_field, unique_root
from probe_b3_private_migration import (
    MemoryFile, MigrationError, apply_source_edits, checked_paths, equal_data, insist,
    fsync_directory, last_content_end, stage_file, whole_line_span,
)

_OBJECTS = "knowledge/home_objects.yaml"
_MAPS = {
    "raw_on_closed": ({"on": "indication_closed", "off": "indication_open"},
                      ["HA_OPENING_INDICATION_CLOSED", "HA_OPENING_INDICATION_OPEN"]),
    "raw_on_open": ({"on": "indication_open", "off": "indication_closed"},
                    ["HA_OPENING_INDICATION_CLOSED", "HA_OPENING_INDICATION_OPEN"]),
    "contact_on_closed": ({"on": "closed", "off": "not_closed"},
                          ["HA_OPENING_CLOSED", "HA_OPENING_NOT_CLOSED"]),
    "contact_on_open": ({"on": "not_closed", "off": "closed"},
                        ["HA_OPENING_CLOSED", "HA_OPENING_NOT_CLOSED"]),
}


def parse_bindings(specs):
    result = {}
    for spec in specs:
        handle, sep, value = spec.partition("=")
        feedback, comma, mode = value.partition(",")
        insist(sep and comma and re.fullmatch(r"O[0-9]{2,}", handle) and handle not in result
               and mode in _MAPS and (re.fullmatch(r"F[0-9]{3,}", feedback)
               or entity_id(feedback) and feedback.startswith("binary_sensor.")), "BINDING_SPEC_INVALID")
        result[handle] = (feedback, mode)
    insist(bool(result), "SELECTION_INVALID")
    return result


def _index(case):
    return tuple(int(part[1:]) - 1 for part in case.split("/"))


def edit_contracts(source, controls, reads):
    """Preserve phrases and other scenarios; replace only obsolete assertions."""
    desired = copy.deepcopy(load_mapping(MemoryFile(source)))
    for i, codes in sorted(reads.items()):
        row = find_field(unique_root(source), "tests").value[i]
        insist("read" not in desired["tests"][i], "READ_CONTRACT_ALREADY_DECLARED")
        contract = {"success": True, "codes": codes}
        source = append_mapping(source, row, {"read": contract})
        desired["tests"][i]["read"] = contract
    for i in sorted(controls):
        row = find_field(unique_root(source), "tests").value[i]
        node = find_field(row, "expected")
        current = desired["tests"][i]["expected"]
        insist(isinstance(node, MappingNode) and not node.flow_style
               and current.get("action") == "turn_on"
               and current.get("confirmation_required") is True
               and not current.get("status") and "reason_code" not in current
               and not current.get("parameters"), "STEP_EXPECTATION_REVIEW")
        edits = []
        for key, value in node.value:
            if key.value in {"action", "risk_level", "confirmation_required", "warning"}:
                if key.value == "action":
                    insist(isinstance(value, ScalarNode), "STEP_EXPECTATION_REVIEW")
                    edits.append((value.start_mark.index, value.end_mark.index, '"open"'))
                else:
                    start, end = whole_line_span(source, key, max(last_content_end(key), last_content_end(value)))
                    edits.append((start, end, ""))
        source = apply_source_edits(source, edits)
        row = find_field(unique_root(source), "tests").value[i]
        updates = {"status": "rejected", "reason_code": "OPENING_STEP_BY_STEP"}
        source = append_mapping(source, find_field(row, "expected"), updates)
        current["action"] = "open"
        for key in ("risk_level", "confirmation_required", "warning"):
            current.pop(key, None)
        current.update(updates)
    insist(equal_data(load_mapping(MemoryFile(source)), desired), "TEST_SOURCE_EDIT_MISMATCH")
    return source


@dataclass
class Prepared:
    paths: dict = field(repr=False)
    originals: dict = field(repr=False)
    candidate: dict = field(repr=False)
    archives: dict = field(repr=False)
    tests: list = field(repr=False)
    selections: list = field(repr=False)
    before: set
    same_contract: set
    after: set
    total: int
    token: str = field(repr=False)

    def verify(self, root, installed=False):
        paths = {**checked_paths(root), **{str(p.relative_to(root)): p for p in test_paths(root)}}
        desired = self.candidate if installed else self.originals
        insist(paths == self.paths and all(p.read_bytes() == desired[r] for r, p in paths.items())
               and archive_sources(root) == self.archives, "SOURCE_CHANGED_REVIEW_AGAIN")


def prepare(root, choices):
    tests = test_paths(root)
    keys = [str(p.relative_to(root)) for p in tests]
    paths = {**checked_paths(root), **dict(zip(keys, tests))}
    originals = {r: p.read_bytes() for r, p in paths.items()}
    archives = archive_sources(root)
    candidate = dict(originals)
    def resource(relative):
        return MemoryFile(originals[relative].decode("utf-8"))
    suites = [_load_cases(resource(r)) for r in keys]
    review = OpeningReview(resource, root)
    groups = {f"O{n:02d}": (target, row) for n, (target, row) in enumerate(review.collect(suites).items(), 1)}
    insist(bool(choices) and set(choices) <= set(groups), "SELECTION_NOT_IN_REVIEW")
    source = originals[_OBJECTS].decode("utf-8")
    desired = load_mapping(MemoryFile(source))
    insist("opening_bindings" not in desired, "EXISTING_BINDINGS_REVIEW")
    additions, bindings, selected = [], [], []
    controls, reads = {}, {}
    selected_endpoints = set()
    for handle, (choice, mode) in sorted(choices.items()):
        target, row = groups[handle]
        insist(row["confirmation"], "CONFIRMATION_POLICY_REVIEW")
        candidates = {f"F{n:03d}": (f, cases)
                      for n, (f, cases) in enumerate(row["feedback_cases"].items(), 1)}
        if choice in candidates:
            feedback, cases = candidates[choice]
        else:
            insist(entity_id(choice) and choice.startswith("binary_sensor.")
                   and (not candidates or choice in row["feedback_cases"]), "FEEDBACK_SELECTION_REVIEW")
            feedback, cases = choice, row["feedback_cases"].get(choice, [])
        insist(target not in selected_endpoints and feedback not in selected_endpoints,
               "OPENING_ENDPOINT_DUPLICATE")
        selected_endpoints.update((target, feedback))
        insist(mode in _MAPS, "BINDING_SPEC_INVALID")
        states, codes = _MAPS[mode]
        areas = set(row["areas"])
        existing = review.physical.get(feedback)
        if existing:
            insist(existing["device_class"] == "binary_sensor", "FEEDBACK_CLASS_CONFLICT")
            if existing.get("area"):
                areas.add(existing["area"])
        elif feedback in review.diag.objects:
            raise MigrationError("VIRTUAL_FEEDBACK_REVIEW")
        insist(len(areas) <= 1, "OPENING_AREA_CONFLICT")
        area = next(iter(areas), "")
        if not existing:
            # Explicitly operator-supplied exact HA ID. It is not a live check.
            additions.append({"entity_id": feedback, "device_class": "binary_sensor",
                              "area": area, "label": "Retour de position",
                              "label_is_alias": False, "aliases": []})
        binding = {"command_entity_id": target, "command_mode": "step_by_step", "area": area,
                   "feedback_entity_id": feedback, "feedback_states": dict(states)}
        bindings.append(binding)
        selected.append((handle, binding, mode, not existing))
        for case in row["command_cases"]:
            n, i = _index(case)
            controls.setdefault(keys[n], set()).add(i)
        for case in cases:
            n, i = _index(case)
            reads.setdefault(keys[n], {})[i] = codes

    if additions:
        desired["objects"].extend(additions)
        source = append_objects(source, additions)
    desired["opening_bindings"] = bindings
    source = append_mapping(source, unique_root(source), {"opening_bindings": bindings})
    insist(equal_data(load_mapping(MemoryFile(source)), desired), "OBJECT_SOURCE_EDIT_MISMATCH")
    candidate[_OBJECTS] = source.encode("utf-8")
    for relative in set(controls) | set(reads):
        candidate[relative] = edit_contracts(originals[relative].decode("utf-8"),
                                            controls.get(relative, set()), reads.get(relative, {})).encode("utf-8")

    def proposed(relative):
        return MemoryFile(candidate[relative].decode("utf-8"))
    pass_references(proposed)
    diag = CaseDiagnostics(proposed, root)
    before = outcomes(review.diag, suites)
    same_contract = outcomes(diag, suites)
    new_suites = [_load_cases(proposed(r)) for r in keys]
    after = outcomes(diag, new_suites)
    updated_cases = {f"S{keys.index(r)+1:02d}/T{i+1:03d}"
                     for r, indices in controls.items() for i in indices}
    read_cases = {f"S{keys.index(r)+1:02d}/T{i+1:03d}"
                  for r, indices in reads.items() for i in indices}
    insist(not before - same_contract and not before - after, "SCENARIO_REGRESSION")
    insist(updated_cases | read_cases <= after, "OPENING_CONTRACT_NOT_RESOLVED")
    h = hashlib.sha256(b"qbo-b4-opening-bindings-v1\0")
    for collection in (originals, candidate, archives):
        for relative, raw in sorted(collection.items()):
            h.update(hashlib.sha256(relative.encode()).digest())
            h.update(hashlib.sha256(raw).digest())
    h.update(json.dumps(choices, sort_keys=True).encode())
    p = Prepared(paths, originals, candidate, archives, tests, selected,
                 before, same_contract, after, sum(map(len, suites)), h.hexdigest())
    p.verify(root)
    return p


def run(root, choices, local_details=False, emit=print):
    p = prepare(root, choices)
    emit("MODE: B4.4D STEP-BY-STEP BINDINGS (DRY-RUN)")
    for handle, binding, mode, added in p.selections:
        if local_details:
            emit(f"LOCAL {handle}: command={json.dumps(binding['command_entity_id'])} "
                 f"feedback={json.dumps(binding['feedback_entity_id'])} area={json.dumps(binding['area'])}")
        emit(f"{handle}: STEP_BY_STEP_REFUSED feedback={mode} "
             f"object={'ADD_OPERATOR_ID' if added else 'EXISTING'}")
    emit("PREDICTED B3 PRIVATE: PASS 9/9")
    emit(f"PREDICTED PARSE: before={len(p.before)}/{p.total} same_contract={len(p.same_contract)}/{p.total} "
         f"after_updated_contract={len(p.after)}/{p.total} lost=0")
    emit("HISTORICAL CONTROL ASSERTIONS UPDATED: "
         + (",".join(sorted(p.after - p.same_contract)) or "-"))
    emit("GAINED WITH EXISTING CONTRACT: " + (",".join(sorted(p.same_contract-p.before)) or "-"))
    emit("APPLY_ELIGIBLE: YES")
    emit("PROPOSAL_ID: " + p.token)
    emit(f"B4.4D DRY-RUN COMPLETE: selected={len(p.selections)}; HA_READS=0; NO FILES WRITTEN")
    return p.token


def perform_apply(root, choices, expected_token, *, replace=None, emit=print):
    replace = replace or os.replace
    lock = root / ".b3_migration.lock"
    locked = False
    backup = None
    prepared = None
    staged = {}
    attempted = []
    try:
        checked_paths(root)
        try:
            fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        except FileExistsError:
            raise MigrationError("MIGRATION_LOCK_EXISTS") from None
        os.close(fd)
        locked = True
        prepared = prepare(root, choices)
        insist(expected_token == prepared.token, "PROPOSAL_ID_MISMATCH")
        changes = [r for r in prepared.paths if prepared.candidate[r] != prepared.originals[r]]
        insist(bool(changes), "NO_REFERENCE_CHANGES")
        prepared.verify(root)
        backup = backup_originals(root, prepared.originals)
        emit("BACKUP VERIFIED: " + str(backup.relative_to(root)))
        for r in changes:
            staged[r] = stage_file(prepared.paths[r], prepared.candidate[r])
        prepared.verify(root)
        for r in changes:
            path = prepared.paths[r]
            insist(not path.is_symlink() and path.read_bytes() == prepared.originals[r], "SOURCE_CHANGED_REVIEW_AGAIN")
            attempted.append(r)
            replace(staged[r], path)
            fsync_directory(path.parent)
        prepared.verify(root, installed=True)
        pass_references(prepared.paths.__getitem__)
        diag = CaseDiagnostics(prepared.paths.__getitem__, root)
        insist(outcomes(diag, [_load_cases(p) for p in prepared.tests]) == prepared.after,
               "POST_WRITE_PARSE_MISMATCH")
        emit("B3 PRIVATE PASS: 9/9")
        emit(f"B4.4D APPLY PASS: changed_files={len(changes)}; HA_READS=0")
        return True
    except (Exception, KeyboardInterrupt) as exc:
        emit("B4.4D STOP: " + _error_code(exc))
        if attempted:
            restored = True
            for r in reversed(attempted):
                try:
                    path = prepared.paths[r]
                    insist(not path.is_symlink(), "ROLLBACK_EXTERNAL_CHANGE")
                    current = path.read_bytes()
                    if current != prepared.originals[r]:
                        insist(current == prepared.candidate[r], "ROLLBACK_EXTERNAL_CHANGE")
                        saved = (backup / r).read_bytes()
                        insist(saved == prepared.originals[r], "ROLLBACK_BACKUP_MISMATCH")
                        tmp = stage_file(path, saved)
                        try:
                            os.replace(tmp, path)
                            fsync_directory(path.parent)
                        finally:
                            tmp.unlink(missing_ok=True)
                    insist(path.read_bytes() == prepared.originals[r], "ROLLBACK_VERIFICATION_FAILED")
                except (Exception, KeyboardInterrupt):
                    restored = False
            emit("ROLLBACK PASS" if restored else "ROLLBACK MANUAL_RECOVERY_REQUIRED")
        else:
            emit("NO ACTIVE FILES CHANGED")
        return False
    finally:
        for path in staged.values():
            path.unlink(missing_ok=True)
        if locked:
            lock.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind", action="append", required=True, metavar="OXX=FXXX_OR_BINARY_SENSOR,MAP")
    parser.add_argument("--local-details", action="store_true")
    parser.add_argument("--expect-plan")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true")
    mode.add_argument("--apply", action="store_true")
    args = parser.parse_args()
    if args.apply and (not args.expect_plan or not re.fullmatch(r"[a-f0-9]{64}", args.expect_plan) or args.local_details):
        parser.error("--apply requires the full approved PROPOSAL_ID and no --local-details")
    if args.dry_run and args.expect_plan is not None:
        parser.error("--expect-plan requires --apply")
    try:
        choices = parse_bindings(args.bind)
        root = private_root()
        if args.apply:
            raise SystemExit(0 if perform_apply(root, choices, args.expect_plan) else 1)
        run(root, choices, args.local_details)
    except (Exception, KeyboardInterrupt) as exc:
        print("B4.4D STOP: " + _error_code(exc))
        raise SystemExit(1) from None

if __name__ == "__main__":
    main()
