#!/usr/bin/env python3
"""B4.4B: install operator-reviewed sensor references, never contact HA.

Multi-source requests remain inactive drafts until a multi-read contract is
qualified. Only a verified single-source historical alias and its obsolete
expected ID may be reconciled. Apply needs an exact dry-run token and backup.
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
from qbo_home_intent.alias_review import AliasReview, _CASE, _PROFILES, _MAX_AGE_HOURS
from qbo_home_intent.case_diagnostics import CaseDiagnostics
from qbo_home_intent.classifier import matches
from qbo_home_intent.normalizer import normalize
from qbo_home_intent.private_data import private_root, private_test_files
from qbo_home_intent.reference import load_mapping
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.runner_tests import _load_cases

from migrate_reference_plan import archive_sources, backup_originals, _error_code
from probe_b3_alias_reconcile import append_objects, find_field, snapshot_path, snapshot_raw, unique_root, dump
from probe_b3_private_migration import (
    MemoryFile, MigrationError, apply_source_edits, checked_paths, equal_data, insist,
    fsync_directory, last_content_end, stage_file, whole_line_span,
)

_OBJECTS = "knowledge/home_objects.yaml"
_ALIASES = "config/aliases.yaml"
_DRAFTS = "pending_read_groups"
_HANDLE = re.compile(r"(S[0-9]{2,}/T[0-9]{3,})/([a-z]+)/C([0-9]{3,})")


def group_specs(specs):
    rules = {}
    for spec in specs:
        case, sep, rule = spec.partition("=")
        insist(sep and _CASE.fullmatch(case) and case not in rules and
               rule in {"list", "sum"}, "GROUP_SPEC_INVALID")
        rules[case] = rule
    return rules


def append_mapping(source, node, additions):
    """Preserve comments; do not rewrite ambiguous flow-style mappings."""
    insist(isinstance(node, MappingNode), "MAPPING_REVIEW")
    insist(not set(additions) & {k.value for k, _ in node.value}, "MAPPING_KEY_EXISTS")
    if node.flow_style:
        insist(not node.value, "MAPPING_LAYOUT_REVIEW")
        return apply_source_edits(source, [(node.start_mark.index, node.end_mark.index,
                                             dump(additions, flow=True).strip())])
    insist(bool(node.value), "MAPPING_LAYOUT_REVIEW")
    key, value = node.value[-1]
    start, end = whole_line_span(source, key, max(last_content_end(key), last_content_end(value)))
    indent = source[start:key.start_mark.index]
    insist(not indent.strip(), "MAPPING_LAYOUT_REVIEW")
    newline = "\r\n" if "\r\n" in source else "\n"
    block = newline.join(indent + line for line in dump(additions).splitlines()) + newline
    if end > 0 and source[end - 1] != "\n":
        block = newline + block
    return apply_source_edits(source, [(end, end, block)])


def edit_expected(source, changes):
    """Only replace obsolete entity_id scalars, preserving test text/comments."""
    original = load_mapping(MemoryFile(source))
    desired = copy.deepcopy(original)
    rows = find_field(unique_root(source), "tests")
    insist(isinstance(rows, SequenceNode), "TEST_LAYOUT_REVIEW")
    edits = []
    for i, (old, new) in changes.items():
        node = find_field(find_field(rows.value[i], "expected"), "entity_id")
        insist(isinstance(node, ScalarNode) and node.value == old, "TEST_TARGET_REVIEW")
        desired["tests"][i]["expected"]["entity_id"] = new
        edits.append((node.start_mark.index, node.end_mark.index, json.dumps(new, ensure_ascii=False)))
    updated = apply_source_edits(source, edits)
    insist(equal_data(load_mapping(MemoryFile(updated)), desired), "TEST_SOURCE_EDIT_MISMATCH")
    return updated


def test_paths(root):
    paths = private_test_files()
    directory = root / "tests"
    insist(directory.resolve() == directory and len(paths) == len(set(paths))
           and all(p.parent == directory and p.resolve() == p and p.is_file()
                   and not p.is_symlink() for p in paths), "TEST_PATH_REVIEW")
    # private_test_files resolves paths; reject even in-tree symlink aliases.
    insist(sorted(directory.glob("*.yaml")) == paths, "TEST_PATH_REVIEW")
    return paths


def pass_references(resource):
    checks = check_references(resource)
    insist(len(checks) == 9 and all(v == "PASS" for v in checks.values()), "PREDICTED_PREFLIGHT_NOT_9_OF_9")


def outcomes(diag, suites):
    return {f"S{n:02d}/T{i:03d}" for n, cases in enumerate(suites, 1)
            for i, (text, expected, _) in enumerate(cases, 1) if diag.evaluate(text, expected)[0]}


@dataclass
class Prepared:
    paths: dict = field(repr=False)
    originals: dict = field(repr=False)
    candidate: dict = field(repr=False)
    snapshot: bytes = field(repr=False)
    archives: dict = field(repr=False)
    tests: list = field(repr=False)
    selections: list = field(repr=False)
    groups: dict = field(repr=False)
    singles: set = field(repr=False)
    before: set
    after: set
    total: int
    token: str = field(repr=False)

    def verify(self, root, filename, installed=False):
        paths = {**checked_paths(root), **{str(p.relative_to(root)): p for p in test_paths(root)}}
        desired = self.candidate if installed else self.originals
        insist(paths == self.paths and all(p.read_bytes() == desired[r] for r, p in paths.items())
               and snapshot_raw(snapshot_path(root, filename)) == self.snapshot
               and archive_sources(root) == self.archives, "SOURCE_CHANGED_REVIEW_AGAIN")


def prepare(root, filename, handles, rules):
    insist(bool(handles) and len(handles) == len(set(handles)), "SELECTION_INVALID")
    tests = test_paths(root)
    paths = {**checked_paths(root), **{str(p.relative_to(root)): p for p in tests}}
    originals = {r: p.read_bytes() for r, p in paths.items()}
    snapshot = snapshot_path(root, filename)
    raw_snapshot = snapshot_raw(snapshot)
    archives = archive_sources(root)
    test_keys = [str(p.relative_to(root)) for p in tests]
    suites = [_load_cases(MemoryFile(originals[r].decode("utf-8"))) for r in test_keys]
    def resource(relative):
        return snapshot if relative == "knowledge/" + filename else MemoryFile(originals[relative].decode("utf-8"))
    review = AliasReview(resource, root, snapshot=filename)
    insist(review.diag.archive_status == "AVAILABLE", "ARCHIVE_NOT_FULLY_AVAILABLE")
    insist(review.snapshot is not None, "SNAPSHOT_UNAVAILABLE")
    age = review.snapshot.age_hours
    insist(age is not None and age < _MAX_AGE_HOURS, "SNAPSHOT_NOT_RECENT")
    historical = review.cases(suites)
    selected = {}
    all_targets = set()
    for handle in handles:
        match = _HANDLE.fullmatch(handle)
        insist(match is not None, "SELECTION_INVALID")
        case, profile, index = match.groups()
        insist(case in historical and profile in _PROFILES, "SELECTION_NOT_IN_REVIEW")
        old = historical[case]
        insist(old not in review.snapshot.entities, "HISTORICAL_ID_PRESENT_REVIEW")
        entries = review.candidate_entries(old, profile)
        n = int(index)
        insist(1 <= n <= len(entries), "SELECTION_NOT_IN_REVIEW")
        target, (evidence, state, kind, unit), _, archived = entries[n - 1]
        insist(not archived and target not in all_targets, "SELECTION_ARCHIVED_OR_DUPLICATE")
        all_targets.add(target)
        label = review.snapshot.entities[target].get("friendly_name")
        insist(isinstance(label, str) and label.strip() and label.isprintable()
               and len(label) <= 256, "LABEL_REVIEW")
        selected.setdefault(case, []).append((handle, profile, target, kind, unit, label, evidence, state))
    insist(set(rules) == {case for case, rows in selected.items() if len(rows) > 1}, "GROUP_SELECTION_RULE_REQUIRED")
    objects_source = originals[_OBJECTS].decode("utf-8")
    aliases_source = originals[_ALIASES].decode("utf-8")
    objects = load_mapping(MemoryFile(objects_source))
    aliases = load_mapping(MemoryFile(aliases_source))
    additions, drafts, new_aliases, edits, singles = [], {}, {}, {}, set()
    selections = []
    extractor = review.diag.parser._extractor

    for case, rows in sorted(selected.items()):
        profiles = {row[1] for row in rows}
        insist(len(profiles) == 1, "GROUP_MIXED_QUANTITY")
        profile = next(iter(profiles))
        group = rules.get(case)
        insist(not group or (group == "list" and profile == "battery") or
               (group == "sum" and profile == "power"), "GROUP_QUANTITY_RULE_INVALID")
        n, i = (int(x[1:]) - 1 for x in case.split("/"))
        text, expected, read = suites[n][i]
        old = historical[case]
        normalized = normalize(text)
        # Reuse only full, non-overlapping historical phrases that unambiguously
        # named the old sensor in this question. Never revive the entire archive.
        terms = sorted({normalized[a:b] for a, b, targets in matches(normalized, review.diag.archive_index)
                        if targets == {old}})
        insist(bool(terms), "HISTORICAL_TERMS_AMBIGUOUS")
        if not group:
            for term in terms:
                insist(term not in extractor._area_map and term not in extractor._device_map,
                       "HISTORICAL_TERM_CONFLICT")
        key = "review_" + case.lower().replace("/", "_")
        for row in rows:
            handle, _, target, kind, unit, label, evidence, state = row
            existing = review.diag.objects.get(target)
            if existing is not None:
                insist(existing["device_class"] == kind, "SELECTION_CLASS_CONFLICT")
                effect = "KEEP_OBJECT"
            else:
                additions.append({"entity_id": target, "device_class": kind, "area": "",
                                  "label": label, "label_is_alias": False, "aliases": []})
                effect = "ADD_OBJECT"
            selections.append((case, row, effect))
        if group:
            draft = {"status": "pending", "source_case": case, "historical_expected_entity_id": old,
                     "historical_terms": terms, "quantity": profile, "aggregation": group,
                     "requires_all_valid": True,
                     "members": [{"entity_id": row[2], "unit": row[4]} for row in rows]}
            if group == "sum":
                draft.update(canonical_unit="W", independent_sources_confirmed=True)
            drafts[key] = draft
        else:
            target, kind = rows[0][2:4]
            insist(read is None, "TEST_READ_CONTRACT_REVIEW")
            new_aliases[key] = {"entity_id": target, "device_class": kind, "aliases": terms}
            edits.setdefault(test_keys[n], {})[i] = (old, target)
            singles.add(case)

    candidate = dict(originals)
    if additions:
        objects_source = append_objects(objects_source, additions)
        objects["objects"].extend(additions)
    if drafts:
        current = objects.setdefault(_DRAFTS, {})
        insist(isinstance(current, dict) and not set(current) & set(drafts), "GROUP_DRAFT_EXISTS")
        node = find_field(unique_root(objects_source), _DRAFTS)
        if node is None:
            objects_source = append_mapping(objects_source, unique_root(objects_source), {_DRAFTS: drafts})
        else:
            objects_source = append_mapping(objects_source, node, drafts)
        current.update(drafts)
    insist(equal_data(load_mapping(MemoryFile(objects_source)), objects), "OBJECT_SOURCE_EDIT_MISMATCH")
    candidate[_OBJECTS] = objects_source.encode("utf-8")
    if new_aliases:
        current = aliases.setdefault("sensors", {})
        insist(not set(current) & set(new_aliases), "ALIAS_KEY_EXISTS")
        node = find_field(unique_root(aliases_source), "sensors")
        if node is None:
            aliases_source = append_mapping(aliases_source, unique_root(aliases_source), {"sensors": new_aliases})
        else:
            aliases_source = append_mapping(aliases_source, node, new_aliases)
        current.update(new_aliases)
        insist(equal_data(load_mapping(MemoryFile(aliases_source)), aliases), "ALIAS_SOURCE_EDIT_MISMATCH")
        candidate[_ALIASES] = aliases_source.encode("utf-8")
    for relative, changes in edits.items():
        candidate[relative] = edit_expected(originals[relative].decode("utf-8"), changes).encode("utf-8")

    def proposed(relative):
        return MemoryFile(candidate[relative].decode("utf-8"))
    pass_references(proposed)
    diag = CaseDiagnostics(proposed, root)
    new_suites = [_load_cases(proposed(r)) for r in test_keys]
    before = outcomes(review.diag, suites)
    after = outcomes(diag, new_suites)
    # A collective question must never fall back to any single source.
    for case in rules:
        n, i = (int(x[1:]) - 1 for x in case.split("/"))
        intent = diag.parser.parse(new_suites[n][i][0]).intent
        insist(intent.status != HomeIntent.STATUS_RESOLVED, "GROUP_RESOLVES_TO_SINGLE_TARGET")
    insist(singles <= after, "SINGLE_QUERY_NOT_RESOLVED")
    insist(not before - after, "SCENARIO_REGRESSION")
    h = hashlib.sha256(b"qbo-b4-archived-query-v1\0")
    blobs = [filename.encode(), raw_snapshot, json.dumps(handles).encode(), json.dumps(rules, sort_keys=True).encode(),
             json.dumps(sorted(before)).encode(), json.dumps(sorted(after)).encode()]
    for collection in (originals, candidate, archives):
        for relative, raw in sorted(collection.items()):
            blobs.extend((relative.encode(), raw))
    for blob in blobs:
        h.update(hashlib.sha256(blob).digest())
    prepared = Prepared(paths, originals, candidate, raw_snapshot, archives, tests, selections,
                        rules, singles, before, after, sum(map(len, suites)), h.hexdigest())
    prepared.verify(root, filename)
    return prepared


def run(root, filename, handles, rules, local_details=False, emit=print):
    p = prepare(root, filename, handles, rules)
    emit("MODE: B4.4B SELECTED ARCHIVED QUERIES (DRY-RUN)")
    if local_details:
        emit("LOCAL ONLY: verify IDs, labels and units locally; do not share LOCAL lines.")
    for case, row, effect in p.selections:
        handle, profile, target, kind, unit, label, evidence, state = row
        if local_details:
            emit(f"LOCAL {handle}: id={json.dumps(target)} label={json.dumps(label)} unit={json.dumps(unit)}")
        emit(f"{handle}: {effect} class={kind} {evidence} {state}")
    for case, rule in sorted(p.groups.items()):
        emit(f"{case}: GROUP_DRAFT aggregation={rule} runtime=INACTIVE")
    for case in sorted(p.singles):
        emit(f"{case}: RECONCILE_SINGLE_ALIAS + UPDATE_OBSOLETE_EXPECTED_ID")
    emit("PREDICTED B3 PRIVATE: PASS 9/9")
    emit(f"PREDICTED PARSE: before={len(p.before)}/{p.total} after={len(p.after)}/{p.total} "
         f"gained={len(p.after-p.before)} lost=0")
    emit("GAINED: " + (",".join(sorted(p.after-p.before)) or "-"))
    emit("APPLY_ELIGIBLE: YES")
    emit("PROPOSAL_ID: " + p.token)
    emit(f"B4.4B DRY-RUN COMPLETE: selected={len(p.selections)} group_drafts={len(p.groups)} "
         f"single_aliases={len(p.singles)}; HA_READS=0; NO FILES WRITTEN")
    return p.token


def perform_apply(root, filename, handles, rules, expected_token, *, replace=None, emit=print):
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
        prepared = prepare(root, filename, handles, rules)
        insist(expected_token == prepared.token, "PROPOSAL_ID_MISMATCH")
        changes = [r for r in prepared.paths if prepared.candidate[r] != prepared.originals[r]]
        insist(bool(changes), "NO_REFERENCE_CHANGES")
        prepared.verify(root, filename)
        backup = backup_originals(root, prepared.originals)
        emit("BACKUP VERIFIED: " + str(backup.relative_to(root)))
        for r in changes:
            staged[r] = stage_file(prepared.paths[r], prepared.candidate[r])
        prepared.verify(root, filename)
        for r in changes:
            path = prepared.paths[r]
            insist(not path.is_symlink() and path.read_bytes() == prepared.originals[r], "SOURCE_CHANGED_REVIEW_AGAIN")
            attempted.append(r)
            replace(staged[r], path)
            fsync_directory(path.parent)
        prepared.verify(root, filename, installed=True)
        pass_references(prepared.paths.__getitem__)
        diag = CaseDiagnostics(prepared.paths.__getitem__, root)
        suites = [_load_cases(p) for p in prepared.tests]
        insist(outcomes(diag, suites) == prepared.after, "POST_WRITE_PARSE_MISMATCH")
        emit("B3 PRIVATE PASS: 9/9")
        emit(f"B4.4B APPLY PASS: changed_files={len(changes)} groups_pending={len(rules)}; HA_READS=0")
        return True
    except (Exception, KeyboardInterrupt) as exc:
        emit("B4.4B STOP: " + _error_code(exc))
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
    parser.add_argument("--snapshot", required=True)
    parser.add_argument("--select", required=True, nargs="+")
    parser.add_argument("--group", action="append", default=[], help="CASE=list (battery) or CASE=sum (independent power sources)")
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
        rules = group_specs(args.group)
        root = private_root()
        if args.apply:
            raise SystemExit(0 if perform_apply(root, args.snapshot, args.select, rules, args.expect_plan) else 1)
        run(root, args.snapshot, args.select, rules, args.local_details)
    except (Exception, KeyboardInterrupt) as exc:
        print("B4.4B STOP: " + _error_code(exc))
        raise SystemExit(1) from None


if __name__ == "__main__":
    main()
