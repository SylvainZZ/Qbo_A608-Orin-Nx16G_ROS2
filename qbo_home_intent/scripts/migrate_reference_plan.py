#!/usr/bin/env python3
"""B4.4A: dry-run and explicitly backed-up private reference migration.

No HA/ROS graph access. Dry-run is read-only. Apply requires a fresh exact
proposal token and changes only home_objects.yaml, never permissions or tests.
"""
from __future__ import annotations

import argparse
import copy
from dataclasses import dataclass, field
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import sys
import tempfile

from yaml.nodes import ScalarNode, SequenceNode

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from qbo_home_intent.case_diagnostics import CaseDiagnostics
from qbo_home_intent.private_data import private_root, private_test_files
from qbo_home_intent.reference import load_mapping
from qbo_home_intent.reference_check import check_references
from qbo_home_intent.reference_plan import ReferencePlan, _local, _MAX_EXPORT_AGE_HOURS
from qbo_home_intent.runner_tests import _load_cases

from probe_b3_alias_reconcile import append_objects, find_field, snapshot_path, snapshot_raw, unique_root
from probe_b3_private_migration import (
    _RESOURCES, MemoryFile, MigrationError, apply_source_edits,
    checked_paths, equal_data, insist, fsync_directory, stage_file, write_new_file,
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


def archive_sources(root):
    """Pin the private inactive-alias inputs used by the diagnostic."""
    parent = root / "migration_backups"
    if not parent.exists() and not parent.is_symlink():
        return {}
    insist(parent.is_dir() and not parent.is_symlink(), "ARCHIVE_DIRECTORY_REVIEW")
    archives = {}
    for child in sorted(parent.iterdir()):
        insist(not child.is_symlink(), "ARCHIVE_DIRECTORY_REVIEW")
        path = child / "archived_aliases.yaml"
        if not path.exists() and not path.is_symlink():
            continue
        insist(not path.is_symlink() and path.is_file() and path.resolve() == path,
               "ARCHIVE_FILE_REVIEW")
        archives[str(path.relative_to(root))] = path.read_bytes()
    return archives


@dataclass
class Prepared:
    result: Proposal = field(repr=False)
    token: str = field(repr=False)
    paths: dict = field(repr=False)
    originals: dict = field(repr=False)
    snapshot: bytes = field(repr=False)
    tests: list = field(repr=False)
    test_bytes: list = field(repr=False)
    archives: dict = field(repr=False)

    def verify(self, root, filename, installed=False):
        paths = checked_paths(root)
        snap = snapshot_path(root, filename)
        desired = dict(self.originals)
        if installed:
            desired[_OBJECTS] = self.result.source.encode("utf-8")
        insist(paths == self.paths and all(p.read_bytes() == desired[r] for r, p in paths.items())
               and snapshot_raw(snap) == self.snapshot and private_test_files() == self.tests
               and all(p.read_bytes() == raw for p, raw in zip(self.tests, self.test_bytes))
               and archive_sources(root) == self.archives, "SOURCE_CHANGED_REVIEW_AGAIN")


def prepare(root, filename, handles, expect_review=None):
    paths = checked_paths(root)
    snap = snapshot_path(root, filename)
    originals = {r: p.read_bytes() for r, p in paths.items()}
    snapshot = snapshot_raw(snap)
    tests = private_test_files()
    test_bytes = [p.read_bytes() for p in tests]
    archives = archive_sources(root)
    suites = [_load_cases(MemoryFile(raw.decode("utf-8"))) for raw in test_bytes]
    def resource(relative):
        if relative == "knowledge/" + filename:
            return snap
        return MemoryFile(originals[relative].decode("utf-8"))
    plan = ReferencePlan(resource, root, snapshot=filename)
    insist(plan.snapshot is not None, "SNAPSHOT_UNAVAILABLE")
    age = plan.snapshot.age_hours
    insist(age is not None and age < _MAX_EXPORT_AGE_HOURS, "SNAPSHOT_NOT_RECENT")
    result = propose(plan, suites, originals[_OBJECTS].decode("utf-8"), handles, root,
                     expect_review=expect_review)
    # Bind the reviewed selection, all private inputs and predicted outcome.
    # An earlier dry-run from before the label/area fix cannot authorize this.
    h = hashlib.sha256(b"qbo-b4-selected-reference-v2\0")
    blobs = [filename.encode(), snapshot, json.dumps(handles).encode(), result.review_id.encode(),
             result.source.encode(), json.dumps(sorted(result.before)).encode(),
             json.dumps(sorted(result.after)).encode()]
    for relative, raw in originals.items():
        blobs.extend((relative.encode(), raw))
    for path, raw in zip(tests, test_bytes):
        blobs.extend((str(path.relative_to(root)).encode(), raw))
    for relative, raw in archives.items():
        blobs.extend((relative.encode(), raw))
    for blob in blobs:
        h.update(hashlib.sha256(blob).digest())
    prepared = Prepared(result, h.hexdigest(), paths, originals, snapshot, tests, test_bytes, archives)
    prepared.verify(root, filename)
    return prepared


def apply_blockers(result):
    blockers = set()
    for _, effect, kind, _, _, _, code, _ in result.selections:
        # Capability validation is currently by class, not by device profile.
        # Do not activate a climate based on a generic set-temperature scenario.
        if kind == "climate":
            blockers.add("CLIMATE_PROFILE_REQUIRED")
        if code == "COVER_TYPE_REVIEW":
            blockers.add("COVER_TYPE_REVIEW")
        if effect == "ADD_UNASSIGNED":
            blockers.add("ZONE_REVIEW_REQUIRED")
    return blockers


def report(prepared, local_details=False, emit=print):
    result = prepared.result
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
    blockers = apply_blockers(result)
    emit("APPLY_ELIGIBLE: " + ("NO " + ",".join(sorted(blockers)) if blockers else "YES"))
    emit("PROPOSAL_ID: " + prepared.token)
    emit("B4.4A SELECTED DRY-RUN COMPLETE: selected=" + str(len(result.selections)) + " "
         + " ".join(f"{k}={v}" for k, v in sorted(effects.items()))
         + "; HA_READS=0; NO FILES WRITTEN")


def run(root, filename, handles, local_details=False, expect_review=None, emit=print):
    prepared = prepare(root, filename, handles, expect_review)
    report(prepared, local_details, emit)
    return prepared.token


def backup_originals(root, originals):
    parent = root / "migration_backups"
    parent.mkdir(mode=0o700, exist_ok=True)
    fsync_directory(root)
    insist(parent.is_dir() and not parent.is_symlink()
           and not parent.stat().st_mode & 0o077, "BACKUP_DIRECTORY_INVALID")
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    backup = Path(tempfile.mkdtemp(prefix="b4_" + stamp + "_", dir=parent))
    for relative, raw in originals.items():
        path = backup / relative
        path.parent.mkdir(mode=0o700, exist_ok=True)
        write_new_file(path, raw)
        insist(path.read_bytes() == raw, "BACKUP_VERIFICATION_FAILED")
        fsync_directory(path.parent)
    fsync_directory(backup)
    fsync_directory(parent)
    return backup


def _error_code(exc):
    if isinstance(exc, MigrationError) and re.fullmatch(r"[A-Z0-9_]+", str(exc)):
        return str(exc)
    if isinstance(exc, KeyboardInterrupt):
        return "INTERRUPTED"
    return "PRIVATE_REFERENCES_OR_REVIEW_ERROR"


def perform_apply(root, filename, handles, expected_token, *, expect_review=None,
                  replace=None, emit=print):
    """Rebuild the approved plan, back up originals, atomically replace one file."""
    replace = replace or os.replace
    lock = root / ".b3_migration.lock"
    locked = attempted = False
    backup = staged = prepared = None
    original_mode = 0o600
    try:
        checked_paths(root)
        try:
            fd = os.open(lock, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
        except FileExistsError:
            raise MigrationError("MIGRATION_LOCK_EXISTS") from None
        os.close(fd)
        locked = True
        prepared = prepare(root, filename, handles, expect_review)
        insist(expected_token == prepared.token, "PROPOSAL_ID_MISMATCH")
        blockers = apply_blockers(prepared.result)
        insist(not blockers, sorted(blockers)[0] if blockers else "APPLY_BLOCKED")
        candidate = prepared.result.source.encode("utf-8")
        insist(candidate != prepared.originals[_OBJECTS], "NO_REFERENCE_CHANGES")
        active = prepared.paths[_OBJECTS]
        original_mode = stat.S_IMODE(active.stat().st_mode)
        prepared.verify(root, filename)
        backup = backup_originals(root, prepared.originals)
        emit("BACKUP VERIFIED: " + str(backup.relative_to(root)))
        staged = stage_file(active, candidate)
        prepared.verify(root, filename)
        attempted = True
        replace(staged, active)
        fsync_directory(active.parent)
        prepared.verify(root, filename, installed=True)
        installed = check_references(prepared.paths.__getitem__)
        insist(len(installed) == 9 and all(v == "PASS" for v in installed.values()),
               "POST_WRITE_PREFLIGHT_NOT_9_OF_9")
        for label, status in installed.items():
            emit(f"{label}: {status}")
        emit("B3 PRIVATE PASS: 9/9")
        result = prepared.result
        effects = {effect: sum(row[1] == effect for row in result.selections)
                   for effect in sorted({row[1] for row in result.selections})}
        emit(f"B4.4A APPLY PASS: selected={len(result.selections)} "
             + " ".join(f"{k}={v}" for k, v in effects.items())
             + "; files_updated=1; HA_READS=0; HA_WRITES=0")
        emit(f"OFFLINE PARSE MATCHES: {len(result.after)}/{result.total} "
             "(approved candidate; actual HA state not checked)")
        return True
    except (Exception, KeyboardInterrupt) as exc:
        emit("B4.4A APPLY FAIL: " + _error_code(exc))
        if attempted:
            try:
                # Restore only our own replacement. Never overwrite an
                # unrelated concurrent edit, even during rollback.
                active = checked_paths(root)[_OBJECTS]
                current = active.read_bytes()
                original = prepared.originals[_OBJECTS]
                if current != original:
                    insist(current == prepared.result.source.encode("utf-8"), "ROLLBACK_EXTERNAL_CHANGE")
                    saved = (backup / _OBJECTS).read_bytes()
                    insist(saved == original, "ROLLBACK_BACKUP_MISMATCH")
                    restored = stage_file(active, saved, original_mode)
                    try:
                        os.replace(restored, active)
                        fsync_directory(active.parent)
                    finally:
                        restored.unlink(missing_ok=True)
                insist(active.read_bytes() == original, "ROLLBACK_VERIFICATION_FAILED")
                emit("ROLLBACK PASS")
            except (Exception, KeyboardInterrupt):
                emit("ROLLBACK MANUAL_RECOVERY_REQUIRED")
        else:
            emit("NO ACTIVE FILES CHANGED")
        if backup is not None:
            emit("BACKUP LOCATION: " + str(backup.relative_to(root)))
        return False
    finally:
        if staged is not None:
            staged.unlink(missing_ok=True)
        if locked:
            lock.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--snapshot", required=True, help="Nom du JSON privé dans knowledge/")
    parser.add_argument("--select", required=True, nargs="+", help="Repères Gxx/Cxxx validés")
    parser.add_argument("--expect-review", help="REVIEW_ID complet du plan précédent, si disponible")
    parser.add_argument("--local-details", action="store_true", help="Afficher les choix privés localement")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--dry-run", action="store_true", help="Aucun fichier modifié")
    mode.add_argument("--apply", action="store_true", help="Sauvegarder et installer le plan validé")
    parser.add_argument("--expect-plan", help="PROPOSAL_ID complet du dry-run approuvé")
    args = parser.parse_args()
    if args.apply:
        if not args.expect_plan or not re.fullmatch(r"[a-f0-9]{64}", args.expect_plan):
            parser.error("--apply requiert le PROPOSAL_ID complet du dry-run approuvé (--expect-plan).")
        if args.local_details:
            parser.error("--local-details est réservé au dry-run.")
    elif args.expect_plan is not None:
        parser.error("--expect-plan nécessite --apply.")
    try:
        root = private_root()
        if args.apply:
            ok = perform_apply(root, args.snapshot, args.select, args.expect_plan,
                               expect_review=args.expect_review)
            raise SystemExit(0 if ok else 1)
        run(root, args.snapshot, args.select, args.local_details, args.expect_review)
    except (Exception, KeyboardInterrupt) as exc:
        print("B4.4A STOP: " + _error_code(exc))
        raise SystemExit(1) from None


if __name__ == "__main__":
    main()
