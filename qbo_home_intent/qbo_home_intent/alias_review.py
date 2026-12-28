"""B4.4B: inspect historical read requests against a private HA export.

Archived aliases are evidence, not active vocabulary. No automatic remapping,
no execution, no private file changes. Metadata narrows a review list but
cannot prove what a particular sensor physically measures.
"""
from __future__ import annotations

from collections import Counter
import hashlib
import json
from pathlib import Path
import re

from .case_diagnostics import CaseDiagnostics
from .classifier import matches
from .ha_snapshot import read_snapshot
from .normalizer import normalize
from .private_data import private_resource
from .reference_check import check_references
from .response_builder import format_read_response

# Only these quantity profiles are in the first review. 'volume' and 'level'
# are human-reviewed generic sensor quantities, not new runtime device classes.
_PROFILES = {
    "battery": {"%"},
    "power": {"mW", "W", "kW", "MW", "GW"},
    "energy": {"Wh", "kWh", "MWh", "GWh", "J", "kJ", "MJ", "GJ"},
    "volume": {"mL", "L", "m³"},
    "level": {"%"},
}
_TYPED = {"battery", "power", "energy"}
_CASE = re.compile(r"S[0-9]{2,}/T[0-9]{3,}")
_MAX_AGE_HOURS = 24
# Stop words of the conversation, not private names or target heuristics.
_STOP = frozenset("sensor capteur mesure valeur quel quelle est le la les l de des du d un une "
                  "combien y a t il et etat niveau qbo temperature somme total instantanee "
                  "puissance energie battery power energy volume level".split())


def parse_specs(specs):
    """Explicit, independent quantity choices for a case; never infer a class."""
    result = {}
    for spec in specs or []:
        case, sep, values = spec.partition("=")
        profiles = values.split(",")
        if (not sep or not _CASE.fullmatch(case) or case in result or
                len(profiles) != len(set(profiles)) or not set(profiles) <= set(_PROFILES)):
            raise ValueError("MEASURE_SPEC_INVALID")
        result[case] = tuple(profiles)
    return result


def _words(text):
    return set(re.findall(r"[a-z0-9]+", normalize(text.replace("_", " ")))) - _STOP


def _hints(old, index):
    # Shared terms are only display ordering/evidence. They never qualify a
    # quantity, never suppress a compatible row, never select an entity.
    phrases = [phrase for phrase, targets in index.items() if old in targets]
    words = _words(old.partition(".")[2])
    for phrase in phrases:
        words.update(_words(phrase))
    return {word for word in words if len(word) >= 3 and not word.isdigit()}


def _candidate(profile, row):
    attrs = row.get("attributes")
    if not isinstance(attrs, dict):
        return None
    unit = attrs.get("unit_of_measurement")
    declared = attrs.get("device_class")
    if declared is not None and not isinstance(declared, str):
        return None
    if not isinstance(unit, str) or unit not in _PROFILES[profile]:
        return None
    if profile in _TYPED:
        if declared == profile:
            evidence, kind = "CLASS_AND_UNIT", profile
        elif declared is None or declared == "":
            evidence, kind = "UNIT_ONLY_REVIEW", profile
        else:
            return None
    else:
        # Compatible unit only: stored volume, cumulative consumption and
        # percentages of unrelated quantities cannot be distinguished here.
        # Known typed measurements must not be interpreted as tank quantities.
        if isinstance(declared, str) and declared in _TYPED | {"temperature"}:
            return None
        evidence, kind = "UNIT_ONLY_REVIEW", "sensor"
    ok, _, _ = format_read_response("read_state", kind, row.get("state"), json.dumps(attrs))
    return evidence, "RECORDED_VALID" if ok else "RECORDED_NOT_VALID", kind, unit


class AliasReview:
    def __init__(self, resource=private_resource, root=None, snapshot="ha_entities.json"):
        if (not isinstance(snapshot, str) or Path(snapshot).name != snapshot
                or Path(snapshot).suffix != ".json"):
            raise ValueError("SNAPSHOT_NAME_INVALID")
        if not all(v == "PASS" for v in check_references(resource).values()):
            raise ValueError("PRIVATE_PREFLIGHT")
        self.diag = CaseDiagnostics(resource, root)
        self.snapshot, self.snapshot_status = read_snapshot(resource, "knowledge/" + snapshot)

    def cases(self, suites):
        from .runner_tests import _positive_query
        # Only positive historical queries whose expected exact ID is absent,
        # archived, and supported by lexical evidence for that same archive.
        result = {}
        for n, cases in enumerate(suites, 1):
            for i, (text, expected, _) in enumerate(cases, 1):
                old = expected.get("entity_id", "")
                if (not _positive_query(expected) or not old.startswith("sensor.") or old in self.diag.objects
                        or old not in self.diag.archive_counts or self.diag.active_counts[old]):
                    continue
                hits = set().union(*(ids for _, _, ids in matches(normalize(text), self.diag.archive_index)))
                if old in hits:
                    result[f"S{n:02d}/T{i:03d}"] = old
        return result

    def run(self, suites, profiles=None, local_details=False, emit=print):
        profiles = profiles or {}
        emit("MODE: B4.4B ARCHIVED QUERY REVIEW (dry-run; no ROS graph / HA / writes)")
        emit("PRIVATE REFERENCES: PASS 9/9")
        emit(f"ARCHIVED ALIASES: {self.diag.archive_status}")
        if self.diag.archive_status != "AVAILABLE":
            emit("B4.4B STOP: ARCHIVE_NOT_FULLY_AVAILABLE; NO FILES WRITTEN")
            return False
        snap = self.snapshot
        if snap is None:
            emit(f"B4.4B STOP: {self.snapshot_status}; NO FILES WRITTEN")
            return False
        age = snap.age_hours
        emit(f"HA SNAPSHOT: {snap.time_status} age_hours={age if age is not None else 'UNKNOWN'} "
             "coverage=UNDECLARED; LIVE_VERIFICATION=NOT_PERFORMED")
        if age is None or age >= _MAX_AGE_HOURS:
            emit("B4.4B STOP: SNAPSHOT_NOT_RECENT; NO FILES WRITTEN")
            return False
        cases = self.cases(suites)
        emit(f"ARCHIVE TARGETS: total={len(self.diag.archive_counts)} "
             f"quantity_query_targets={len(set(cases.values()))} "
             "other_targets=NOT_REACTIVATED")
        if not set(profiles) <= set(cases):
            emit("B4.4B STOP: MEASURE_CASE_NOT_ARCHIVED_QUERY; NO FILES WRITTEN")
            return False
        if local_details:
            emit("LOCAL ONLY: private IDs, labels and archival terms below; do not share LOCAL lines.")
        review = []
        assigned = 0
        for case, old in cases.items():
            aliases = sum(old in targets for targets in self.diag.archive_index.values())
            emit(f"  {case}: old_id={'PRESENT_IN_SNAPSHOT' if old in snap.entities else 'ABSENT_FROM_SNAPSHOT'} "
                 f"archived_terms={aliases} quantity={'DECLARED' if case in profiles else 'NEEDS_OPERATOR'}")
            if local_details:
                emit("    LOCAL historical terms=" + json.dumps(
                    sorted(phrase for phrase, targets in self.diag.archive_index.items() if old in targets),
                    ensure_ascii=True))
            if case not in profiles:
                continue
            assigned += 1
            terms = _hints(old, self.diag.archive_index)
            for profile in profiles[case]:
                entries = []
                for target, row in snap.entities.items():
                    if not target.startswith("sensor."):
                        continue
                    evidence = _candidate(profile, row)
                    if evidence is None:
                        continue
                    label = row.get("friendly_name", "")
                    label = label if isinstance(label, str) else ""
                    lexical = bool(terms & (_words(target.partition(".")[2]) | _words(label)))
                    # Do not silently substitute another archived target.
                    archived = target in self.diag.archive_counts
                    entries.append((target, evidence, lexical, archived))
                entries.sort(key=lambda e: (not e[2], e[0]))
                counts = Counter(e[1][0] for e in entries)
                emit(f"    {profile}: candidates={len(entries)} lexical_hint={sum(e[2] for e in entries)} "
                     f"metadata_exact={counts['CLASS_AND_UNIT']} unit_only_review={counts['UNIT_ONLY_REVIEW']} "
                     f"recorded_valid={sum(e[1][1] == 'RECORDED_VALID' for e in entries)} "
                     f"archived_targets={sum(e[3] for e in entries)}")
                # Handles are local review references only. The full digest
                # binds the mapping; changing inputs requires re-review.
                review.append((case, profile, old, entries))
                if local_details:
                    for n, (target, (evidence, state, _, unit), lexical, archived) in enumerate(entries, 1):
                        row = snap.entities[target]
                        emit(f"    LOCAL {case}/{profile}/C{n:03d}: {evidence} {state} "
                             f"hint={'YES' if lexical else 'NO'} archived={'YES' if archived else 'NO'} "
                             f"registered={'YES' if target in self.diag.objects else 'NO'} "
                             f"unit={json.dumps(unit, ensure_ascii=True)} "
                             f"id={json.dumps(target, ensure_ascii=True)} "
                             f"label={json.dumps(row.get('friendly_name', ''), ensure_ascii=True)}")
        review_id = hashlib.sha256(json.dumps(review, ensure_ascii=True, separators=(",", ":")).encode()).hexdigest()
        emit(f"B4.4B REVIEW COMPLETE: archived_query_cases={len(cases)} quantity_declared={assigned} "
             f"quantity_pending={len(cases) - assigned}; HA_READS=0; NO FILES WRITTEN")
        emit("REVIEW_ID: " + review_id)
        return True
