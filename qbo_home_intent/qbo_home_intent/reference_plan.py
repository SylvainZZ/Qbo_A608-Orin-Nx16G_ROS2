"""B4.4A: propose private inventory corrections, never apply them.

Scenario assertions are evidence for operator review, not authority to change
an area, select a device, authorize an action or infer physical state.
"""
from __future__ import annotations

from collections import Counter
import json
import hashlib
from pathlib import Path

from qbo_home_interfaces.msg import HomeIntent

from .case_diagnostics import CaseDiagnostics
from .execution_policy import (DOMAIN_BY_CLASS, READ_CLASSES, SENSOR_CLASSES,
                               family_matches, parameter_dict, validate_target)
from .ha_snapshot import read_snapshot, class_evidence
from .private_data import private_resource
from .reference import load_areas, load_objects
from .reference_check import check_references

_MAX_EXPORT_AGE_HOURS = 24
# Only these classes are in the first reference review. Switches, feedback
# entities and sensitive operations remain a separate design problem.
_CLASSES = {"light", "cover", "climate", "temperature"}
_SENSITIVE_COVERS = {"garage", "gate", "door"}
_KNOWN_COVERS = {"awning", "blind", "curtain", "shade", "shutter"}


def _local(value):
    # JSON-quote private strings so control characters cannot affect terminal.
    return json.dumps(value, ensure_ascii=True)


class ReferencePlan:
    def __init__(self, resource=private_resource, root=None, snapshot="ha_entities.json"):
        if (not isinstance(snapshot, str) or Path(snapshot).name != snapshot
                or Path(snapshot).suffix != ".json"):
            raise ValueError("SNAPSHOT_NAME_INVALID")
        self.snapshot_source = "DEFAULT" if snapshot == "ha_entities.json" else "SELECTED"
        self.resource = resource
        if not all(v == "PASS" for v in check_references(resource).values()):
            raise ValueError("PREFLIGHT")
        self.diag = CaseDiagnostics(resource, root)
        self.areas = load_areas(resource("config/areas.yaml"))
        self.physical = {o["entity_id"]: o for o in
                         load_objects(resource("knowledge/home_objects.yaml"), "objects")}
        self.snapshot, self.snapshot_status = read_snapshot(resource, "knowledge/" + snapshot)

    def _candidate(self, target, row, kind, area, action, params):
        if target in self.diag.archive_counts:
            return "ARCHIVED"
        obj = self.diag.objects.get(target)
        if obj and target not in self.physical:
            return "VIRTUAL_REVIEW"
        if obj and obj["device_class"] != kind:
            return "CLASS_CONFLICT"
        if obj and area and obj.get("area") and obj["area"] != area:
            return "ZONE_CONFLICT"
        meta_kind, _, unit = class_evidence(target.partition(".")[0], kind, row)
        if meta_kind != kind or kind == "temperature" and unit != "DECLARED_UNIT_HINT":
            return "SNAPSHOT_CLASS_OR_UNIT_REVIEW"
        if not validate_target(target, kind, action):
            return "ACTION_DOMAIN_CONFLICT"
        attrs = row.get("attributes")
        if not isinstance(attrs, dict):
            return "METADATA_REVIEW"
        cover_type = attrs.get("device_class")
        if kind == "cover" and isinstance(cover_type, str) and cover_type in _SENSITIVE_COVERS:
            return "SENSITIVE_COVER"
        validator = self.diag.parser._validator
        if validator.canonical_parameters(kind, action, params) is None:
            return "CAPABILITY_REVIEW"
        risk, _ = validator.get_risk(target, target.partition(".")[0], action, params)
        if validator.confirmation_required(risk):
            return "CONFIRMATION_REVIEW"
        ha_area = row.get("area_id")
        if area and isinstance(ha_area, str) and ha_area in self.areas and ha_area != area:
            return "HA_ZONE_CONFLICT"
        state = row.get("state")
        if not isinstance(state, str) or not state or state in ("unknown", "unavailable"):
            return "SNAPSHOT_STATE_REVIEW"
        if not obj:
            label = row.get("friendly_name")
            if not isinstance(label, str) or not label.strip() or len(label) > 256 or not label.isprintable():
                return "LABEL_REVIEW"
        # This is not a permission claim; even with a known cover type, an
        # operator must verify it is an ordinary shutter, not a gate/garage.
        if kind == "cover" and (not isinstance(cover_type, str) or cover_type not in _KNOWN_COVERS):
            return "COVER_TYPE_REVIEW"
        if not area:
            return "CHOOSE_ZONE"
        if obj:
            return "ZONE_ASSIGN_REVIEW" if not obj.get("area") else "ALREADY_IN_ZONE"
        return "ADD_OBJECT_REVIEW"

    def _classify(self, text, expected):
        from .runner_tests import _parse_contract
        resp = self.diag.parser.parse(text)
        if not _parse_contract(resp):
            raise ValueError("PARSE_CONTRACT")
        intent = resp.intent
        # Do not let an old expectation bypass the current grammar, safety
        # policy, or an exact alias. Only missing-reference resolution gaps.
        if (intent.reason_code != "TARGET_NOT_FOUND_OR_CONFLICT"
                or expected.get("status", HomeIntent.STATUS_RESOLVED) != HomeIntent.STATUS_RESOLVED
                or expected.get("intent_type") != intent.intent_type
                or not family_matches(intent.intent_type, intent.action)
                or expected.get("action", intent.action) != intent.action
                or expected.get("confirmation_required") or expected.get("warning")):
            return None
        before = self.diag.parser.before
        area = before["area"]
        if (area and area not in self.areas or expected.get("area", area) != area):
            return None
        exact = expected.get("entity_id") or before["entity"]
        if exact and before["entity"] and exact != before["entity"]:
            return None
        if exact and exact in self.diag.archive_counts:
            return None
        expected_kind = expected.get("device_class")
        kind = intent.target.device_class or expected_kind
        if exact and exact in self.diag.objects:
            obj_kind = self.diag.objects[exact]["device_class"]
            if kind not in (None, "", obj_kind) and not (kind == "sensor" and obj_kind in SENSOR_CLASSES):
                return None
            kind = obj_kind
        if kind == "sensor" and intent.action in READ_CLASSES:
            kind = next(iter(READ_CLASSES[intent.action]))
        if (kind not in _CLASSES or expected_kind and expected_kind != kind
                and not (expected_kind == "sensor" and kind in SENSOR_CLASSES)):
            return None
        if exact and not validate_target(exact, kind, intent.action):
            return None
        # A name filter would require an alias/name review instead.
        filters = self.diag.parser._resolver.last
        if not filters or filters[0]["name"]:
            return None
        params = parameter_dict(intent.parameters)
        if params is None:
            return None
        return area, kind, exact, intent.action, params

    def collect(self, suites):
        snap = self.snapshot
        if snap is None or snap.age_hours is None or snap.age_hours >= _MAX_EXPORT_AGE_HOURS:
            raise ValueError("SNAPSHOT_NOT_RECENT")
        groups = {}
        analyzed = deferred = targeted = 0
        matched = set()
        for number, cases in enumerate(suites, 1):
            for i, (text, expected, _) in enumerate(cases, 1):
                prefix = f"S{number:02d}/T{i:03d}"
                # Check that this is a genuine diagnostic gap first, and
                # classify only the relevant missing-reference failures.
                ok, _, _ = self.diag.evaluate(text, expected)
                analyzed += 1
                if ok:
                    matched.add(prefix)
                    continue
                request = self._classify(text, expected)
                if request is None:
                    deferred += 1
                    continue
                targeted += 1
                area, kind, exact, action, params = request
                if exact:
                    row = snap.entities.get(exact)
                    rows = [(exact, self._candidate(exact, row, kind, area, action, params)
                             if row is not None else "ABSENT_FROM_SNAPSHOT")]
                else:
                    # No fuzzy matching or choice by label/ID suffix. HA area
                    # can be empty, and is only a hint, not a physical mapping.
                    domain = DOMAIN_BY_CLASS[kind]
                    rows = [(target, self._candidate(target, row, kind, area, action, params))
                            for target, row in sorted(snap.entities.items())
                            if target.partition(".")[0] == domain]
                # Group cases only when their evidence and candidate outcomes
                # agree. An explicit target is never merged with a generic one.
                key = (area, kind, exact, tuple(rows))
                groups.setdefault(key, []).append(prefix)

        return groups, analyzed, targeted, deferred, matched

    @staticmethod
    def review_id(groups):
        # Mapping identifier, not authorization for a write.
        mapping = json.dumps(list(groups.items()), ensure_ascii=True, separators=(",", ":"))
        return hashlib.sha256(mapping.encode("ascii")).hexdigest()

    def run(self, suites, local_details=False, emit=print):
        emit("MODE: B4.4A REFERENCE PLAN (dry-run; no ROS graph / HA / writes)")
        emit("PRIVATE REFERENCES: PASS 9/9")
        emit(f"ARCHIVED ALIASES: {self.diag.archive_status}")
        snap = self.snapshot
        if snap is None:
            emit(f"B4.4A STOP: {self.snapshot_status}; NO FILES WRITTEN")
            return False
        age = snap.age_hours
        emit(f"HA SNAPSHOT: source={self.snapshot_source} {snap.time_status} age_hours={age if age is not None else 'UNKNOWN'} "
             "coverage=UNDECLARED; LIVE_VERIFICATION=NOT_PERFORMED")
        if age is None or age >= _MAX_EXPORT_AGE_HOURS:
            emit("B4.4A STOP: SNAPSHOT_NOT_RECENT; NO FILES WRITTEN")
            return False
        if local_details:
            emit("LOCAL ONLY: private IDs, labels and areas below; do not share.")
        groups, analyzed, targeted, deferred, _ = self.collect(suites)

        # Identify the displayed choice mapping without disclosing any private
        # ID. This is a review identifier, NOT authorization for a future write.
        plan_id = self.review_id(groups)
        for n, ((area, kind, exact, rows), cases) in enumerate(groups.items(), 1):
            counts = Counter(code for _, code in rows)
            review_codes = {"ZONE_ASSIGN_REVIEW", "ADD_OBJECT_REVIEW", "CHOOSE_ZONE",
                            "COVER_TYPE_REVIEW", "ALREADY_IN_ZONE"}
            review = sum(counts[code] for code in review_codes)
            emit(f"  G{n:02d}: cases={','.join(cases)} class={kind} "
                 f"zone={'SET' if area else 'NEEDED'} target={'EXACT' if exact else 'OPERATOR_CHOICE'} "
                 f"review={review} scanned={len(rows)}")
            if counts:
                emit("    " + " ".join(f"{code}={count}" for code, count in sorted(counts.items())))
            if local_details:
                emit(f"    LOCAL zone={_local(area)}")
                # For exact targets also show the reason they may be blocked.
                # Generic candidates exclude incompatible/non-reviewable rows.
                for j, (target, code) in enumerate(rows, 1):
                    if not exact and code not in review_codes:
                        continue
                    row = snap.entities.get(target, {})
                    obj = self.diag.objects.get(target, {})
                    emit(f"    LOCAL G{n:02d}/C{j:03d} {code} id={_local(target)} "
                         f"label={_local(row.get('friendly_name', ''))} "
                         f"object={'REGISTERED' if obj else 'NEW'} "
                         f"object_zone={_local(obj.get('area', ''))} "
                         f"ha_area_hint={_local(row.get('area_id', ''))}")
        emit(f"B4.4A DRY-RUN COMPLETE: analyzed={analyzed} targeted={targeted} "
             f"groups={len(groups)} deferred_gaps={deferred}; HA_READS=0; NO FILES WRITTEN")
        emit(f"REVIEW_ID: {plan_id}")
        return True
