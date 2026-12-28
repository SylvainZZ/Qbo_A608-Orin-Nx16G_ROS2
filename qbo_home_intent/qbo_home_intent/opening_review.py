"""B4.4D: review exact actuator/feedback candidates in existing private suites.

No archive substitution, no discovery by label, no live HA and no writes.
Expected IDs are independent evidence to review, not authority to link devices.
"""
from __future__ import annotations

import hashlib
import json

from qbo_home_interfaces.msg import HomeIntent

from .case_diagnostics import CaseDiagnostics
from .private_data import private_resource
from .reference import load_objects
from .reference_check import check_references
from .runner_tests import _parse_contract, _positive_query

class OpeningReview:
    def __init__(self, resource=private_resource, root=None):
        checks = check_references(resource)
        if len(checks) != 9 or any(v != "PASS" for v in checks.values()):
            raise ValueError("PRIVATE_PREFLIGHT")
        self.diag = CaseDiagnostics(resource, root)
        self.physical = {o["entity_id"]: o for o in load_objects(
            resource("knowledge/home_objects.yaml"), "objects")}

    def collect(self, suites):
        commands = {}
        reads = []
        validator = self.diag.parser._validator
        for n, cases in enumerate(suites, 1):
            for i, (text, expected, _) in enumerate(cases, 1):
                case = f"S{n:02d}/T{i:03d}"
                reply = self.diag.parser.parse(text)
                before = self.diag.parser.before
                if before is None or not _parse_contract(reply):
                    raise ValueError("PARSE_CONTRACT")
                if before["status"] != HomeIntent.STATUS_PARSED:
                    continue
                target = before["entity"]
                expected_id = expected.get("entity_id", "")
                obj = self.physical.get(target, {})
                if (before["family"] == HomeIntent.INTENT_CONTROL and before["action"] == "open"
                        and obj.get("device_class") == "switch" and expected_id == target
                        and expected.get("intent_type") == HomeIntent.INTENT_CONTROL
                        and expected.get("action") == "turn_on"
                        and expected.get("confirmation_required") is True
                        and expected.get("status", HomeIntent.STATUS_RESOLVED) == HomeIntent.STATUS_RESOLVED):
                    risk, warning = validator.get_risk(target, "switch", "turn_on", {})
                    row = commands.setdefault(target, {"command_cases": [], "feedback_cases": {},
                        "areas": set(), "confirmation": (validator.confirmation_required(risk)
                                                         and bool(warning.strip())
                                                         and validator.validate_action("switch", "turn_on")[0])})
                    row["command_cases"].append(case)
                    if before["area"]:
                        row["areas"].add(before["area"])
                elif (_positive_query(expected) and before["family"] == HomeIntent.INTENT_QUERY
                      and before["action"] == "read_state" and obj.get("device_class") == "switch"
                      and self.physical.get(expected_id, {}).get("device_class") == "binary_sensor"):
                    reads.append((case, target, expected_id, before["area"]))
        for case, command, feedback, area in reads:
            if command not in commands:
                continue
            row = commands[command]
            row["feedback_cases"].setdefault(feedback, []).append(case)
            if area:
                row["areas"].add(area)
        for command, row in commands.items():
            for endpoint in [command, *row["feedback_cases"]]:
                area = self.physical[endpoint].get("area", "")
                if area:
                    row["areas"].add(area)
            row["areas"] = sorted(row["areas"])
        return commands

    def run(self, suites, local_details=False, emit=print):
        commands = self.collect(suites)
        emit("MODE: B4.4D OPENING RELATIONSHIP REVIEW (no ROS graph / HA / writes)")
        emit("PRIVATE REFERENCES: PASS 9/9")
        emit("CONFIRMATION POLICY: REVIEW ONLY; COMMANDS DISABLED")
        if local_details:
            emit("LOCAL ONLY: verify physical actuator, feedback and area; do not share LOCAL lines.")
        for n, (target, row) in enumerate(commands.items(), 1):
            handle = f"O{n:02d}"
            area = "CONFLICT" if len(row["areas"]) > 1 else "SET" if row["areas"] else "UNASSIGNED"
            emit(f"{handle}: command_cases={','.join(row['command_cases'])} "
                 f"command_domain=switch confirmation_policy={'PASS' if row['confirmation'] else 'REVIEW'} "
                 f"area={area} feedback_candidates={len(row['feedback_cases'])} command_mode=NEEDS_OPERATOR")
            if local_details:
                emit(f"  LOCAL {handle}: command_id={json.dumps(target)} areas={json.dumps(row['areas'])}")
            for j, (feedback, cases) in enumerate(row["feedback_cases"].items(), 1):
                emit(f"  {handle}/F{j:03d}: feedback_cases={','.join(cases)} domain=binary_sensor "
                     "physical_contact=NEEDS_OPERATOR state_mapping=NEEDS_OPERATOR")
                if local_details:
                    emit(f"  LOCAL {handle}/F{j:03d}: feedback_id={json.dumps(feedback)}")
            if not row["feedback_cases"]:
                emit(f"  {handle}: FEEDBACK_NOT_IDENTIFIED")
        digest = hashlib.sha256(json.dumps(commands, ensure_ascii=True, separators=(",", ":")).encode()).hexdigest()
        emit(f"B4.4D REVIEW COMPLETE: groups={len(commands)} "
             f"feedback_candidates={sum(len(row['feedback_cases']) for row in commands.values())}; "
             "HA_READS=0; NO FILES WRITTEN")
        emit("REVIEW_ID: " + digest)
        return True
