"""Existing private YAML runner: parse-only or full read-only qualification."""
from __future__ import annotations

import argparse
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from qbo_home_interfaces.msg import HomeIntent, IntentResult
from qbo_home_interfaces.srv import ParseHomeCommand, ExecuteHomeIntent

from .private_data import private_test_files
from .reference import load_mapping, ReferenceError
from .execution_policy import (READ_ACTIONS, SENSOR_CLASSES, validate_target, fingerprint,
                               family_matches, parameter_dict, validate_parameters)
from .executor import LIGHT_SUCCESS_CODES, READ_SUCCESS_CODES, READ_FAILURE_CODES, light_state_response
from .response_builder import READ_CODES_BY_CLASS

_INTENT_TYPE = {"unknown": 0, "control": 1, "query": 2, "status": 3, "cancel": 4}
_STATUS = {"parsed": 0, "resolved": 1, "needs_clarification": 2, "rejected": 3}
_TEXT_FIELDS = {"action", "area", "device_class", "entity_id", "missing_slot", "reason_code", "warning"}
_EXPECTED_FIELDS = _TEXT_FIELDS | {
    "intent_type", "status", "parameters", "parameter_units", "risk_level", "confirmation_required",
}
# Only known parser codes are printed in a shareable report.
_REASON_CODES = frozenset({
    "TEXT_INVALID", "CANCELLED", "NEGATED_OR_EXCLUDED", "COMPOUND_OR_CONDITIONAL",
    "AREA_AMBIGUOUS", "TARGET_AMBIGUOUS", "ACTION_UNKNOWN", "ACTION_UNSPECIFIED", "QUERY_CONTROL_CONFLICT",
    "MULTIPLE_ACTIONS", "ACTION_AMBIGUOUS", "VALUE_MISSING_OR_MULTIPLE", "UNIT_MISMATCH",
    "VALUE_INVALID", "UNEXPECTED_VALUE", "UNRECOGNIZED_WORDS", "TARGET_MISSING",
    "INVALID_PARAMETERS", "TARGET_TYPE_MISSING", "TARGET_SCOPE_REQUIRED", "TARGET_NOT_FOUND_OR_CONFLICT",
    "CAPABILITY_REJECTED", "CAPABILITY_VALUE_REJECTED",
    "OPENING_COMMAND_UNVERIFIED", "OPENING_STEP_BY_STEP", "OPENING_FEEDBACK_NOT_QUALIFIED",
    "OPENING_FEEDBACK_READ_ONLY", "OPENING_CONFIRMATION_REQUIRED",
})


def _normalize_expected(raw: dict) -> dict[str, Any]:
    """Validate assertions before any ROS request, preserving historical YAML format."""
    if not isinstance(raw, dict):
        raise ReferenceError("EXPECTED_INVALID")
    result = {k: v for k, v in raw.items() if k != "note"}
    if (not result or set(result) - _EXPECTED_FIELDS
            or not any(k not in {"parameters", "parameter_units"} or v for k, v in result.items())):
        raise ReferenceError("EXPECTED_EMPTY_OR_UNKNOWN_FIELD")
    for field, names in (("intent_type", _INTENT_TYPE), ("status", _STATUS)):
        if field in result:
            value = result[field]
            if isinstance(value, str):
                value = names.get(value, -1)
            if type(value) is not int or value not in names.values():
                raise ReferenceError("EXPECTED_ENUM_INVALID")
            result[field] = value
    for field in _TEXT_FIELDS:
        if field in result and not isinstance(result[field], str):
            raise ReferenceError("EXPECTED_TEXT_INVALID")
    if "risk_level" in result and (type(result["risk_level"]) is not int
                                   or not 0 <= result["risk_level"] <= 255):
        raise ReferenceError("EXPECTED_RISK_INVALID")
    if "confirmation_required" in result and type(result["confirmation_required"]) is not bool:
        raise ReferenceError("EXPECTED_CONFIRMATION_INVALID")
    for field in ("parameters", "parameter_units"):
        if field in result:
            values = result[field]
            if not isinstance(values, dict) or not all(
                isinstance(k, str) and k and
                (isinstance(v, str) or (field == "parameters" and type(v) in (float, int)))
                for k, v in values.items()
            ):
                raise ReferenceError("EXPECTED_PARAMETERS_INVALID")
    # Historical set_position tests named the numeric slot "value".
    # Translate only that known semantic equivalence, never arbitrary keys.
    if result.get("action") == "set_position" and "parameters" in result:
        params = dict(result["parameters"])
        if "value" in params:
            if "position" in params:
                raise ReferenceError("EXPECTED_PARAMETERS_INVALID")
            params["position"] = params.pop("value")
        result["parameters"] = params
    return result


def _positive_query(expected):
    return (expected.get("intent_type") == HomeIntent.INTENT_QUERY
            and expected.get("status", HomeIntent.STATUS_RESOLVED) == HomeIntent.STATUS_RESOLVED)


def _has_target_expectation(expected):
    return bool(expected.get("entity_id") or (expected.get("area") and expected.get("device_class")))


def _validate_read(raw, expected):
    if not isinstance(raw, dict) or set(raw) - {"success", "codes"} or type(raw.get("success")) is not bool:
        raise ReferenceError("READ_EXPECTATION_INVALID")
    codes = raw.get("codes")
    allowed = READ_SUCCESS_CODES if raw["success"] else READ_FAILURE_CODES
    if not isinstance(codes, list) or not codes or any(
        not isinstance(code, str) or code not in allowed for code in codes
    ):
        raise ReferenceError("READ_CODES_INVALID")
    # Explicit, independently declared contract: not just trusting what the parser guessed.
    if (not _positive_query(expected)
            or not _has_target_expectation(expected)
            or ("action" in expected and expected["action"] not in READ_ACTIONS)
            or expected.get("confirmation_required", False) or expected.get("parameters")):
        raise ReferenceError("READ_TARGET_EXPECTATION_REQUIRED")
    return {"success": raw["success"], "codes": frozenset(codes)}


def _load_cases(path: Path):
    data = load_mapping(path)
    tests = data.get("tests")
    if not isinstance(tests, list) or not tests:
        raise ReferenceError("SUITE_EMPTY_OR_INVALID")
    cases = []
    for case in tests:
        if not isinstance(case, dict) or not isinstance(case.get("text"), str) or not case["text"].strip():
            raise ReferenceError("CASE_TEXT_INVALID")
        expected = _normalize_expected(case.get("expected"))
        read = _validate_read(case["read"], expected) if "read" in case else None
        cases.append((case["text"], expected, read))
    return cases


def _call(node, cli, request, timeout):
    """Bounded single request, no retry and no raw exception text."""
    try:
        future = cli.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            return None
        return future.result()
    except Exception:
        return None


def _call_parse(node: Node, cli, text: str):
    return _call(node, cli, ParseHomeCommand.Request(
        text=text, session_id="", resolve=True, execute=False), 10.0)


def _extract_actual(resp):
    intent = resp.intent
    return {
        "intent_type": intent.intent_type,
        "action": intent.action,
        "area": intent.target.area,
        "device_class": intent.target.device_class,
        "entity_id": intent.target.entity_id,
        "status": intent.status,
        "missing_slot": intent.missing_slot,
        "reason_code": intent.reason_code,
        "parameters": {p.name: p.value for p in intent.parameters},
        "parameter_units": {p.name: p.unit for p in intent.parameters},
        "risk_level": intent.risk_level,
        "confirmation_required": intent.confirmation_required,
        "warning": resp.result.spoken_response if (intent.confirmation_required and
                    resp.result.status == IntentResult.STATUS_NEEDS_CONFIRMATION) else "",
    }


def _compare(expected, actual):
    mismatches = []
    for field, value in expected.items():
        got = actual.get(field)
        if field == "parameters":
            # Preserve YAML numeric expectations against ROS string values;
            # check the complete mapping, including forbidden extra parameters.
            equal = {k: str(v) for k, v in value.items()} == got
        elif field == "device_class" and value == "sensor":
            # "sensor" in legacy expectations meant the HA sensor domain;
            # explicitly specialized expected classes remain exact.
            equal = got in SENSOR_CLASSES
        else:
            equal = value == got
        if not equal:
            mismatches.append((field, value, got))
    return mismatches


def _parse_contract(response):
    return (response.success and not response.result.success and not response.result.affected_entities
            and response.result.status not in (IntentResult.STATUS_SUCCESS, IntentResult.STATUS_SIMULATED)
            and response.intent.request_id and response.result.request_id == response.intent.request_id
            and fingerprint(response.result.intent) == fingerprint(response.intent))


def _read_allowed(intent, expected):
    return (_positive_query(expected) and _has_target_expectation(expected)
            and intent.intent_type == HomeIntent.INTENT_QUERY and intent.status == HomeIntent.STATUS_RESOLVED
            and intent.action in READ_ACTIONS
            and ("action" not in expected or intent.action == expected["action"])
            and ("entity_id" not in expected or intent.target.entity_id == expected["entity_id"])
            and ("area" not in expected or intent.target.area == expected["area"])
            and ("device_class" not in expected or intent.target.device_class == expected["device_class"]
                 or (expected["device_class"] == "sensor" and intent.target.device_class in SENSOR_CLASSES))
            and validate_target(intent.target.entity_id, intent.target.device_class, intent.action)
            and not intent.confirmation_required and not intent.parameters)


def _simulation_result(reply, original, expected):
    result = reply.result
    if (reply.success != result.success or result.request_id != original.request_id
            or fingerprint(result.intent) != fingerprint(original)
            or result.affected_entities or not result.spoken_response):
        return "SIMULATION_CONTRACT"
    if original.status == HomeIntent.STATUS_RESOLVED and not original.confirmation_required:
        if not (result.success and result.status == IntentResult.STATUS_SIMULATED
                and result.error_code == result.technical_message == "SIMULATED"):
            return "SIMULATION_NOT_CONFIRMED"
    else:
        status = (IntentResult.STATUS_NEEDS_CONFIRMATION if original.confirmation_required
                  else IntentResult.STATUS_NEEDS_CLARIFICATION
                  if original.status == HomeIntent.STATUS_NEEDS_CLARIFICATION
                  else IntentResult.STATUS_CANCELLED if original.intent_type == HomeIntent.INTENT_CANCEL
                  else IntentResult.STATUS_FAILED)
        if result.success or result.status != status or result.technical_message:
            return "REFUSAL_NOT_CONFIRMED"
        if "warning" in expected and result.spoken_response != expected["warning"]:
            return "WARNING_MISMATCH"
    return ""


def _read_result(response, original, expectation):
    """Check returned result and ensure the read didn't mutate a device."""
    result = response.result
    if (response.success != result.success or result.success != expectation["success"]
            or result.request_id != original.request_id
            or fingerprint(result.intent) != fingerprint(original)
            or result.affected_entities or not result.spoken_response):
        return "READ_RESULT_CONTRACT"
    if result.success:
        code = result.technical_message
        if (result.status != IntentResult.STATUS_SUCCESS or result.error_code
                or code not in expectation["codes"]
                or code not in READ_CODES_BY_CLASS.get(original.target.device_class, ())):
            return "READ_RESULT_UNEXPECTED"
        if not result.spoken_response.startswith("D'après Home Assistant, "):
            return "READ_RESPONSE_MISMATCH"
        if code in LIGHT_SUCCESS_CODES:
            state = "on" if code == "HA_LIGHT_ON" else "off"
            if result.spoken_response != light_state_response(state)[1]:
                return "READ_RESPONSE_MISMATCH"
    else:
        code = result.error_code
        if (result.status != IntentResult.STATUS_FAILED or result.technical_message
                or code not in expectation["codes"]):
            return "READ_RESULT_UNEXPECTED"
    return ""


def _run_cases(node, parse_cli, read_cli, cases, number, local_details=False):
    passed = reads = read_passed = 0
    print(f"Suite {number:02d}: {len(cases)} scénario(s)")
    for i, (text, expected, read) in enumerate(cases, 1):
        prefix = f"S{number:02d}/T{i:03d}"
        if local_details:
            print(f"  {prefix} (local) {text!r}")
        response = _call_parse(node, parse_cli, text)
        if response is None:
            print(f"  {prefix}: FAIL PARSE_NO_RESPONSE — suite interrompue")
            return passed, reads, read_passed, False
        actual = _extract_actual(response)
        mismatches = _compare(expected, actual)
        if not _parse_contract(response) or mismatches:
            fields = ",".join(field for field, _, _ in mismatches) or "PARSE_CONTRACT"
            reason = actual["reason_code"] if actual["reason_code"] in _REASON_CODES else "-"
            print(f"  {prefix}: FAIL {fields} reason={reason}")
            if local_details:
                for field, exp, got in mismatches:
                    print(f"    {field}: attendu={exp!r}, obtenu={got!r}")
            continue

        if read_cli is not None:
            intent = response.intent
            # A positive old scenario had no status assertion. In full-chain
            # mode it must actually resolve, not merely match parsed slots.
            positive = (expected.get("status", HomeIntent.STATUS_RESOLVED) == HomeIntent.STATUS_RESOLVED
                        and expected.get("intent_type") in (HomeIntent.INTENT_QUERY, HomeIntent.INTENT_CONTROL))
            if positive and intent.status != HomeIntent.STATUS_RESOLVED:
                reason = actual["reason_code"] if actual["reason_code"] in _REASON_CODES else "-"
                print(f"  {prefix}: FAIL NOT_RESOLVED reason={reason}")
                continue
            if _positive_query(expected):
                if not _read_allowed(intent, expected):
                    print(f"  {prefix}: FAIL READ_NOT_PERMITTED")
                    continue
                # Old suites need no extra read block. Explicit blocks can
                # additionally demand a precise outcome or an expected failure.
                expectation = read or {"success": True,
                                       "codes": READ_CODES_BY_CLASS.get(intent.target.device_class, frozenset())}
                reads += 1
                reply = _call(node, read_cli, ExecuteHomeIntent.Request(intent=intent, dry_run=False), 20.0)
                if reply is None:
                    print(f"  {prefix}: FAIL READ_NO_RESPONSE — suite interrompue")
                    return passed, reads, read_passed, False
                error = _read_result(reply, intent, expectation)
                if error:
                    code = reply.result.error_code
                    safe = code if code in READ_FAILURE_CODES else "-"
                    print(f"  {prefix}: FAIL {error} reason={safe}")
                    continue
                read_passed += 1
                if local_details:
                    print(f"    {reply.result.spoken_response}")
                print(f"  {prefix}: PASS PARSE + READ")
            else:
                # The only non-dry request above requires an expected positive
                # query AND a verified resolved query; all controls/refusals
                # go through the dry-run execution boundary.
                if intent.status == HomeIntent.STATUS_RESOLVED:
                    params = parameter_dict(intent.parameters)
                    if (not family_matches(intent.intent_type, intent.action)
                            or params is None or not validate_parameters(intent.action, params)
                            or not validate_target(intent.target.entity_id, intent.target.device_class, intent.action)):
                        print(f"  {prefix}: FAIL SIMULATION_NOT_PERMITTED")
                        continue
                reply = _call(node, read_cli, ExecuteHomeIntent.Request(intent=intent, dry_run=True), 20.0)
                if reply is None:
                    print(f"  {prefix}: FAIL SIMULATION_NO_RESPONSE — suite interrompue")
                    return passed, reads, read_passed, False
                error = _simulation_result(reply, intent, expected)
                if error:
                    print(f"  {prefix}: FAIL {error}")
                    continue
                if local_details:
                    print(f"    {reply.result.spoken_response}")
                print(f"  {prefix}: PASS PARSE + {'SIMULATION' if reply.result.success else 'REFUSAL'}")
        else:
            print(f"  {prefix}: PASS PARSE")
        passed += 1
    return passed, reads, read_passed, True


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", nargs="*", help="Fichiers YAML (défaut: tous les tests privés)")
    parser.add_argument("--live", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--read-only", action="store_true",
                        help="Chaîne complète : lectures des questions positives, commandes en simulation/refus")
    parser.add_argument("--diagnose", action="store_true",
                        help="Diagnostic local des scénarios et références, sans nœud ROS ni HA")
    parser.add_argument("--reference-plan", action="store_true",
                        help="B4.4A : plan local des références manquantes à partir de l'inventaire HA sauvegardé")
    parser.add_argument("--alias-review", action="store_true",
                        help="B4.4B : revue des questions historiques aux alias archivés")
    parser.add_argument("--opening-review", action="store_true",
                        help="B4.4D : revue locale des liens actionneur / retour d'état")
    parser.add_argument("--measure", action="append", metavar="CAS=GRANDEUR[,GRANDEUR]",
                        help="Grandeur explicitement choisie pour un cas archivé (répétable)")
    parser.add_argument("--snapshot", metavar="FICHIER.json",
                        help="Inventaire alternatif sous knowledge/ privé pour les revues locales")
    parser.add_argument("--local-details", action="store_true",
                        help="Afficher phrases et valeurs locales (ne pas partager ce rapport)")
    parsed, ros_args = parser.parse_known_args(args)
    if parsed.live:
        parser.error("Mode vocal désactivé pendant la qualification (aucune commande réelle).")
    if parsed.diagnose and (parsed.read_only or parsed.local_details or parsed.alias_review or ros_args):
        parser.error("--diagnose est un audit local anonymisé, sans autre mode ni argument ROS.")
    if parsed.reference_plan and (parsed.diagnose or parsed.read_only or parsed.alias_review or ros_args):
        parser.error("--reference-plan est un audit local, sans autre mode ni argument ROS.")
    if parsed.alias_review and (parsed.diagnose or parsed.reference_plan or parsed.read_only or ros_args):
        parser.error("--alias-review est un audit local, sans autre mode ni argument ROS.")
    if parsed.opening_review and (parsed.diagnose or parsed.reference_plan or parsed.alias_review
                                  or parsed.read_only or ros_args or parsed.snapshot is not None):
        parser.error("--opening-review est un audit local, sans autre mode, capture ni argument ROS.")
    if parsed.measure and not parsed.alias_review:
        parser.error("--measure nécessite --alias-review.")
    if parsed.snapshot is not None:
        if not (parsed.reference_plan or parsed.alias_review):
            parser.error("--snapshot nécessite --reference-plan ou --alias-review.")
        if Path(parsed.snapshot).name != parsed.snapshot or Path(parsed.snapshot).suffix != ".json":
            parser.error("--snapshot exige le nom d'un fichier JSON sous knowledge/ privé.")
    # Validate all suites before even creating a ROS node.
    try:
        paths = [Path(f).expanduser() for f in parsed.files] if parsed.files else private_test_files()
        suites = []
        for number, path in enumerate(paths, 1):
            try:
                suites.append(_load_cases(path))
            except ReferenceError as exc:
                print(f"SUITE {number:02d} FAIL: {exc}")
                raise SystemExit(1) from None
    except (OSError, ValueError):
        print("RUNNER FAIL: SUITES_UNAVAILABLE")
        raise SystemExit(1) from None
    if parsed.diagnose:
        from .case_diagnostics import CaseDiagnostics
        try:
            complete = CaseDiagnostics().run(suites)
        except (Exception, KeyboardInterrupt):
            print("B4.3 DIAGNOSTIC FAIL: PRIVATE_REFERENCES_OR_INTERNAL_ERROR; HA_READS=0")
            raise SystemExit(1) from None
        # Gaps are findings, not failures to produce the diagnostic itself.
        raise SystemExit(0 if complete else 1)
    if parsed.reference_plan:
        from .reference_plan import ReferencePlan
        try:
            complete = ReferencePlan(snapshot=parsed.snapshot or "ha_entities.json").run(
                suites, local_details=parsed.local_details)
        except (Exception, KeyboardInterrupt):
            print("B4.4A STOP: PRIVATE_REFERENCES_OR_INTERNAL_ERROR; NO FILES WRITTEN")
            raise SystemExit(1) from None
        raise SystemExit(0 if complete else 1)
    if parsed.opening_review:
        from .opening_review import OpeningReview
        try:
            complete = OpeningReview().run(suites, local_details=parsed.local_details)
        except (Exception, KeyboardInterrupt):
            print("B4.4D STOP: PRIVATE_REFERENCES_OR_REVIEW_ERROR; NO FILES WRITTEN")
            raise SystemExit(1) from None
        raise SystemExit(0 if complete else 1)
    if parsed.alias_review:
        from .alias_review import AliasReview, parse_specs
        try:
            complete = AliasReview(snapshot=parsed.snapshot or "ha_entities.json").run(
                suites, profiles=parse_specs(parsed.measure), local_details=parsed.local_details)
        except (Exception, KeyboardInterrupt):
            print("B4.4B STOP: PRIVATE_REFERENCES_OR_REVIEW_ERROR; NO FILES WRITTEN")
            raise SystemExit(1) from None
        raise SystemExit(0 if complete else 1)
    count = sum(len(cases) for cases in suites)
    declared = sum(_positive_query(expected) for cases in suites for _, expected, _ in cases)
    if parsed.local_details:
        print("MODE LOCAL : ne pas partager ces détails privés.")
    print("MODE:", "FULL CHAIN: READS / SIMULATIONS / REFUSALS (no writes)" if parsed.read_only else "PARSE ONLY (no HA call)")

    rclpy.init(args=ros_args)
    node = None
    passed = attempted_reads = read_passed = 0
    completed = False
    try:
        node = Node("home_intent_test_runner")
        parse_cli = node.create_client(ParseHomeCommand, "/home_intent/parse")
        if not parse_cli.wait_for_service(timeout_sec=5.0):
            print("RUNNER FAIL: PARSE_SERVICE_UNAVAILABLE")
            raise SystemExit(1)
        read_cli = None
        if parsed.read_only:
            read_cli = node.create_client(ExecuteHomeIntent, "/home_intent/execute")
            if not read_cli.wait_for_service(timeout_sec=5.0):
                print("RUNNER FAIL: EXECUTE_SERVICE_UNAVAILABLE")
                raise SystemExit(1)
        for number, cases in enumerate(suites, 1):
            p, r, ok, completed = _run_cases(node, parse_cli, read_cli, cases, number, parsed.local_details)
            passed += p
            attempted_reads += r
            read_passed += ok
            if not completed:
                break
    except KeyboardInterrupt:
        print("RUNNER STOP: INTERRUPTED")
    finally:
        try:
            if node is not None:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
    success = completed and passed == count and (not parsed.read_only or read_passed == declared)
    print(f"YAML {'PASS' if success else 'FAIL'}: {passed}/{count}")
    if parsed.read_only:
        print(f"READS: {read_passed}/{declared} passed; attempted={attempted_reads}")
    raise SystemExit(0 if success else 1)


if __name__ == "__main__":
    main()
