"""Deterministic, model-free benchmark of the candidate diagnostic reference."""
import argparse
import json
from qbo_driver.qbo_aiml.diagnostic_knowledge import DiagnosticKnowledge, LEVELS


def run(args):
    registry = DiagnosticKnowledge(args.knowledge_dir)
    registry.verify_sources(args.source_root)
    migration = registry.verify_migration(args.knowledge_dir, args.data_dir)
    results = []
    def check(label, key, severity, event, expected, variant=0):
        result = registry.resolve(key, severity, event, variant)
        results.append(dict(case=label, key=key, severity=severity, message=event,
                            expected=expected, actual=result.intent_id, reason=result.reason,
                            response=result.response, passed=result.intent_id == expected and
                            (bool(result.response) if expected else result.response is None)))
    for identity, item in registry.items.items():
        source, event = item["source"], item["event"]
        for name in source["status_names"]:
            key = source["hardware_id"] + "|" + name
            level, message = event["severity"], event["message"]
            for index in range(len(item["response_variants"])):
                check("exact", key, level, message, identity, index)
            check("normalized", key.upper(), level.upper(), message.upper(), identity)
            for other in LEVELS:
                if other != level:
                    # LCD has a genuine identical message at two severities.
                    known = {("diagnostic.lcd.startup_ok", "error"): "diagnostic.lcd.inconsistent",
                             ("diagnostic.lcd.inconsistent", "ok"): "diagnostic.lcd.startup_ok"}.get((identity, other))
                    check("other_severity", key, other, message, known)
            check("wrong_hardware", "invalid|" + name, level, message, None)
            check("wrong_status", source["hardware_id"] + "|invalid", level, message, None)
            check("extended_message", key, level, message + "; unknown event", None)
            check("invalid_variant", key, level, message, None, -1)
    for key, level, message in [
        ("qbo_dynamixel|qbo_dynamixel: head_pan_joint","warn","High power consumption"),
        ("Qboard_4|imu_ctrl: IMU Status","error","Gyroscope missing"),
        ("Qboard_5|mouth_ctrl: Mouth Status","warn","Mouth controller test failed"),
        ("orin-nx-16g|OrinA608Diag_node: A608 Network","warn","No network or no internet access"),
        ("orin-nx-16g|OrinA608Diag_node: A608 Power","error","High power: 42.0"),
        ("reSpeaker_XVF3800|qbo_listen","error","Configured microphone unavailable"),
        ("Qboard_3|Battery Controller","warn","Battery Controller: Low battery"),
        ("Qboard_3|battery_ctrl: Battery Status","warn","Battery Controller: Low battery?")]:
        check("unsupported_legacy_or_dynamic", key, level, message, None)
    return dict(intents=len(registry.items), routes=len(registry.lookup), migration=migration,
                total=len(results), passed=sum(r["passed"] for r in results), cases=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--source-root", required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = run(args)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print({k: v for k,v in report.items() if k != "cases"})
    raise SystemExit(0 if report["passed"] == report["total"] else 1)

if __name__ == "__main__":
    main()
