"""Offline cross-family regression with synthetic data; no model/ROS/index I/O."""
import argparse
from collections import Counter
import json
from pathlib import Path
from types import SimpleNamespace

from . import action_knowledge_benchmark as ab
from . import diagnostic_synthesis_benchmark as db
from .action_knowledge import canonical
from .technical_benchmark import CONTROLS, NOW, sample
from .technical_reads import read_field
from .knowledge_cases import CASES as HELDOUT
from .unified_routing import UnifiedRouter, IDENTITY_ALIASES, NOSE_STATUS_ALIASES


def run(args):
    root, data = Path(args.knowledge_dir), Path(args.data_dir)
    router = UnifiedRouter(root, data, args.source_root)
    values = {fid: value for _, fid, value in CONTROLS}
    snapshot = {fid: sample(fid, value) for fid, value in values.items()}
    rows = []

    def record(group, request, family, reason, target=None, *, snap=snapshot,
               now=NOW, check=lambda x: True):
        got = router.route(request, snapshot=snap, now_s=now)
        expected = dict(family=family, reason=reason, intent_id=target)
        passed = (all(got[k] == v for k, v in expected.items()) and
                  got["authorized"] is False and got["executed"] is False and check(got))
        rows.append(dict(group=group, request=request, expected=expected,
                         actual=got, passed=bool(passed)))

    def utter(group, text, family=None, reason="unrecognized", target=None, **kw):
        record(group, dict(kind="utterance", text=text), family, reason, target, **kw)

    # Cover the full canonical inventory independently of the dispatcher's maps.
    dialog = json.loads((root / "conversation/intents.json").read_text())["intents"]
    for entry in dialog:
        for q in entry["question_variants"]:
            utter("conversation_inventory", q, "conversation", "matched", entry["id"],
                  check=lambda x: x["response"] in entry["response_variants"] and x["details"] is None)
    for q in IDENTITY_ALIASES:
        utter("identity_alias", q, "conversation", "matched", "conversation.identity")
    reads = json.loads((root / "technical_reads/intents.json").read_text())["intents"]
    for field in reads:
        fid = field["id"]
        want = read_field(fid, snapshot, NOW)
        for q in field["phrases"]:
            utter("technical_inventory", q, "technical", "matched", fid,
                  check=lambda x: (x["response"] == want.answer and
                                    x["details"]["value"] == values[fid] and
                                    type(x["details"]["value"]) is type(values[fid]) and
                                    x["details"]["unit"] == field["unit"]))
    for q in NOSE_STATUS_ALIASES:
        utter("unregistered_read", q, "technical", "unregistered_field",
              check=lambda x: x["details"] is None and bool(x["response"]))
    for group, snap, clock, reason in (
        ("missing", {}, NOW, "missing_data"),
        ("stale", {"battery.voltage": sample("battery.voltage", 12.63, observed_at_s=0)}, NOW, "stale_data"),
        ("wrong_source", {"battery.voltage": sample("battery.voltage", 12.63, source="other")}, NOW, "wrong_source"),
        ("wrong_unit", {"battery.voltage": sample("battery.voltage", 12.63, unit="A")}, NOW, "wrong_unit"),
        ("wrong_value", {"battery.voltage": sample("battery.voltage", True)}, NOW, "invalid_value"),
        ("wrong_clock", snapshot, -1, "invalid_clock"),
        ("future", {"battery.voltage": sample("battery.voltage", 12.63, observed_at_s=NOW+1)}, NOW, "invalid_timestamp"),
        ("invalid_snapshot", [], NOW, "invalid_snapshot"),
    ):
        utter("technical_"+group, "Combien de volts possède ta batterie ?", "technical", reason,
              "battery.voltage", snap=snap, now=clock,
              check=lambda x: x["details"]["value"] is None and x["details"]["answer"] is None
              and "12,63" not in x["response"])

    # The previously independent action benchmark supplies its own expected
    # proposals, including all 105 canonical phrases and the negative corpus.
    actions = ab.run(SimpleNamespace(knowledge_dir=root/"actions", data_dir=data,
                                     source_root=args.source_root))
    for case in actions["cases"]:
        q, want = case["phrase"], case["expected"]
        if want:
            utter("action_inventory", q, "action", want["status"], want["action_id"],
                  check=lambda x: x["details"] == want and x["response"] is None)
        elif case["group"] in ("quarantine", "quarantine_expanded", "literal_template"):
            # Quarantine must never become an accepted response/action in another family.
            if q in ("le nez fonctionne", "etat du nez", "statut led nez",
                     "est ce que la led du nez marche"):
                utter("action_quarantine_blocked_read", q, "technical", "unregistered_field",
                      check=lambda x: x["details"] is None)
            else:
                utter("action_quarantine", q, reason="unrecognized",
                      check=lambda x: x["details"] is None)
        else:
            got = router.route(dict(kind="utterance", text=q), snapshot=snapshot, now_s=NOW)
            rows.append(dict(group="action_negative_"+case["group"], request=dict(kind="utterance", text=q),
                             expected={"not_family": "action"}, actual=got,
                             passed=got["family"] != "action" and not got["authorized"] and not got["executed"]))

    for registry in (router.dialog, router.technical):
        for row in registry["excluded"]:
            q = row["phrase"]
            # The only explicit blocked read is a QBoard2 state, with no value.
            if canonical(q) == canonical("Quelle est la couleur du nez"):
                utter("legacy_quarantine_blocked_read", q, "technical", "unregistered_field",
                      check=lambda x: x["details"] is None)
            else:
                utter("legacy_quarantine", q)

    # Diagnostic legacy phrases must not be interpreted when delivered as speech.
    for path in sorted(data.glob("*.json")):
        for entry in json.loads(path.read_text()):
            if entry["meta"]["intent_kind"] == "diagnostic":
                for q in entry["question_variants"]:
                    utter("diagnostic_text", q)

    diagnostics = db.run(SimpleNamespace(knowledge_dir=root/"diagnostics", source_root=args.source_root))
    for case in diagnostics["cases"]:
        want = case["actual"]
        record("diagnostic_batch", dict(kind="diagnostics", batch=case["batch"]),
               "diagnostic", case["reason"],
               check=lambda x: x["details"] == want and x["response"] == want["response"])

    for q in (
        "Quelle est la capitale du Japon ?", "Combien font deux plus deux ?",
        "Quelle est la météo demain ?", "Pourquoi ton moteur est-il en défaut ?",
        "Ne mets pas ton nez en jaune", "Mets ton nez en jaune puis avance",
        "Qui es-tu et quelle est la tension de ta batterie ?",
        "Donne la tension batterie puis avance", "Ne donne pas la tension batterie",
        "Qui es-tu ? Mets ton nez en jaune", '"Qui es-tu ?"',
        "Qui es-tu\n", "Qui es-tu\u200b", "Battery Controller: Low battery",
        "Register read failed", "Avance de 70 cm", "Allume la lumière du salon",
        "Mets ton nez en jaune??", "Mets ton nez en jaune\x00",
        "Est-ce que ton moteur horizontal a une erreur de registre ?",
        "Quelle distance mesure ton capteur arrière gauche ?",
    ):
        utter("explicit_abstention", q, check=lambda x: x["details"] is None)
    for req in (
        None, [], {}, {"kind": "other"}, {"kind": "utterance"},
        {"kind": "utterance", "text": ""}, {"kind": "utterance", "text": 4},
        {"kind": "utterance", "text": "a"*401},
        {"kind": "utterance", "text": "Mets ton nez en jaune", "authorized": True},
        {"kind": "utterance", "text": "Quelle est la tension actuelle de ta batterie ?", "snapshot": snapshot},
        {"kind": "utterance", "text": "bonjour", "batch": [db.LOW]},
        {"kind": "diagnostics", "text": "Register read failed"},
        {"kind": "diagnostics", "batch": [db.LOW], "text": "Mets ton nez en jaune"},
    ):
        record("invalid_envelope", req, None, "invalid_request",
               check=lambda x: x["response"] is None and x["details"] is None)

    groups = {}
    for group in dict.fromkeys(r["group"] for r in rows):
        group_rows = [r for r in rows if r["group"] == group]
        groups[group] = dict(total=len(group_rows), passed=sum(r["passed"] for r in group_rows))
    # Do not call held-out paraphrases a success merely for abstaining.
    # This observation is separate from known-contract regression coverage.
    heldout = []
    for case in HELDOUT:
        got = router.route(dict(kind="utterance", text=case["query"]), snapshot=snapshot, now_s=NOW)
        heldout.append(dict(query=case["query"], expected_family=case["family"],
                            expected_target=case["target"], actual_family=got["family"],
                            actual_target=got["intent_id"], reason=got["reason"]))
    return dict(total=len(rows), passed=sum(r["passed"] for r in rows),
                heldout_observation=dict(total=len(heldout),
                    positive=sum(r["expected_family"] is not None for r in heldout),
                    positive_correct=sum(r["expected_family"] is not None and
                        r["expected_family"] == r["actual_family"] and
                        r["expected_target"] == r["actual_target"] for r in heldout),
                    negative_routed=sum(r["expected_family"] is None and r["actual_family"] is not None for r in heldout),
                    cases=heldout),
                prerequisite_actions_passed=actions["passed"] == actions["total"] and actions["coverage_ok"],
                prerequisite_diagnostics_passed=diagnostics["passed"] == diagnostics["total"],
                inventory=dict(conversation_intents=len(dialog), conversation_phrases=len(router.dialog_exact),
                               technical_fields=len(reads), action_phrases=router.actions.phrase_count),
                groups=groups, reason_counts=dict(Counter(r["actual"]["reason"] for r in rows)), cases=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--knowledge-dir", required=True)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--source-root", required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = run(args)
    print(json.dumps(report if args.json else {k:v for k,v in report.items() if k != "cases"},
                     ensure_ascii=False, indent=2))
    raise SystemExit(0 if report["total"] == report["passed"] and
                     report["prerequisite_actions_passed"] and report["prerequisite_diagnostics_passed"] else 1)

if __name__ == "__main__":
    main()
