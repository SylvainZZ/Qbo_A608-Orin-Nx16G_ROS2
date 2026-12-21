"""Offline regression for the candidate action registry, never executes an action."""
import argparse
import json
from pathlib import Path
from .action_knowledge import ActionKnowledge, ActionProposal, COLORS, SET_COLOR, TEST_LEDS, canonical

POSITIVE = (
    ("Mets ton nez en JAUNE !", SET_COLOR, "yellow"), # punctuation is tested separately
    ("Peux-tu mettre ton nez en bleu ?", SET_COLOR, "blue"),
    ("ÉTEINS ton nez", SET_COLOR, "off"),
    ("mets ton nez en rouge s’il te plaît", SET_COLOR, "red"),
    ("Peux-tu tester les LEDs de ton nez ?", TEST_LEDS, None),
    ("fais le test des leds du nez", TEST_LEDS, None),
)
NEGATIVE = (
    "Ne mets pas ton nez en jaune", "mets ton nez en jaune et tourne à gauche",
    "si je te le demande mets ton nez en jaune", "mets ton nez en jaune si possible",
    "mets ton nez en jaune ou rouge", "mets ton nez en jaune puis en bleu",
    "mets ton nez en jaune; éteins ton nez", "mets ton nez en jaune\néteins ton nez",
    "il a dit mets ton nez en jaune", '"mets ton nez en jaune"',
    "comment mettre ton nez en jaune", "ton nez est jaune",
    "est-ce que ton nez fonctionne correctement", "quelle est la couleur du nez",
    "vérifie les leds du nez", "teste les leds", "ne teste pas les leds de ton nez",
    "mets ton nez en orange", "mets ton nez en {color}", "mets le nez au code 7",
    "mets le nez au code -1", "mets le nez au code 256", "mets ton nez en 5",
    "mets ton nez en jaune??", "mets ton nez en jaune / bleu",
    "avance de 70 cm", "tourne sur toi-même", "allume la lumière du salon",
    "quelle est la tension de ta batterie", "quelle est la capitale du Japon",
    "mets ton nez en jaune\x00", "mets ton nez en jaune\u200b",
    "remets le nez comme avant", "clignote le nez", "choisis une couleur pour le nez",
    "", None, 42,
)


def additional_positive():
    # Independently enumerated natural-language additions, not generated
    # from the registry under test.
    for pattern in ("mets ton nez en {}", "peux tu mettre ton nez en {}",
                    "allume ton nez en {}", "mets ton nez en {} s il te plait",
                    "passe ton nez en {}"):
        for label, color in (("rouge", "red"), ("bleu", "blue"),
                             ("violet", "violet"), ("vert", "green"),
                             ("jaune", "yellow"), ("magenta", "magenta"),
                             ("blanc", "white")):
            yield pattern.format(label), ActionProposal(SET_COLOR, color)
    for phrase in ("coupe la lumiere de ton nez", "peux tu eteindre ton nez"):
        yield phrase, ActionProposal(SET_COLOR, "off")
    for phrase in ("lance le test des leds de ton nez", "teste les leds de ton nez"):
        yield phrase, ActionProposal(TEST_LEDS)


def run(args):
    r = ActionKnowledge(args.knowledge_dir)
    r.verify_sources(args.source_root)
    ledger = r.verify_migration(args.data_dir)
    results = []
    def record(group, phrase, expected):
        p = r.resolve(phrase)
        actual = p.as_dict() if p else None
        want = expected.as_dict() if expected else None
        results.append(dict(group=group, phrase=phrase, expected=want,
                            actual=actual, passed=want == actual))
    for phrase, target, color in POSITIVE:
        record("explicit_positive", phrase, ActionProposal(target, color))
    for phrase in NEGATIVE:
        record("explicit_negative", phrase, None)
    for entry in ledger:
        phrase, target, args_ = entry["phrase"], entry["target"], entry["arguments"]
        if not target:
            record("quarantine", phrase, None)
            if "{color}" in phrase:
                for label in COLORS.values():
                    record("quarantine_expanded", phrase.replace("{color}", label), None)
            if "{color_code}" in phrase:
                for code in range(8):
                    record("quarantine_expanded", phrase.replace("{color_code}", str(code)), None)
        elif args_.get("color") == "{color}":
            for color, label in COLORS.items():
                if color != "off":
                    record("mapped_template", phrase.replace("{color}", label), ActionProposal(target, color))
            record("literal_template", phrase, None)
        else:
            record("mapped_fixed", phrase, ActionProposal(target, args_.get("color")))
    for file in sorted(Path(args.data_dir).glob("*.json")):
        for row in json.loads(file.read_text(encoding="utf-8")):
            if row.get("meta", {}).get("intent_kind") not in {"set", "test", "command"}:
                for phrase in row["question_variants"]:
                    record("other_family", phrase, None)
    covered = {canonical(x["phrase"]) for x in results if x["expected"] is not None}
    for phrase, proposal in additional_positive():
        key = canonical(phrase)
        if key not in covered:
            record("additional_positive", phrase, proposal)
            covered.add(key)
    verified = {canonical(x["phrase"]) for x in results
                if x["expected"] is not None and x["passed"]}
    # Inspect the registry inventory, not its decisions, for coverage.
    inventory = set(r._phrases)
    coverage_ok = verified == inventory
    return dict(coverage_ok=coverage_ok, covered_phrases=len(verified),
                missing_phrases=sorted(inventory - verified),
                unexpected_phrases=sorted(verified - inventory),
                total=len(results), passed=sum(x["passed"] for x in results),
                old_variants=len(ledger), mapped=sum(bool(e["target"]) for e in ledger),
                quarantined=sum(not e["target"] for e in ledger), phrase_count=r.phrase_count,
                cases=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("knowledge-dir", "data-dir", "source-root"):
        parser.add_argument("--"+name, required=True)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = run(args)
    print(json.dumps(report if args.json else {k:v for k,v in report.items() if k != "cases"},
                     ensure_ascii=False, indent=2))
    raise SystemExit(0 if report["total"] == report["passed"] and report["coverage_ok"] else 1)

if __name__ == "__main__":
    main()
