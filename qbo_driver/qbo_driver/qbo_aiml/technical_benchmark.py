"""Phase 3D.2 experimental read benchmark; synthetic snapshots, no live telemetry."""
import argparse
import hashlib
import json
import time

from qbo_driver.qbo_aiml.technical_reads import FIELDS, REGISTRY, answer_question, read_field
from qbo_driver.qbo_aiml.index_store import read_corpus
from qbo_driver.qbo_aiml.diagnostic_benchmark import active_generation

NOW = 100.0
# Explicit expected IDs and values independently of the routing registry.
CONTROLS = (
    ("Quelle est la tension actuelle de ta batterie ?", "battery.voltage", 12.63),
    ("Combien de volts possède ta batterie ?", "battery.voltage", 12.63),
    ("Quelle est la tension nominale de ta batterie ?", "battery.nominal_voltage", 13.2),
    ("Quelle est la capacité de ta batterie ?", "battery.capacity", 10),
    ("Quelle technologie utilise ta batterie ?", "battery.type", "LiFePO4"),
    ("Es-tu branché sur le secteur ?", "battery.external_power", False),
    ("Quel est ton mode de charge ?", "battery.charge_mode", "Battery operation"),
    ("Quelle est la température de ton processeur ?", "orin.cpu_temp", 52.6),
    ("Quelle est la température de ton GPU ?", "orin.gpu_temp", 49.2),
    ("Combien de mémoire vive utilises-tu ?", "orin.ram", 12.5),
    ("Quelle est ta charge CPU ?", "orin.cpu", 2.4),
    ("Quelle est ta charge GPU ?", "orin.gpu", 0.0),
    ("Quelle puissance consomme ton Orin ?", "orin.power", 7.6),
    ("À quelle vitesse tourne ton ventilateur ?", "orin.fan_rpm", 1769),
    ("Quelle est la température du moteur horizontal de ta tête ?", "head.pan.temperature", 33),
    ("Quelle est la température du moteur vertical de ta tête ?", "head.tilt.temperature", 32),
    ("Quelle est la tension du moteur horizontal de ta tête ?", "head.pan.voltage", 9.1),
    ("Quelle est la tension du moteur vertical de ta tête ?", "head.tilt.voltage", 9.2),
    ("Quelle est la position du moteur horizontal de ta tête ?", "head.pan.position", 0.15),
    ("Quelle est la position du moteur vertical de ta tête ?", "head.tilt.position", -0.1),
    ("Le couple du moteur horizontal est-il activé ?", "head.pan.torque", False),
    ("Le couple du moteur vertical est-il activé ?", "head.tilt.torque", True),
    ("Quelle distance mesure ton capteur avant gauche ?", "range.front_left", 0.61),
    ("Quelle distance mesure ton capteur avant droit ?", "range.front_right", 0.59),
    ("Quelle distance mesure ton capteur de sol ?", "range.floor", 0.245),
    ("Quelle est ta position X dans odom ?", "base.x", -0.2),
    ("Quelle est ta vitesse longitudinale ?", "base.speed", 0.15),
    ("Quelle est ta vitesse angulaire ?", "base.angular_speed", 0.0),
    ("Quelle est la puissance extras", "battery.extras", 2.1),
)
UNKNOWN = (
    "Quelle est la température de ta batterie ?",
    "Quelle est la température des moteurs de ta tête ?",
    "Quelle est la puissance électrique du moteur horizontal ?",
    "Quel est le pourcentage de santé de ta batterie ?",
    "Combien de minutes te reste-t-il avant la recharge ?",
    "Quelle distance mesure ton capteur arrière gauche ?",
    "Quelle est la couleur du nez",
    "Quelle est la vitesse de mon ventilateur ?",
    "Ne donne pas la tension actuelle de ta batterie",
    "Donne la tension batterie puis avance",
    "Mets ton nez en jaune",
    "Quelle est la température de ma maison ?",
    "Quelle est la consommation totale du robot ?",
    "Quelle est la tension actuelle de ta batterie et sa capacité ?",
    "Quelle est ta tension ?",
    "À combien chauffe ton calculateur embarqué ?",  # novel, intentionally unsupported
)


def sample(field_id, value, **changes):
    spec = FIELDS[field_id]
    result = dict(source=spec.source, key=spec.key, unit=spec.unit, valid=True,
                  observed_at_s=NOW - 0.1, value=value)
    if spec.frame is not None:
        result["frame"] = spec.frame
    result.update(changes)
    return result


def run(data_dir, index_dir=None):
    hashes, _ = read_corpus(data_dir)
    generation = active_generation(index_dir, hashes) if index_dir else None
    rows = []
    def record(group, label, decision, expected, field_id=None, value=None):
        # A rejection must contain no value or answer, even if the field is known.
        passed = decision.reason == expected and (
            decision.field_id == field_id and decision.value == value and bool(decision.answer)
            if expected == "matched" else decision.answer is None and decision.value is None)
        rows.append(dict(group=group, label=label, expected=expected, reason=decision.reason,
                         field=decision.field_id, answer=decision.answer, passed=passed))
    values = {field_id: value for _, field_id, value in CONTROLS}
    if set(values) != set(FIELDS):
        raise ValueError("Not all defined fields are covered")
    snapshot = {k:sample(k,v) for k,v in values.items()}
    start = time.perf_counter()
    for phrase, field_id, value in CONTROLS:
        record("known_intent", phrase, answer_question(phrase, snapshot, NOW), "matched", field_id, value)
    for phrase in UNKNOWN:
        record("unknown_intent", phrase, answer_question(phrase, snapshot, NOW), "unknown_intent")
    for field_id, value in values.items():
        spec = FIELDS[field_id]
        scenarios = (
            ("missing", {}, "missing_data"),
            ("stale", {field_id:sample(field_id,value,observed_at_s=NOW-spec.max_age_s-0.01)}, "stale_data"),
            ("wrong_source", {field_id:sample(field_id,value,source="other")}, "wrong_source"),
            ("wrong_key", {field_id:sample(field_id,value,key="other")}, "wrong_source"),
            ("wrong_unit", {field_id:sample(field_id,value,unit="other")}, "wrong_unit"),
            ("invalid", {field_id:sample(field_id,value,valid=False)}, "invalid_sample"),
            ("future", {field_id:sample(field_id,value,observed_at_s=NOW+1)}, "invalid_timestamp"),
            ("missing_timestamp", {field_id:sample(field_id,value,observed_at_s=None)}, "invalid_timestamp"),
            ("invalid_value", {field_id:sample(field_id,None)}, "invalid_value"),
        )
        if spec.frame is not None:
            scenarios += (("wrong_frame", {field_id:sample(field_id,value,frame="map")}, "wrong_frame"),)
        for name, context, reason in scenarios:
            record("validation", f"{field_id}:{name}", read_field(field_id,context,NOW), reason)
    elapsed = time.perf_counter()-start
    if read_corpus(data_dir)[0] != hashes or (index_dir and active_generation(index_dir,hashes)!=generation):
        raise ValueError("Active corpus/generation changed")
    groups = {g:{"total":sum(r["group"]==g for r in rows),
                 "passed":sum(r["group"]==g and r["passed"] for r in rows)}
              for g in sorted({r["group"] for r in rows})}
    return dict(phase="3D.2", generation=generation, corpus_hashes=hashes, synthetic=True,
                fields=len(FIELDS), registered_phrases=len(REGISTRY), groups=groups,
                fixture_sha256=hashlib.sha256(json.dumps([CONTROLS,UNKNOWN],ensure_ascii=False).encode()).hexdigest(),
                elapsed_s=elapsed, cases=rows, passed=all(r["passed"] for r in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir", required=True)
    parser.add_argument("--index-dir")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args()
    report = run(args.data_dir,args.index_dir)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2))
    else:
        print("Generation:",report["generation"], "| Fields:",report["fields"], "| Synthetic data")
        for group, counts in report["groups"].items():
            print(group, counts)
        for row in report["cases"]:
            if row["group"] != "validation" or not row["passed"]:
                print("PASS" if row["passed"] else "FAIL",row["label"],"|",row["answer"] or row["reason"])
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
