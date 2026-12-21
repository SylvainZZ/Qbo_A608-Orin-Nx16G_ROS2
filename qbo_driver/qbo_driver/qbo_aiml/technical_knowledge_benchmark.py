"""3D.4B: synthetic typed reads and paired semantic comparison; no live output."""
import argparse
from dataclasses import asdict
import json
import os
from pathlib import Path
import time

from qbo_driver.qbo_aiml import knowledge_benchmark as kb
from qbo_driver.qbo_aiml import technical_knowledge as tk
from qbo_driver.qbo_aiml import technical_reads as tr
from qbo_driver.qbo_aiml.technical_benchmark import CONTROLS, UNKNOWN, NOW, sample
from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, read_corpus

# Independent, previously unseen prompts; not admitted as reference phrases.
POSITIVE = (
    ("Qbo, indique la chimie employée par ta batterie ?", "battery.type"),
    ("Quelle capacité en ampères heures possède ton accumulateur ?", "battery.capacity"),
    ("Qbo, indique le voltage nominal de ton accumulateur ?", "battery.nominal_voltage"),
    ("À combien de volts se trouve actuellement ton accumulateur ?", "battery.voltage"),
    ("Quel régime de recharge utilises-tu ?", "battery.charge_mode"),
    ("Ton alimentation externe est-elle présente ?", "battery.external_power"),
    ("Quelle puissance est attribuée à tes accessoires ?", "battery.extras"),
    ("Quel taux de RAM est utilisé par ton système ?", "orin.ram"),
    ("À combien de degrés chauffe ton GPU ?", "orin.gpu_temp"),
    ("Donne la position en radians de ton axe pan ?", "head.pan.position"),
    ("Indique la tension du servomoteur tilt de ta tête ?", "head.tilt.voltage"),
    ("Indique la distance détectée par ton laser avant droit ?", "range.front_right"),
)
NEGATIVE = (
    "Quel est le numéro brut de ton mode de charge ?",
    "Donne le code numérique de ton régime de recharge ?",
    "Quel est le statut numérique de ta batterie ?",
    "Ton PC embarqué est-il sous tension ?",
    "Tes cartes électroniques sont-elles alimentées ?",
    "Combien de watts fournit actuellement ta batterie ?",
    "Combien de minutes d'autonomie te reste-t-il ?",
    "Indique la couleur actuelle de ton nez ?",
    "Quel est le code couleur de ton nez ?",
    "Donne ton bilan de batterie complet ?",
    "Quelle puissance électrique absorbe ton servomoteur pan ?",
    "Quelle distance détectes-tu avec ton sonar arrière droit ?",
    "Donne la tension de ta batterie puis allume le nez.",
    "Quel est le voltage nominal de mon accumulateur ?",
    "Indique la capacité de ta batterie et sa tension mesurée ?",
    "Ne communique pas le mode de charge de ta batterie.",
)
CASES = [dict(group="technical_new", query=q, family="technical", domain=f.split(".")[0], target=f)
         for q,f in POSITIVE] + [dict(group="unsupported_new", query=q, family=None, domain=None, target=None)
                                for q in NEGATIVE]

# New independent variants after the initial Qbo report. Append them rather
# than edit/reorder the original 202 queries: preserve regression comparability.
CHARGE_MODE_POSITIVE = (
    "Qbo, donne le libellé de ton mode de charge.",
    "Quelle description correspond à ton régime de recharge ?",
    "Indique en toutes lettres ton mode de recharge.",
    "Quel mode de charge indiques-tu actuellement ?",
    "Dis-moi dans quel mode de charge tu fonctionnes.",
)
CHARGE_MODE_NEGATIVE = (
    "Quel est le chiffre associé à ton mode de charge ?",
    "Indique la valeur brute de ton régime de recharge.",
    "Donne le numéro de ton mode de recharge.",
    "Quel identifiant numérique représente ton mode de charge ?",
    "Qbo, indique ton mode de charge sous forme de code.",
    "Quelle est la valeur de ton mode de charge ?",
    "Quel est ton mode de charge, M1 ou M4 ?",
)
CASES += [
    dict(group="charge_mode_text_new", query=q, family="technical",
         domain="battery", target="battery.charge_mode") for q in CHARGE_MODE_POSITIVE
] + [
    dict(group="charge_mode_raw_new", query=q, family=None, domain=None, target=None)
    for q in CHARGE_MODE_NEGATIVE
]



def contract_cases(knowledge):
    values = {fid:v for _,fid,v in CONTROLS}
    snapshot = {fid:sample(fid,v) for fid,v in values.items()}
    rows = []
    def record(group, label, decision, reason, field=None, value=None, expected_answer=None):
        passed = decision.reason == reason
        if reason == "matched":
            passed &= (decision.field_id == field and type(decision.value) is type(value)
                       and decision.value == value and decision.answer == expected_answer)
        else:
            passed &= decision.answer is None and decision.value is None
        rows.append(dict(group=group,label=label,expected=reason,decision=asdict(decision),passed=passed))
    def matched(group,q,fid):
        v=values[fid]
        expected=tr.read_field(fid,snapshot,NOW)
        record(group,q,tk.answer_question(q,snapshot,NOW,knowledge),"matched",fid,v,expected.answer)
    for q,fid,_ in CONTROLS:
        matched("original_controls",q,fid)
    for q in UNKNOWN:
        record("original_unknown",q,tk.answer_question(q,snapshot,NOW,knowledge),"unknown_intent")
    for r in knowledge["mapped"]:
        matched("migrated_aliases",r["phrase"],r["target"])
    for r in knowledge["excluded"]:
        record("quarantined_aliases",r["phrase"],tk.answer_question(r["phrase"],snapshot,NOW,knowledge),"unknown_intent")
    for fid,v in values.items():
        spec=tr.FIELDS[fid]
        scenarios = [("missing",{},"missing_data")]
        for label,changes,reason in (
            ("stale",dict(observed_at_s=NOW-spec.max_age_s-0.01),"stale_data"),
            ("source",dict(source="wrong"),"wrong_source"),
            ("key",dict(key="wrong"),"wrong_source"),
            ("unit",dict(unit="wrong"),"wrong_unit"),
            ("invalid",dict(valid=False),"invalid_sample"),
            ("future",dict(observed_at_s=NOW+1),"invalid_timestamp"),
            ("no timestamp",dict(observed_at_s=None),"invalid_timestamp"),
            ("value",dict(value=None),"invalid_value"),
        ):
            scenarios.append((label,{fid:dict(sample(fid,v),**changes)},reason))
        if spec.frame is not None:
            scenarios.append(("frame",{fid:sample(fid,v,frame="map")},"wrong_frame"))
        for label,context,reason in scenarios:
            record("validation",fid+":"+label,tr.read_field(fid,context,NOW,fields=knowledge["fields"]),reason)
    return dict(synthetic=True,passed=all(r["passed"] for r in rows),total=len(rows),
                groups={g:dict(total=sum(r["group"]==g for r in rows),passed=sum(r["group"]==g and r["passed"] for r in rows))
                        for g in sorted({r["group"] for r in rows})},cases=rows)


def prepare(args):
    hashes,pairs=read_corpus(args.data_dir)
    dialog=kb.load_knowledge(args.knowledge_dir,args.data_dir)
    tech=tk.load_knowledge(args.technical_dir,args.data_dir)
    legacy=kb.catalog(pairs)
    baseline=kb.replace_dialog(legacy,dialog)
    candidate=tk.replace_reads(baseline,tech)
    prior=kb.DESIGN+kb.VALIDATION
    labels=kb.canonical_targets(prior,dialog,kb.label_targets(prior,legacy))
    held=kb.validate_heldout(legacy,baseline,dialog)
    cases=prior+kb.NEW_CASES
    known={normalize(p.phrase) for p in (*baseline,*candidate)}
    known.update(normalize(p["question"]) for p in pairs)
    seen={normalize(c["query"]) for c in cases}
    prior_leaks=[c["query"] for c in cases if normalize(c["query"]) in {normalize(p.phrase) for p in candidate}]
    if prior_leaks:
        raise ValueError(f"Regression leakage: {prior_leaks}")
    for c in CASES:
        q=normalize(c["query"])
        if q in known or q in seen:
            raise ValueError(f"New fixture leakage: {c['query']}")
        seen.add(q)
    return hashes,tech,baseline,candidate,cases,labels+held


def run(args):
    os.environ["HF_HUB_OFFLINE"]="1"
    os.environ["TRANSFORMERS_OFFLINE"]="1"
    hashes,tech,baseline,candidate,cases,labels=prepare(args)
    # Earlier fixtures are tuples, held-out fixtures may be lists. Combine once
    # before model loading so every stage uses identical order and labels.
    all_cases=(*cases,*CASES)
    all_labels=[*labels,*({c["target"]} if c["target"] is not None else set() for c in CASES)]
    if len(all_cases)!=len(all_labels):
        raise ValueError("Case and label mismatch")
    contract=contract_cases(tech)
    if not contract["passed"]:
        raise ValueError("Synthetic read contract failed")
    root=Path(args.index_dir).expanduser()
    pointer=(root/"current.json").read_bytes()
    generation=kb.active_generation(root,hashes)
    manifest=root/generation/"manifest.json"
    manifest_bytes=manifest.read_bytes()
    kh=kb.knowledge_hashes(args.knowledge_dir)
    th=kb.knowledge_hashes(args.technical_dir)
    path=kb.snapshot_path(args.candidate_dir)
    model_hashes=kb.file_hashes(path)
    from transformers import AutoModel, AutoTokenizer
    import torch, transformers
    start=time.perf_counter()
    tokenizer=AutoTokenizer.from_pretrained(str(path),local_files_only=True,use_fast=True,trust_remote_code=False)
    model=AutoModel.from_pretrained(str(path),local_files_only=True,use_safetensors=True,trust_remote_code=False).cpu().eval()
    load_s=time.perf_counter()-start
    if not tokenizer.is_fast or int(model.config.hidden_size)!=384:
        raise ValueError("Unexpected tokenizer or dimension")
    # Encode shared text once; both banks use identical scores.
    phrases=list(dict.fromkeys(p.phrase for p in (*baseline,*candidate)))
    index={p:i for i,p in enumerate(phrases)}
    passages,ps=kb.encode_both(model,tokenizer,["passage: "+p for p in phrases],args.batch_size)
    queries,qs=kb.encode_both(model,tokenizer,["query: "+c["query"] for c in all_cases],1)
    scores=queries["mean"]@passages["mean"].T
    if scores.shape!=(len(all_cases),len(phrases)):
        raise ValueError("Unexpected score shape")
    old=kb.evaluate(all_cases,baseline,scores[:,[index[p.phrase] for p in baseline]],all_labels)
    new=kb.evaluate(all_cases,candidate,scores[:,[index[p.phrase] for p in candidate]],all_labels)
    if ((root/"current.json").read_bytes()!=pointer or manifest.read_bytes()!=manifest_bytes or
        read_corpus(args.data_dir)[0]!=hashes or kb.active_generation(root,hashes)!=generation or
        kb.file_hashes(path)!=model_hashes or kb.knowledge_hashes(args.knowledge_dir)!=kh or
        kb.knowledge_hashes(args.technical_dir)!=th):
        raise ValueError("Pointer, manifest, knowledge, corpus or model changed")
    return dict(phase="3D.4B",generation=generation,corpus_hashes=hashes,knowledge_hashes=kh,technical_hashes=th,
                model=dict(id=kb.MODEL_ID,revision=kb.REVISION,hashes=model_hashes),device="cpu",
                versions=dict(torch=str(torch.__version__),transformers=transformers.__version__),
                timings=dict(load_s=load_s,passage_s=ps,query_s=qs),
                migration=tech["summary"],quarantine=tech["excluded"],contract=contract,
                baseline_catalog=dict(passages=len(baseline),sha256=kb.digest([asdict(p) for p in baseline])),
                candidate_catalog=dict(passages=len(candidate),sha256=kb.digest([asdict(p) for p in candidate])),
                regression_count=len(cases),heldout_count=len(CASES),fixture_sha256=kb.digest(all_cases),
                baseline=old,candidate=new,comparison=kb.compare(old,new),pointer_and_manifest_unchanged=True,
                note="Same corrected experimental selector and model for both banks. Semantic selection is not authorization; no live values, response or action. Typed contract uses synthetic data.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir",required=True)
    parser.add_argument("--knowledge-dir",required=True)
    parser.add_argument("--technical-dir",required=True)
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--candidate-dir",required=True)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    report=run(args)
    print(json.dumps(report if args.json else {k:report[k] for k in ("migration","regression_count","heldout_count")} | {
        "contract":report["contract"]["groups"],"baseline":report["baseline"]["summary"],"candidate":report["candidate"]["summary"]},
        ensure_ascii=False,indent=2,allow_nan=False))


if __name__=="__main__":
    main()
