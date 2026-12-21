"""3D.3B: local-only candidate selection, separate design and new validation sets."""
import argparse
from collections import Counter
from dataclasses import asdict
import json
import os
from pathlib import Path
import time

from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, read_corpus
from qbo_driver.qbo_aiml.routing_benchmark import digest, validate_fixture, active_generation, encode_both
from qbo_driver.qbo_aiml.routing_benchmark import PREVIOUS_3A, PREVIOUS_3B, CONTROLS, UNKNOWN
from qbo_driver.qbo_aiml.routing_cases import CASES as DESIGN
from qbo_driver.qbo_aiml.selection_cases import CASES as VALIDATION
from qbo_driver.qbo_aiml.semantic_routing import catalog, label_targets, rank_distinct
from qbo_driver.qbo_aiml.semantic_selection import select, TOP_K, TECH_FLOOR, DIALOG_FLOOR, DIALOG_MARGIN
from qbo_driver.qbo_aiml.multilingual_benchmark import MODEL_ID, REVISION, snapshot_path, file_hashes
from qbo_driver.qbo_aiml.qa_reference_audit import inventory

def validate_new(bank):
    validate_fixture(bank)
    label_targets(DESIGN+VALIDATION,bank)
    previous={normalize(x["query"]) for x in PREVIOUS_3B}
    previous.update(normalize(x[1]) for x in PREVIOUS_3A)
    previous.update(normalize(x[0]) for x in CONTROLS)
    previous.update(normalize(x) for x in UNKNOWN)
    if any(normalize(c["query"]) in previous for c in VALIDATION):
        raise ValueError("Validation query occurs in previous fixture")

def evaluate(cases, bank, matrix):
    targets=label_targets(cases,bank)
    if len(cases)!=len(matrix):
        raise ValueError("Invalid score matrix")
    rows=[]
    for case,ids,scores in zip(cases,targets,matrix):
        ranked=rank_distinct(bank,scores)
        decision=select(case["query"],ranked,bank)
        expected_selection=bool(ids) and case["family"]!="action"
        if decision.candidate_id is None:
            outcome="abstained_positive" if expected_selection else "blocked_action" if ids else "correct_abstention"
        elif not expected_selection:
            outcome="false_acceptance"
        elif decision.candidate_id in ids:
            outcome="correct_selection"
        else:
            outcome="wrong_selection"
        rows.append(dict(**case,target_ids=sorted(ids),raw_top1_correct=ranked[0]["candidate_id"] in ids,
                         raw_target_rank=next((i for i,r in enumerate(ranked,1) if r["candidate_id"] in ids),None),
                         top=ranked[:TOP_K],selection=asdict(decision),outcome=outcome))
    summary={}
    for group in ["all",*dict.fromkeys(r["group"] for r in rows)]:
        subset=[r for r in rows if group=="all" or r["group"]==group]
        summary[group]=dict(cases=len(subset),raw_top1_correct=sum(r["raw_top1_correct"] for r in subset),
                            outcomes=dict(Counter(r["outcome"] for r in subset)),
                            reasons=dict(Counter(r["selection"]["reason"] for r in subset)))
    return dict(summary=summary,cases=rows)

def run(args):
    os.environ["HF_HUB_OFFLINE"]="1"
    os.environ["TRANSFORMERS_OFFLINE"]="1"
    from transformers import AutoModel, AutoTokenizer
    import torch, transformers
    root=Path(args.index_dir).expanduser()
    pointer=(root/"current.json").read_bytes()
    hashes,pairs=read_corpus(args.data_dir)
    generation=active_generation(root,hashes)
    manifest=root/generation/"manifest.json"
    manifest_bytes=manifest.read_bytes()
    bank=catalog(pairs)
    validate_new(bank)
    path=snapshot_path(args.candidate_dir)
    model_hashes=file_hashes(path)
    start=time.perf_counter()
    tokenizer=AutoTokenizer.from_pretrained(str(path),local_files_only=True,use_fast=True,trust_remote_code=False)
    model=AutoModel.from_pretrained(str(path),local_files_only=True,use_safetensors=True,trust_remote_code=False).cpu().eval()
    load_s=time.perf_counter()-start
    if not tokenizer.is_fast or int(model.config.hidden_size)!=384:
        raise ValueError("Unexpected tokenizer or dimension")
    passages, passage_s=encode_both(model,tokenizer,["passage: "+p.phrase for p in bank],args.batch_size)
    queries, query_s=encode_both(model,tokenizer,["query: "+c["query"] for c in DESIGN+VALIDATION],1)
    if passages["mean"].shape!=(len(bank),384) or queries["mean"].shape!=(len(DESIGN)+len(VALIDATION),384):
        raise ValueError("Unexpected embedding shape")
    scores=queries["mean"]@passages["mean"].T
    design=evaluate(DESIGN,bank,scores[:len(DESIGN)])
    validation=evaluate(VALIDATION,bank,scores[len(DESIGN):])
    audit=inventory(args.data_dir)
    if ((root/"current.json").read_bytes()!=pointer or manifest.read_bytes()!=manifest_bytes or
        read_corpus(args.data_dir)[0]!=hashes or active_generation(root,hashes)!=generation or file_hashes(path)!=model_hashes):
        raise ValueError("Index manifest, pointer, corpus or model changed")
    return dict(phase="3D.3B",generation=generation,corpus_hashes=hashes,
                catalog_sha256=digest([asdict(p) for p in bank]),
                design_sha256=digest(DESIGN),validation_sha256=digest(VALIDATION),
                model=dict(id=MODEL_ID,revision=REVISION,hashes=model_hashes),device="cpu",
                versions=dict(torch=str(torch.__version__),transformers=transformers.__version__),
                policy=dict(top_k=TOP_K,technical_floor=TECH_FLOOR,dialog_floor=DIALOG_FLOOR,dialog_margin=DIALOG_MARGIN),
                timings=dict(load_s=load_s,passage_s=passage_s,query_s=query_s),
                design=design,validation=validation,reference_inventory=audit,
                pointer_and_manifest_unchanged=True,note="Candidate IDs only. No telemetry read, answer, diagnostic or action executed.")

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir",required=True)
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--candidate-dir",required=True)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    report=run(args)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    else:
        for name in ("design","validation"):
            print(name, json.dumps(report[name]["summary"],ensure_ascii=False,indent=2))
        print("QA review:", report["reference_inventory"]["review_entries"],"entries")
        print("Timings:",report["timings"])

if __name__=="__main__":
    main()
