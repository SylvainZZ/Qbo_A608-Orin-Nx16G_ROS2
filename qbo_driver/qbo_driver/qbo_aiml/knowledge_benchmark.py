"""3D.4A: compare canonical conversation IDs against legacy, no live outputs."""
import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
import os
from pathlib import Path
import time

from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, read_corpus
from qbo_driver.qbo_aiml.routing_benchmark import (
    digest, active_generation, encode_both, PREVIOUS_3A, PREVIOUS_3B, CONTROLS, UNKNOWN)
from qbo_driver.qbo_aiml.routing_cases import CASES as DESIGN
from qbo_driver.qbo_aiml.selection_cases import CASES as VALIDATION
from qbo_driver.qbo_aiml.selection_benchmark import validate_new, evaluate as legacy_evaluate
from qbo_driver.qbo_aiml.knowledge_cases import CASES as NEW_CASES
from qbo_driver.qbo_aiml.knowledge_v2 import load_knowledge, replace_dialog, canonical_targets
from qbo_driver.qbo_aiml.semantic_routing import catalog, label_targets, rank_distinct
from qbo_driver.qbo_aiml.semantic_selection import select, TOP_K, TECH_FLOOR, DIALOG_FLOOR, DIALOG_MARGIN
from qbo_driver.qbo_aiml.multilingual_benchmark import MODEL_ID, REVISION, snapshot_path, file_hashes


def validate_heldout(legacy, new, knowledge):
    previous={normalize(p.phrase) for p in (*legacy,*new)}
    previous.update(normalize(c["query"]) for c in DESIGN+VALIDATION+PREVIOUS_3B)
    previous.update(normalize(c[1]) for c in PREVIOUS_3A)
    previous.update(normalize(c[0]) for c in CONTROLS)
    previous.update(normalize(c) for c in UNKNOWN)
    targets=[]
    for case in NEW_CASES:
        q=normalize(case["query"])
        if not q or q in previous:
            raise ValueError(f"Leaked or duplicated evaluation query: {case['query']}")
        previous.add(q)
        fid=case["target"]
        if case["family"]=="conversation" and fid in knowledge["intents"]:
            targets.append({fid})
        elif case["family"] is None and fid is None:
            targets.append(set())
        else:
            raise ValueError("Invalid new fixture label")
    return targets


def project_columns(legacy, new):
    # No new phrases; reuse exactly the score for each original passage.
    # Preserve all non-dialog passage identities and use the exact legacy
    # dialog text for canonical IDs. No approximate mapping.
    exact={p:i for i,p in reversed(list(enumerate(legacy)))}
    dialog={p.phrase:i for i,p in reversed(list(enumerate(legacy)))
            if p.family=="conversation" and p.domain=="dialog"}
    result=[]
    for p in new:
        if p in exact:
            result.append(exact[p])
        elif p.family=="conversation" and p.domain=="dialog" and p.phrase in dialog:
            result.append(dialog[p.phrase])
        else:
            raise ValueError(f"No original embedding for {p}")
    return result


def evaluate(cases, bank, scores, targets):
    if not len(cases)==len(scores)==len(targets):
        raise ValueError("Case, score or label mismatch")
    rows=[]
    for case,vec,ids in zip(cases,scores,targets):
        ranked=rank_distinct(bank,vec)
        decision=select(case["query"],ranked,bank)
        expected=bool(ids) and case["family"]!="action"
        if decision.candidate_id is None:
            outcome="abstained_positive" if expected else "blocked_action" if ids else "correct_abstention"
        elif not expected:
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


def compare(old,new):
    a,b=old["cases"],new["cases"]
    if len(a)!=len(b) or any(x["query"]!=y["query"] for x,y in zip(a,b)):
        raise ValueError("Unpaired cases")
    transitions=[]
    for x,y in zip(a,b):
        transitions.append(dict(query=x["query"],group=x["group"],legacy=x["outcome"],canonical=y["outcome"],
                                legacy_target_ids=x["target_ids"],canonical_target_ids=y["target_ids"],
                                legacy_rank=x["raw_target_rank"],canonical_rank=y["raw_target_rank"]))
    return dict(counts=dict(Counter(t["legacy"]+" -> "+t["canonical"] for t in transitions)),cases=transitions)


def knowledge_hashes(path):
    return {f:hashlib.sha256((Path(path)/f).read_bytes()).hexdigest() for f in ("intents.json","migration.json")}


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
    kh=knowledge_hashes(args.knowledge_dir)
    knowledge=load_knowledge(args.knowledge_dir,args.data_dir)
    legacy=catalog(pairs)
    validate_new(legacy)
    new=replace_dialog(legacy,knowledge)
    prior=DESIGN+VALIDATION
    labels=canonical_targets(prior,knowledge,label_targets(prior,legacy))
    heldout=validate_heldout(legacy,new,knowledge)
    projection=project_columns(legacy,new)
    path=snapshot_path(args.candidate_dir)
    model_hashes=file_hashes(path)
    start=time.perf_counter()
    tokenizer=AutoTokenizer.from_pretrained(str(path),local_files_only=True,use_fast=True,trust_remote_code=False)
    model=AutoModel.from_pretrained(str(path),local_files_only=True,use_safetensors=True,trust_remote_code=False).cpu().eval()
    load_s=time.perf_counter()-start
    if not tokenizer.is_fast or int(model.config.hidden_size)!=384:
        raise ValueError("Unexpected tokenizer or dimension")
    passages, passage_s=encode_both(model,tokenizer,["passage: "+p.phrase for p in legacy],args.batch_size)
    queries, query_s=encode_both(model,tokenizer,["query: "+c["query"] for c in prior+NEW_CASES],1)
    if passages["mean"].shape!=(len(legacy),384) or queries["mean"].shape!=(len(prior)+len(NEW_CASES),384):
        raise ValueError("Unexpected embedding shape")
    scores=queries["mean"]@passages["mean"].T
    canonical_scores=scores[:,projection]
    original=legacy_evaluate(prior,legacy,scores[:len(prior)])
    migrated=evaluate(prior,new,canonical_scores[:len(prior)],labels)
    independent=evaluate(NEW_CASES,new,canonical_scores[len(prior):],heldout)
    if ((root/"current.json").read_bytes()!=pointer or manifest.read_bytes()!=manifest_bytes or
        read_corpus(args.data_dir)[0]!=hashes or active_generation(root,hashes)!=generation or
        file_hashes(path)!=model_hashes or knowledge_hashes(args.knowledge_dir)!=kh):
        raise ValueError("Index manifest, pointer, corpus or model changed")
    return dict(phase="3D.4A",generation=generation,corpus_hashes=hashes,knowledge_hashes=kh,
                model=dict(id=MODEL_ID,revision=REVISION,hashes=model_hashes),device="cpu",
                versions=dict(torch=str(torch.__version__),transformers=transformers.__version__),
                policy=dict(top_k=TOP_K,technical_floor=TECH_FLOOR,dialog_floor=DIALOG_FLOOR,dialog_margin=DIALOG_MARGIN),
                timings=dict(load_s=load_s,passage_s=passage_s,query_s=query_s),
                migration=knowledge["summary"],quarantine=knowledge["excluded"],
                legacy_catalog=dict(passages=len(legacy),candidates=len({p.candidate_id for p in legacy}),sha256=digest([asdict(p) for p in legacy])),
                canonical_catalog=dict(passages=len(new),candidates=len({p.candidate_id for p in new}),sha256=digest([asdict(p) for p in new])),
                prior_fixture_sha256=digest(prior),heldout_fixture_sha256=digest(NEW_CASES),
                legacy_regression=original,canonical_regression=migrated,comparison=compare(original,migrated),
                heldout=independent,pointer_and_manifest_unchanged=True,
                note="Same scores and selection policy; only dialog IDs/variants change. Old targets are mapped by phrase to canonical IDs; output accuracy is not evaluated and no answer/action is emitted.")


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-dir",required=True)
    parser.add_argument("--knowledge-dir",required=True)
    parser.add_argument("--index-dir",default=DEFAULT_INDEX_DIR)
    parser.add_argument("--candidate-dir",required=True)
    parser.add_argument("--batch-size",type=int,default=32,choices=range(1,65))
    parser.add_argument("--json",action="store_true")
    args=parser.parse_args()
    report=run(args)
    if args.json:
        print(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False))
    else:
        print("Migration:",report["migration"])
        for name in ("legacy_regression","canonical_regression","heldout"):
            print(name,json.dumps(report[name]["summary"],ensure_ascii=False,indent=2))
        print("Paired changes:",report["comparison"]["counts"])

if __name__=="__main__":
    main()
