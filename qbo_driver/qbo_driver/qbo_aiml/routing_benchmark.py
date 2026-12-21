"""Phase 3D.3A: read-only semantic routing benchmark, no accepted decisions."""
import argparse
from dataclasses import asdict
import gc
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np

from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.benchmark_cases import CASES as PREVIOUS_3B
from qbo_driver.qbo_aiml.embedding_audit import CASES as PREVIOUS_3A, encode_both
from qbo_driver.qbo_aiml.technical_benchmark import CONTROLS, UNKNOWN
from qbo_driver.qbo_aiml.diagnostic_benchmark import active_generation
from qbo_driver.qbo_aiml.index_store import DEFAULT_INDEX_DIR, read_corpus
from qbo_driver.qbo_aiml.multilingual_benchmark import MODEL_ID, REVISION, snapshot_path, file_hashes
from qbo_driver.qbo_aiml.routing_cases import CASES
from qbo_driver.qbo_aiml.semantic_routing import catalog, label_targets, evaluate_matrix, compare

ENGLISH = "intfloat/e5-small-v2"
ENGLISH_REV = "ffb93f3bd4047442299a41ebb6fa998a38507c52"


def digest(value):
    return hashlib.sha256(json.dumps(value,ensure_ascii=False,sort_keys=True).encode()).hexdigest()


def validate_fixture(bank):
    targets=label_targets(CASES,bank)
    previous = {normalize(x["query"]) for x in PREVIOUS_3B}
    previous.update(normalize(x[1]) for x in PREVIOUS_3A)
    previous.update(normalize(x[0]) for x in CONTROLS)
    previous.update(normalize(x) for x in UNKNOWN)
    if any(normalize(c["query"]) in previous for c in CASES):
        raise ValueError("Phase 3D.3A query already present in prior fixtures")
    return targets


def score_matrices(model, tokenizer, bank, batch_size):
    passages, passage_s = encode_both(model,tokenizer,["passage: "+p.phrase for p in bank],batch_size)
    queries, query_s = encode_both(model,tokenizer,["query: "+c["query"] for c in CASES],1)
    result = {}
    for method in ("cls","mean"):
        p,q=passages[method],queries[method]
        if p.shape!=(len(bank),384) or q.shape!=(len(CASES),384):
            raise ValueError("Unexpected embedding shape")
        result[method]=evaluate_matrix(CASES,bank,q@p.T)
    return result,passage_s,query_s


def run(args):
    os.environ["HF_HUB_OFFLINE"]="1"
    os.environ["TRANSFORMERS_OFFLINE"]="1"
    from transformers import AutoModel, AutoTokenizer
    import torch
    import transformers

    root=Path(args.index_dir).expanduser()
    before=(root/"current.json").read_bytes()
    hashes,pairs=read_corpus(args.data_dir)
    generation=active_generation(root,hashes)
    manifest_path=root/generation/"manifest.json"
    manifest_before=manifest_path.read_bytes()
    embedding=json.loads(manifest_before)["embedding"]
    if embedding.get("model")!=ENGLISH or embedding.get("revision")!=ENGLISH_REV:
        raise ValueError("Unexpected English production model revision")
    bank=catalog(pairs)
    targets=validate_fixture(bank)
    path=snapshot_path(args.candidate_dir)
    multi_hashes=file_hashes(path)
    methods={}
    timings={}
    # Same passages, queries and CPU; compare CLS/mean and model replacement
    # without modifying the persisted production index. Local caches only.
    for name,model_path,opts in (
        ("english",ENGLISH,dict(revision=ENGLISH_REV)),
        ("multilingual",str(path),dict(use_safetensors=True)),
    ):
        start=time.perf_counter()
        tokenizer=AutoTokenizer.from_pretrained(model_path,local_files_only=True,use_fast=True,
                                                 trust_remote_code=False,**{k:v for k,v in opts.items() if k=="revision"})
        model=AutoModel.from_pretrained(model_path,local_files_only=True,trust_remote_code=False,**opts).cpu().eval()
        load_s=time.perf_counter()-start
        if not tokenizer.is_fast or int(model.config.hidden_size)!=384:
            raise ValueError("Unexpected tokenizer or embedding dimension")
        scored,passage_s,query_s=score_matrices(model,tokenizer,bank,args.batch_size)
        timings[name]=dict(load_s=load_s,passage_s=passage_s,query_s=query_s)
        if name=="english":
            methods["english_cls_qp"]=scored["cls"]
            methods["english_mean_qp"]=scored["mean"]
        else:
            methods["multilingual_mean_qp"]=scored["mean"]
        del model,tokenizer,scored
        gc.collect()
    if (before!=(root/"current.json").read_bytes() or manifest_before!=manifest_path.read_bytes()
            or read_corpus(args.data_dir)[0]!=hashes or active_generation(root,hashes)!=generation):
        raise ValueError("Index manifest, pointer or corpus changed")
    if multi_hashes!=file_hashes(path):
        raise ValueError("Candidate model changed during benchmark")

    # Exact baseline over the same bank: all fixture questions are novel.
    # Rejecting all is intentional, not evidence of comprehension.
    labels={p.candidate_id:p.family for p in bank}
    candidate_rows=[asdict(p) for p in bank]
    return dict(phase="3D.3A", generation=generation, corpus_hashes=hashes,
                fixture_sha256=digest(CASES), catalog_sha256=digest(candidate_rows),
                cases=len(CASES), targets=sum(bool(t) for t in targets),
                candidates=len(labels), passages=len(bank), device="cpu",
                english=dict(model=ENGLISH,revision=ENGLISH_REV),
                multilingual=dict(model=MODEL_ID,revision=REVISION,file_sha256=multi_hashes),
                versions=dict(torch=str(torch.__version__),transformers=transformers.__version__,numpy=np.__version__),
                timings=timings, methods=methods, comparisons={
                    key+"_to_multilingual":compare(methods[key]["cases"],methods["multilingual_mean_qp"]["cases"])
                    for key in ("english_cls_qp","english_mean_qp")},
                exact_baseline=dict(recognized=0,abstained=len(CASES)),
                note="Raw ranked suggestions only; no accepted intents, outputs, actions or diagnostics.",
                pointer_and_manifest_unchanged=True)


def print_report(report):
    print("Phase:",report["phase"],"| Generation:",report["generation"])
    print("Cases:",report["cases"],"| Candidates:",report["candidates"],"| Passages:",report["passages"])
    for name,method in report["methods"].items():
        print("\n",name)
        for group,m in method["summary"].items():
            print(group, "family top1",m["family_top1"],"/",m["targets"],
                  "target top1/3/5",m["target_top1"],m["target_top3"],m["target_top5"],
                  "MRR",m["mrr"],"no target",m["no_target"],"scores",m.get("no_target_top_score"))
    print("Timings:",report["timings"])
    print("No responses/actions; pointer and manifest unchanged:",report["pointer_and_manifest_unchanged"])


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
        print_report(report)


if __name__=="__main__":
    main()
