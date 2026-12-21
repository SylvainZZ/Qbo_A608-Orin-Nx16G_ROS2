"""Experimental, read-only canonical conversation corpus and migration contract."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import re
from qbo_driver.qbo_aiml.answer_policy import normalize
from qbo_driver.qbo_aiml.semantic_routing import Passage

SOURCE_FILES = tuple(f"qa_conversation{i}.json" for i in range(1,5))
EXCLUSIONS = {"!ambiguous", "!physical_or_audio_action", "!requires_context"}

def load_knowledge(directory, data_dir):
    directory, data_dir = Path(directory), Path(data_dir)
    corpus=json.loads((directory/"intents.json").read_text(encoding="utf-8"))
    ledger=json.loads((directory/"migration.json").read_text(encoding="utf-8"))
    if corpus.get("schema_version")!=1 or ledger.get("schema_version")!=1:
        raise ValueError("Unsupported knowledge schema")
    if set(ledger["sources"])!=set(SOURCE_FILES):
        raise ValueError("Unexpected conversation source files")
    by_id, owner = {}, {}
    for entry in corpus["intents"]:
        fid=entry["id"]
        if not re.fullmatch(r"conversation\.[a-z][a-z0-9_]*",fid) or fid in by_id:
            raise ValueError("Invalid or duplicate intent ID")
        if entry["family"]!="conversation" or entry["response_contract"]!="static_dialog_only":
            raise ValueError("Unsupported intent contract")
        questions, answers=entry["question_variants"],entry["response_variants"]
        if not isinstance(questions,list) or not questions or not isinstance(answers,list) or len(answers)<2:
            raise ValueError("Missing or incomplete variants")
        if any(not isinstance(a,str) or not a.strip() or "{" in a or "}" in a for a in answers):
            raise ValueError("Invalid static answer")
        if len(set(map(normalize,answers)))!=len(answers):
            raise ValueError("Duplicate response")
        for phrase in questions:
            if not isinstance(phrase,str) or not normalize(phrase):
                raise ValueError("Empty question")
            key=normalize(phrase)
            if key in owner:
                raise ValueError("Duplicate normalized question")
            owner[key]=fid
        by_id[fid]=entry
    mapped, excluded, legacy_rows = [], [], 0
    source_owner={}
    for name in SOURCE_FILES:
        raw=(data_dir/name).read_bytes()
        source=ledger["sources"][name]
        if hashlib.sha256(raw).hexdigest()!=source["sha256"]:
            raise ValueError(f"Original source changed: {name}")
        rows=json.loads(raw)
        targets=source["variant_targets"]
        if len(rows)!=len(targets):
            raise ValueError("Incomplete migration")
        legacy_rows+=len(rows)
        for i,(row,ids) in enumerate(zip(rows,targets),1):
            if row["meta"]["intent_kind"]!="conversation" or row["meta"]["domain"]!="dialog":
                raise ValueError("Non-dialog source")
            questions=row["question_variants"]
            if len(questions)!=len(ids):
                raise ValueError("Missing variant migration")
            for j,(q,fid) in enumerate(zip(questions,ids),1):
                key=normalize(q)
                record=dict(file=name,entry=i,variant=j,phrase=q,target=fid)
                if fid in EXCLUSIONS:
                    if key in owner:
                        raise ValueError("Quarantined phrase still active")
                    excluded.append(record)
                    continue
                if fid not in by_id or owner.get(key)!=fid:
                    raise ValueError("Invalid migration target")
                if key in source_owner and source_owner[key]!=fid:
                    raise ValueError("Inconsistent source mapping")
                source_owner[key]=fid
                mapped.append(record)
    if source_owner!=owner:
        raise ValueError("New or untracked question in migrated corpus")
    return dict(intents=by_id,owner=owner,mapped=mapped,excluded=excluded,legacy_entries=legacy_rows,
                summary=dict(legacy_entries=legacy_rows,intents=len(by_id),source_variants=len(mapped)+len(excluded),
                             mapped_variants=len(mapped),excluded_variants=len(excluded),
                             unique_questions=len(owner),merged_duplicate_variants=len(mapped)-len(owner),
                             response_variants=sum(len(x["response_variants"]) for x in by_id.values()),
                             exclusions=dict(Counter(x["target"] for x in excluded))))

def replace_dialog(bank, knowledge):
    """Keep the other families verbatim; change only conversation/dialog."""
    others=[p for p in bank if not (p.family=="conversation" and p.domain=="dialog")]
    dialog=[Passage(fid,"conversation","dialog",q)
            for fid,entry in knowledge["intents"].items() for q in entry["question_variants"]]
    return tuple(others+dialog)

def canonical_targets(cases, knowledge, legacy_targets):
    """Map old target phrases, not entire potentially mixed legacy entries."""
    if len(cases)!=len(legacy_targets):
        raise ValueError("Target length mismatch")
    result=[]
    for case,ids in zip(cases,legacy_targets):
        if case["family"]=="conversation":
            fid=knowledge["owner"].get(normalize(case["target"]))
            if not fid:
                raise ValueError(f"Regression target has no migration: {case['target']}")
            result.append({fid})
        else:
            result.append(set(ids))
    return result
