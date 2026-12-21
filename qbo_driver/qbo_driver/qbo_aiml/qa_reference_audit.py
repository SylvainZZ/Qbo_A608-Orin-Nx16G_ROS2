"""Read-only inventory of legacy QA files; findings require human review."""
from collections import Counter, defaultdict
import json
from pathlib import Path
import re
from qbo_driver.qbo_aiml.answer_policy import normalize, entry_identity
from qbo_driver.qbo_aiml.technical_reads import REGISTRY, normalize_phrase

def inventory(data_dir):
    variants = defaultdict(dict)
    files = []
    for path in sorted(Path(data_dir).glob("*.json")):
        entries = json.loads(path.read_text(encoding="utf-8"))
        kinds=Counter()
        review=[]
        for i,item in enumerate(entries,1):
            meta=item["meta"]
            kind=meta["intent_kind"]
            questions=item.get("question_variants",[item.get("question")])
            kinds[kind]+=1
            ident=entry_identity(item)
            location=dict(file=path.name,entry=i,kind=kind,domain=meta.get("domain"),
                          component=meta.get("component"))
            for phrase in questions:
                variants[normalize(phrase)][ident]=location
            answers=item.get("answer",[])
            if isinstance(answers,str):
                answers=[answers]
            slots=sorted({m for a in answers for m in re.findall(r"\{([^{}]+)\}",a)})
            flags=[]
            if kind=="get":
                flags.append("map_to_typed_field" if any(normalize_phrase(q) in REGISTRY for q in questions)
                             else "unmapped_legacy_read")
            if kind in ("set","test","command"):
                flags.append("separate_execution_from_acknowledgement")
            if kind=="diagnostic":
                flags.append("verify_controller_identity_message_and_severity")
            if kind=="explain":
                flags.append("verify_static_explanation_vs_live_state")
            if slots:
                flags.append("verify_runtime_slot_contract")
            if flags:
                review.append(dict(**location,question=questions[0],flags=flags,slots=slots))
        files.append(dict(file=path.name,entries=len(entries),kinds=dict(kinds),review=review))
    collisions=[]
    for phrase,locations in sorted(variants.items()):
        if len(locations)>1:
            rows=list(locations.values())
            collisions.append(dict(phrase=phrase,entries=rows,cross_kind=len({r["kind"] for r in rows})>1,
                                   cross_domain=len({r["domain"] for r in rows})>1))
    return dict(files=files,entries=sum(f["entries"] for f in files),
                review_entries=sum(len(f["review"]) for f in files),
                collision_count=len(collisions),collisions=collisions,
                note="Flags and shared variants are review candidates, not proven defects. Diagnostic duplicates across axes may be intentional.")
