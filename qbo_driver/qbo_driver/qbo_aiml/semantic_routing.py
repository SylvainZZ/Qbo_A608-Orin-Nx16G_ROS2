"""Experimental candidate ranking. Never emits a response, action or diagnostic."""
from collections import defaultdict
from dataclasses import dataclass
import hashlib
import math
import statistics

from qbo_driver.qbo_aiml.answer_policy import entry_identity, normalize
from qbo_driver.qbo_aiml.technical_reads import FIELDS


@dataclass(frozen=True)
class Passage:
    candidate_id: str
    family: str
    domain: str
    phrase: str


def catalog(pairs):
    """Common bank for all models; collapse variants by field or QA entry.
    Historical get entries overlapping the field registry are replaced by the
    explicit 3D.2 field definition. Other get entries remain distractors.
    """
    passages = []
    registered = {normalize(q) for spec in FIELDS.values() for q in spec.phrases}
    for field_id, spec in sorted(FIELDS.items()):
        for phrase in spec.phrases:
            passages.append(Passage(field_id, "technical", field_id.split(".")[0], phrase))
    for pair in pairs:
        item, phrase = pair["entry"], pair["question"]
        meta = item["meta"]
        kind, domain = meta.get("intent_kind"), meta.get("domain", "")
        if kind == "get":
            if registered.intersection(map(normalize, item["question_variants"])):
                continue
            family = "legacy_read"
        elif kind in ("conversation", "explain"):
            family = "conversation"
        elif kind in ("set", "test", "command"):
            family = "action"
        elif kind == "diagnostic":
            # Distractor only. Raw user text must never be treated as a
            # structured ROS diagnostic, even if this candidate ranks first.
            family = "diagnostic_text"
        else:
            raise ValueError(f"Unknown QA category: {kind}")
        identity = hashlib.sha256(entry_identity(item).encode()).hexdigest()
        passages.append(Passage("qa:"+identity, family, domain, phrase))
    # Stable deduplication (same entry, repeated identical phrase only).
    return tuple(dict.fromkeys(passages))


def label_targets(cases, bank):
    known = {normalize(p.phrase) for p in bank}
    seen, targets = set(), []
    for case in cases:
        query = normalize(case["query"])
        if not query or query in seen or query in known:
            raise ValueError(f"Duplicate/empty/leaked query: {case['query']}")
        seen.add(query)
        family = case["family"]
        if family is None:
            if case["target"] is not None:
                raise ValueError("Unexpected target for abstention")
            targets.append(set())
            continue
        if family == "technical":
            ids = {p.candidate_id for p in bank if p.family == family and p.candidate_id == case["target"]}
        else:
            ids = {p.candidate_id for p in bank if p.family == family and p.domain == case["domain"]
                   and normalize(p.phrase) == normalize(case["target"])}
        if not ids:
            raise ValueError(f"Missing target: {case}")
        targets.append(ids)
    return targets


def rank_distinct(bank, scores):
    if len(bank) != len(scores) or not bank:
        raise ValueError("Invalid score count")
    best = {}
    for p, score in zip(bank, scores):
        score = float(score)
        if not math.isfinite(score) or abs(score) > 1.0001:
            raise ValueError("Invalid cosine score")
        row = dict(candidate_id=p.candidate_id, family=p.family,
                   domain=p.domain, phrase=p.phrase, score=score)
        prev = best.get(p.candidate_id)
        if prev is not None and (prev["family"], prev["domain"]) != (p.family, p.domain):
            raise ValueError("Inconsistent candidate metadata")
        if prev is None or score > prev["score"]:
            best[p.candidate_id] = row
    return sorted(best.values(), key=lambda row: (-row["score"], row["candidate_id"]))


def evaluate(case, targets, bank, scores):
    ranked = rank_distinct(bank, scores)
    rank = next((i for i,r in enumerate(ranked,1) if r["candidate_id"] in targets), None)
    if targets and rank is None:
        raise ValueError("Target missing from ranking")
    family_rank = next((i for i,r in enumerate(ranked,1) if r["family"] == case["family"]), None)
    if not targets:
        family_rank = None
    other = next((r for r in ranked if r["family"] != ranked[0]["family"]), None)
    # This is an analysis of raw retrieval, never a permission or confidence.
    return dict(group=case["group"], query=case["query"], expected_family=case["family"],
                target=case["target"], target_ids=sorted(targets),
                target_rank=rank, family_rank=family_rank,
                top_score=ranked[0]["score"],
                distinct_margin=ranked[0]["score"]-ranked[1]["score"] if len(ranked)>1 else None,
                cross_family_margin=ranked[0]["score"]-other["score"] if other else None,
                target_score=ranked[rank-1]["score"] if rank else None,
                top=ranked[:5], decision="proposal_only")


def summarize(rows):
    out = {}
    for group in ["all", *dict.fromkeys(r["group"] for r in rows)]:
        subset = [r for r in rows if group == "all" or r["group"] == group]
        positive = [r for r in subset if r["target_rank"] is not None]
        negative = [r for r in subset if r["target_rank"] is None]
        counts = defaultdict(int)
        for r in negative:
            counts[r["top"][0]["family"]] += 1
        stats = dict(cases=len(subset), targets=len(positive), no_target=len(negative),
                     family_top1=sum(r["family_rank"]==1 for r in positive),
                     target_top1=sum(r["target_rank"]==1 for r in positive),
                     target_top3=sum(r["target_rank"]<=3 for r in positive),
                     target_top5=sum(r["target_rank"]<=5 for r in positive),
                     mrr=sum(1/r["target_rank"] for r in positive)/len(positive) if positive else None,
                     no_target_top_families=dict(counts))
        for label, sample in (("target",positive),("no_target",negative)):
            if sample:
                scores=[r["top_score"] for r in sample]
                stats[label+"_top_score"]=dict(min=min(scores),median=statistics.median(scores),max=max(scores))
        out[group] = stats
    return out


def evaluate_matrix(cases, bank, matrix):
    targets = label_targets(cases, bank)
    if len(matrix) != len(cases):
        raise ValueError("Invalid number of query rows")
    rows = [dict(id=f"R{i:03}", **evaluate(c,t,bank,s))
            for i,(c,t,s) in enumerate(zip(cases,targets,matrix),1)]
    return dict(summary=summarize(rows), cases=rows)


def compare(reference, candidate):
    if len(reference)!=len(candidate):
        raise ValueError("Incompatible result lengths")
    transitions=[]
    for a,b in zip(reference,candidate):
        if any(a[k]!=b[k] for k in ("id","query","group","target_ids","expected_family")):
            raise ValueError("Incompatible labels")
        ar,br=a["target_rank"],b["target_rank"]
        if (ar is None)!=(br is None):
            raise ValueError("Incompatible target rank")
        transitions.append(dict(id=a["id"],group=a["group"],reference_rank=ar,candidate_rank=br,
           reference_family=a["top"][0]["family"],candidate_family=b["top"][0]["family"],
           rank_change="not_applicable" if ar is None else "improved" if br<ar else "regressed" if br>ar else "same"))
    return dict(improved=sum(t["rank_change"]=="improved" for t in transitions),
                regressed=sum(t["rank_change"]=="regressed" for t in transitions),
                unchanged=sum(t["rank_change"]=="same" for t in transitions),cases=transitions)
