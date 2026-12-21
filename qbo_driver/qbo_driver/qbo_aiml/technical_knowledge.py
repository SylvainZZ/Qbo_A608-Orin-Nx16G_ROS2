"""Experimental V2 technical registry. No ROS, action, inference or live reads."""
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path

from qbo_driver.qbo_aiml.answer_policy import entry_identity, normalize
from qbo_driver.qbo_aiml.semantic_routing import Passage
from qbo_driver.qbo_aiml.technical_reads import (
    FIELDS, Field, ReadDecision, build_registry, normalize_phrase, read_field)

EXCLUSIONS = frozenset({
    "!ambiguous_quantity", "!ambiguous_reference", "!unregistered_status",
    "!raw_charge_code", "!unregistered_state", "!ambiguous_request",
    "!unsupported_estimate", "!multi_read_deferred", "!qboard2_pending",
})


def load_knowledge(directory, data_dir):
    directory, data_dir = Path(directory), Path(data_dir)
    corpus = json.loads((directory / "intents.json").read_text())
    ledger = json.loads((directory / "migration.json").read_text())
    if type(corpus["schema_version"]) is not int or corpus["schema_version"] != 1 or type(ledger["schema_version"]) is not int or ledger["schema_version"] != 1:
        raise ValueError("Unsupported schema")
    fields, owner = {}, {}
    for entry in corpus["intents"]:
        fid = entry["id"]
        if fid not in FIELDS or fid in fields or entry["family"] != "technical" or entry["response_contract"] != "typed_read_v1":
            raise ValueError("Unexpected field or contract")
        original = json.loads(json.dumps(asdict(FIELDS[fid])))
        spec = {k: v for k, v in entry.items() if k not in ("id", "family", "response_contract")}
        phrases = spec.pop("phrases")
        old_phrases = original.pop("phrases")
        # Compare serialized definitions, not Python equality (True == 1).
        if json.dumps(spec, sort_keys=True) != json.dumps(original, sort_keys=True):
            raise ValueError(f"Field contract drift: {fid}")
        if not isinstance(phrases, list) or phrases[:len(old_phrases)] != old_phrases:
            raise ValueError("Original aliases must be preserved")
        for phrase in phrases:
            key = normalize(phrase)
            if not key or (key in owner and owner[key] != fid):
                raise ValueError("Invalid or ambiguous phrase")
            owner[key] = fid
        fields[fid] = Field(**{**spec, "phrases": tuple(phrases), "choices": tuple(spec["choices"])})
    if set(fields) != set(FIELDS):
        raise ValueError("Incomplete field registry")
    exact = build_registry(fields)
    mapped, excluded = [], []
    sources = ledger["sources"]
    seen = set()
    for path in sorted(data_dir.glob("*.json")):
        raw = path.read_bytes()
        rows = json.loads(raw)
        reads = {str(i): row for i, row in enumerate(rows, 1) if row["meta"]["intent_kind"] == "get"}
        if not reads:
            continue
        name = path.name
        seen.add(name)
        source = sources.get(name)
        if not source or hashlib.sha256(raw).hexdigest() != source["sha256"] or set(source["entries"]) != set(reads):
            raise ValueError(f"Untracked or changed legacy reads: {name}")
        for i, row in reads.items():
            qs, ids = row["question_variants"], source["entries"][i]
            if len(qs) != len(ids):
                raise ValueError("Incomplete migration")
            identity = hashlib.sha256(entry_identity(row).encode()).hexdigest()
            for j, (q, target) in enumerate(zip(qs, ids), 1):
                key = normalize(q)
                record = dict(file=name, entry=int(i), variant=j, phrase=q, target=target,
                              candidate_id="qa:"+identity, domain=row["meta"]["domain"])
                if target in EXCLUSIONS:
                    if key in owner or normalize_phrase(q) in exact:
                        raise ValueError("Quarantined phrase activated")
                    excluded.append(record)
                elif owner.get(key) == target and target in fields and exact.get(normalize_phrase(q)) == target:
                    mapped.append(record)
                else:
                    raise ValueError("Invalid migration target")
    if seen != set(sources):
        raise ValueError("Missing legacy source")
    tracked = {normalize(q) for spec in FIELDS.values() for q in spec.phrases}
    tracked.update(normalize(x["phrase"]) for x in mapped)
    if tracked != set(owner):
        raise ValueError("Untracked new aliases")
    return dict(fields=fields, exact=exact, owner=owner, mapped=mapped, excluded=excluded,
                summary=dict(fields=len(fields), legacy_entries=len({(r["file"],r["entry"]) for r in mapped+excluded}),
                             source_variants=len(mapped)+len(excluded), mapped_variants=len(mapped),
                             excluded_variants=len(excluded), unique_questions=len(owner),
                             new_questions=len(owner)-len({normalize(q) for f in FIELDS.values() for q in f.phrases}),
                             exclusions=dict(Counter(r["target"] for r in excluded))))


def replace_reads(bank, knowledge):
    """Replace only technical and legacy-read passages; quarantine remains distractors."""
    others = [p for p in bank if p.family not in ("technical", "legacy_read")]
    reads = [Passage(fid, "technical", fid.split(".")[0], q)
             for fid, spec in sorted(knowledge["fields"].items()) for q in spec.phrases]
    distractors = [Passage(r["candidate_id"], "legacy_read", r["domain"], r["phrase"])
                   for r in knowledge["excluded"]]
    return tuple(dict.fromkeys(others + reads + distractors))


def answer_question(question, snapshot, now_s, knowledge):
    fid = knowledge["exact"].get(normalize_phrase(question))
    # Do not broaden normalization to remove interior punctuation/negations.
    if fid is None:
        return ReadDecision("unknown_intent")
    return read_field(fid, snapshot, now_s, fields=knowledge["fields"])
