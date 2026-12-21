"""Experimental semantic fallback over the validated deterministic dispatcher.

Retrieval proposes IDs; only the existing read and dialogue contracts provide
an answer. The score supplier is an internal, trusted experimental component.
No ROS, model download, action executor, clock or persistent index here.
"""
from dataclasses import asdict
import re
from . import knowledge_v2, technical_knowledge
from .action_knowledge import COLORS
from .answer_policy import normalize
from .index_store import read_corpus
from .semantic_routing import catalog, rank_distinct
from .semantic_selection import select, has, DIALOG_MARGIN
from .technical_reads import read_field
from .unified_routing import _result, MISSING_READ

# Same distinct-intent margin as the previously audited dialogue policy.
# Additional restriction on typed reads: no lower-ranked winner or near tie.
READ_MARGIN = DIALOG_MARGIN


def build_bank(base, pairs):
    """Same canonical candidate bank as 3D.4B, including distractors."""
    return technical_knowledge.replace_reads(
        knowledge_v2.replace_dialog(catalog(pairs), base.dialog), base.technical)


def _normalized_blocklist(base, pairs):
    # All legacy phrases not accepted by the exact engine remain unavailable.
    # Preserve the explicit action migration quarantine, including expansions.
    phrases = [p["question"] for p in pairs]
    for row in base.action_migration:
        q = row["phrase"]
        if row["target"] is None:
            phrases.extend(q.replace("{color}", color) for color in COLORS.values())
            phrases.extend(q.replace("{color_code}", str(code)) for code in range(8))
    return frozenset(normalize(q) for q in phrases)


def _trace(result, path, reason, *, ranked=(), selection=None):
    return dict(result=result, path=path, semantic=dict(
        reason=reason, top=list(ranked[:5]), selection=asdict(selection) if selection else None))


class SemanticRouter:
    def __init__(self, base, data_dir, score_provider):
        self.base = base
        self.corpus_hashes, pairs = read_corpus(data_dir)
        self.bank = build_bank(base, pairs)
        self.blocked = _normalized_blocklist(base, pairs)
        self.score_provider = score_provider

    def eligibility(self, request, exact):
        """Return None only for a novel, simple utterance worth ranking."""
        if exact["family"] is not None or exact["reason"] != "unrecognized":
            return "deterministic_result"
        if type(request) is not dict or set(request) != {"kind", "text"} or request["kind"] != "utterance":
            return "invalid_semantic_envelope"
        q = request["text"]
        if not isinstance(q, str) or not q.isprintable() or not 1 <= len(q) <= 180:
            return "invalid_semantic_text"
        norm = normalize(q)
        if norm in self.blocked:
            return "legacy_phrase_not_reactivated"
        # Allow a vocative "Qbo," and one terminal punctuation mark. No
        # interpolation, quotes, control characters, code or sentence chains.
        body = re.sub(r"^qbo, +", "", q.strip(), flags=re.IGNORECASE)
        if not re.fullmatch(r"[A-Za-zÀ-ÖØ-öø-ÿŒœÆæ]+(?:[ '\-’]+[A-Za-zÀ-ÖØ-öø-ÿŒœÆæ]+)* *[?!.]?", body):
            return "unsupported_semantic_shape"
        # Explicit historical/future/conditional requests cannot be answered
        # with a current snapshot. This is a conservative filter, not NLP proof.
        if has(norm, r"hier|demain|autrefois|auparavant|sera|seront|etait|etaient|si|lorsque|pendant|precedent|precedente|dernierement|apres"):
            return "unsupported_temporal_or_conditional"
        # No unit conversion or auxiliary electrical measurements are
        # registered. Do not silently substitute the field's native unit.
        if has(norm, r"millivolt|millivolts|kilovolt|kilovolts|milliampere|milliamperes|kilowatt|kilowatts|wattheure|wattheures|fahrenheit|kelvin|millimetre|millimetres|centimetre|centimetres|chargeur|regulateur|convertisseur"):
            return "unsupported_unit_or_component"
        # A question about a third person is not a request about Qbo just
        # because it also contains "tu" or "te".
        if has(norm, r"la personne|une personne|personne qui|quelqu un|celui qui|celle qui|son prenom|son nom|qui te parle|qui est devant toi"):
            return "third_party_reference"
        return None

    def route(self, request, *, snapshot=None, now_s=None):
        exact = self.base.route(request, snapshot=snapshot, now_s=now_s)
        blocked = self.eligibility(request, exact)
        if blocked:
            return _trace(exact, "deterministic" if blocked == "deterministic_result" else "abstained", blocked)
        text = request["text"]
        try:
            scores = self.score_provider(text)
        except Exception:
            # Nothing from an exception or an untrusted message is spoken.
            return _trace(exact, "abstained", "embedding_unavailable")
        try:
            ranked = rank_distinct(self.bank, scores)
        except (ValueError, TypeError, OverflowError):
            return _trace(exact, "abstained", "invalid_scores")
        decision = select(text, ranked, self.bank)
        fid = decision.candidate_id
        if fid is None:
            return _trace(exact, "abstained", decision.reason, ranked=ranked, selection=decision)
        top = ranked[0]
        if top["candidate_id"] != fid:
            return _trace(exact, "abstained", "not_global_top1", ranked=ranked, selection=decision)
        if decision.reason == "technical_selected" and len(ranked)>1 and top["score"]-ranked[1]["score"] < READ_MARGIN:
            return _trace(exact, "abstained", "ambiguous_read_rank", ranked=ranked, selection=decision)
        # Explicit allowlist by family AND canonical ID. Never dispatch an
        # arbitrary candidate, legacy entry, diagnostic, or action.
        if decision.reason == "dialog_selected" and top["family"] == "conversation" and fid in self.base.dialog["intents"]:
            response = self.base.dialog["intents"][fid]["response_variants"][0]
            result = _result("matched", "conversation", fid, response)
        elif decision.reason == "technical_selected" and top["family"] == "technical" and fid in self.base.technical["fields"]:
            reading = read_field(fid, {} if snapshot is None else snapshot, now_s,
                                 fields=self.base.technical["fields"])
            details = asdict(reading)
            if reading.reason == "matched":
                details["unit"] = self.base.technical["fields"][fid].unit
            result = _result(reading.reason, "technical", fid, reading.answer or MISSING_READ, details)
        else:
            return _trace(exact, "abstained", "candidate_not_permitted", ranked=ranked, selection=decision)
        return _trace(result, "semantic", decision.reason, ranked=ranked, selection=decision)
