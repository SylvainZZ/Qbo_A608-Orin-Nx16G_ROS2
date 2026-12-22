"""Reviewed static wording selection, separate from routing and telemetry.

Memory describes replies generated, not speech actually played or user identity.
No persistence, timestamps, utterances, personal facts or action authority.
"""
from dataclasses import replace
import hashlib
import json
from pathlib import Path
from threading import Lock
from types import MappingProxyType

from .response_quality import _unique, _speech

POLICIES = ("fixed", "cycle")
DEFAULT_POLICY = "fixed"


def fingerprint(intents):
    pairs = {fid: item["response_variants"] for fid, item in intents.items()}
    return hashlib.sha256(json.dumps(pairs, sort_keys=True, ensure_ascii=False,
                                     separators=(",", ":")).encode("utf-8")).hexdigest()


class PresentationMemory:
    """Bounded, process-local last generated variant per approved intent.

    snapshot() returns an independent copy. No external mutation or ROS access.
    """
    def __init__(self, sizes):
        self._sizes = MappingProxyType(dict(sizes))
        self._last = {}
        self._lock = Lock()
        self._alternates = 0

    def next_index(self, intent_id):
        with self._lock:
            size = self._sizes[intent_id]
            index = (self._last.get(intent_id, -1) + 1) % size
            self._last[intent_id] = index
            self._alternates += int(index != 0)
            return index

    def snapshot(self):
        with self._lock:
            return dict(self._last)

    def metrics(self):
        with self._lock:
            return {"Presentation remembered intents": len(self._last),
                    "Presentation alternate replies": self._alternates}


class ResponseVariation:
    def __init__(self, path, intents, policy=DEFAULT_POLICY):
        if policy not in POLICIES:
            raise ValueError("Invalid response policy")
        data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique)
        if (type(data) is not dict or set(data) != {"schema_version", "response_sha256", "review"}
                or type(data["schema_version"]) is not int or data["schema_version"] != 1
                or data["response_sha256"] != fingerprint(intents)):
            raise ValueError("Unreviewed conversation responses")
        review = data["review"]
        if type(review) is not dict or set(review) != set(intents):
            raise ValueError("Incomplete conversation review")
        choices = {}
        for fid, item in intents.items():
            variants = item["response_variants"]
            decision = review[fid]
            if (item["family"] != "conversation" or item["response_contract"] != "static_dialog_only"
                    or len(variants) != 2 or type(decision) is not dict
                    or set(decision) != {"cycle", "reason"} or type(decision["cycle"]) is not bool
                    or not _speech(decision["reason"])):
                raise ValueError("Invalid conversation review")
            if decision["cycle"]:
                if not all(_speech(v) for v in variants) or len(set(variants)) != 2:
                    raise ValueError("Invalid cyclic response")
                choices[fid] = tuple(variants)
        self.policy = policy
        self.choices = MappingProxyType(choices)
        self.memory = PresentationMemory({fid: len(v) for fid, v in choices.items()})

    def apply(self, reply):
        if (self.policy != "cycle" or not reply.success or reply.family != "conversation"
                or reply.reason != "matched" or reply.path not in ("deterministic", "semantic")
                or getattr(reply, "authorized", False) is not False
                or getattr(reply, "executed", False) is not False):
            return reply
        variants = self.choices.get(reply.intent_id)
        if variants is None or reply.response_text != variants[0]:
            return reply
        index = self.memory.next_index(reply.intent_id)
        return replace(reply, response_text=variants[index])

    def metrics(self):
        return {"Response policy": self.policy, "Presentation cyclic intents": len(self.choices),
                **self.memory.metrics()}
