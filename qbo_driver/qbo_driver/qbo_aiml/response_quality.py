"""Reviewed V2 wording extensions, independent of the pinned semantic bank."""
from dataclasses import replace
import json
from pathlib import Path
from types import MappingProxyType

from .action_knowledge import canonical
from .answer_policy import normalize


def _unique(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("Duplicate presentation key")
        result[key] = value
    return result


def _speech(text):
    return (type(text) is str and 0 < len(text) <= 400 and text == text.strip()
            and text.isprintable() and not any(c in text for c in "{}:"))


class ResponseQuality:
    def __init__(self, path, router):
        data = json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=_unique)
        if (type(data) is not dict or set(data) != {"schema_version", "identity_aliases", "missing_reads"}
                or type(data["schema_version"]) is not int or data["schema_version"] != 1):
            raise ValueError("Invalid presentation schema")
        missing, aliases = data["missing_reads"], data["identity_aliases"]
        if (type(missing) is not dict or set(missing) != set(router.base.technical["fields"])
                or not all(_speech(s) for s in missing.values())
                or len(set(missing.values())) != len(missing)):
            raise ValueError("Incomplete or invalid missing-read wording")
        if type(aliases) is not list or not aliases or len(aliases) > 32:
            raise ValueError("Invalid identity extensions")
        keys = set()
        for phrase in aliases:
            key = canonical(phrase)
            if (not _speech(phrase) or key is None or key in keys
                    or normalize(phrase) in router.blocked or router.base._matches(phrase)):
                raise ValueError("Conflicting or quarantined identity extension")
            keys.add(key)
        # Validate all entries before publishing any change to the exact map.
        for phrase in aliases:
            router.base._add_dialog(phrase, "conversation.identity")
        self.aliases = tuple(aliases)
        self.missing_reads = MappingProxyType(dict(missing))

    def apply(self, reply):
        if (reply.success and reply.family == "technical" and reply.reason == "missing_data"
                and reply.intent_id in self.missing_reads):
            return replace(reply, response_text=self.missing_reads[reply.intent_id])
        return reply
