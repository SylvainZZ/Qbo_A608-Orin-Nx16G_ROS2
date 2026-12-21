"""Offline diagnostic knowledge V2. No ROS, model, execution or production routing."""
import hashlib
import json
from pathlib import Path
import re
import unicodedata
from dataclasses import dataclass

LEVELS = ("ok", "warn", "error", "stale")
QUARANTINE = {"qboard2_pending", "orin_contract_changed", "ax_power_not_measured",
              "no_exact_current_event"}


def canonical(value):
    return " ".join(unicodedata.normalize("NFC", value).casefold().split()) if isinstance(value, str) else ""


def level_name(value):
    if type(value) is int and 0 <= value < len(LEVELS):
        return LEVELS[value]
    if type(value) is bytes and len(value) == 1:
        return level_name(value[0])
    if isinstance(value, str):
        return {"info": "ok", **{x: x for x in LEVELS}}.get(canonical(value))
    return None


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read_json(path):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            require(key not in result, f"Duplicate JSON key: {key}")
            result[key] = value
        return result
    return json.loads(Path(path).read_text(encoding="utf-8"), object_pairs_hook=unique)


def digest(path):
    # Git checkout line-ending policy does not alter source provenance.
    return hashlib.sha256(Path(path).read_text(encoding="utf-8").encode("utf-8")).hexdigest()


def fields(obj, names):
    require(isinstance(obj, dict) and set(obj) == set(names.split()), f"Invalid fields: {names}")


@dataclass(frozen=True)
class Decision:
    reason: str
    intent_id: str | None = None
    response: str | None = None


class DiagnosticKnowledge:
    def __init__(self, directory):
        root = read_json(Path(directory) / "intents.json")
        fields(root, "schema_version source_commit source_sha256 intents")
        require(root["schema_version"] == 1 and type(root["schema_version"]) is int, "Unknown schema")
        require(isinstance(root["source_commit"], str) and re.fullmatch(r"[a-f0-9]{40}", root["source_commit"]), "Invalid source commit")
        self.sources = root["source_sha256"]
        require(isinstance(self.sources, dict) and self.sources, "Missing sources")
        for path, sha in self.sources.items():
            require(not Path(path).is_absolute() and ".." not in Path(path).parts and
                    isinstance(sha, str) and re.fullmatch(r"[a-f0-9]{64}", sha), "Invalid source provenance")
        self.items = {}
        self.lookup = {}
        require(isinstance(root["intents"], list) and root["intents"], "Missing intents")
        for item in root["intents"]:
            fields(item, "id family domain source event response_variants")
            identity = item["id"]
            require(isinstance(identity, str) and re.fullmatch(r"diagnostic\.[a-z0-9_]+\.[a-z0-9_]+", identity)
                    and identity.split(".")[1] == item["domain"] and item["family"] == "diagnostic", "Invalid intent")
            require(identity not in self.items, f"Duplicate ID {identity}")
            source, event = item["source"], item["event"]
            fields(source, "hardware_id status_names code lines")
            fields(event, "severity message")
            require(source["code"] in self.sources and isinstance(source["lines"], list) and source["lines"]
                    and all(type(n) is int and n > 0 for n in source["lines"]), "Invalid source evidence")
            hw = canonical(source["hardware_id"])
            names = source["status_names"]
            message, severity = canonical(event["message"]), event["severity"]
            require(hw and message and severity in LEVELS and isinstance(names, list) and names and
                    all(canonical(n) and "|" not in n for n in names) and "|" not in hw, "Invalid source or event")
            responses = item["response_variants"]
            require(isinstance(responses, list) and responses and
                    all(isinstance(s, str) and s.strip() and not any(c in s for c in "{}\r\n") for s in responses)
                    and len(set(responses)) == len(responses), "Invalid static response")
            self.items[identity] = item
            for name in names:
                key = (hw, canonical(name), severity, message)
                require(key not in self.lookup, f"Duplicate diagnostic event: {key}")
                self.lookup[key] = identity

    def resolve(self, key, severity, message, variant_index=0):
        if not isinstance(key, str) or key.count("|") != 1 or not canonical(message):
            return Decision("invalid_input")
        hw, name = map(canonical, key.split("|"))
        level = level_name(severity)
        if not hw or not name or level is None:
            return Decision("invalid_input")
        identity = self.lookup.get((hw, name, level, canonical(message)))
        if identity is None:
            return Decision("unknown_event")
        responses = self.items[identity]["response_variants"]
        if type(variant_index) is not int or not 0 <= variant_index < len(responses):
            return Decision("invalid_variant")
        return Decision("matched", identity, responses[variant_index])

    def verify_sources(self, root):
        for path, expected in self.sources.items():
            require(digest(Path(root) / path) == expected, f"Source changed: {path}")
        for item in self.items.values():
            source = item["source"]
            lines = (Path(root) / source["code"]).read_text(encoding="utf-8").splitlines()
            needle = '"' + item["event"]["message"] + '"'
            require(all(n <= len(lines) and needle in lines[n-1] for n in source["lines"]),
                    f"Source message not witnessed: {item['id']}")

    def verify_migration(self, directory, data_dir):
        ledger = read_json(Path(directory) / "migration.json")
        fields(ledger, "schema_version legacy_sha256 variants")
        require(type(ledger["schema_version"]) is int and ledger["schema_version"] == 1, "Unknown migration schema")
        originals, hashes = {}, {}
        for path in sorted(Path(data_dir).glob("*.json")):
            for row, item in enumerate(read_json(path)):
                meta = item["meta"]
                if meta.get("intent_kind") != "diagnostic":
                    continue
                hashes[path.name] = digest(path)
                for variant, message in enumerate(item["question_variants"]):
                    originals[path.name, row, variant] = (meta["domain"], level_name(meta["severity_min"]), message)
        require(originals and hashes == ledger["legacy_sha256"], "Legacy corpus changed or empty")
        seen, counts = set(), {"mapped": 0}
        for entry in ledger["variants"]:
            fields(entry, "file row variant domain severity message target quarantine")
            key = entry["file"], entry["row"], entry["variant"]
            require(key in originals and key not in seen and originals[key] ==
                    (entry["domain"], entry["severity"], entry["message"]), "Invalid legacy variant")
            seen.add(key)
            target, quarantine = entry["target"], entry["quarantine"]
            if target:
                require(quarantine is None and target in self.items, "Invalid migration target")
                item = self.items[target]
                require(item["domain"] == entry["domain"] and item["event"]["severity"] == entry["severity"]
                        and canonical(item["event"]["message"]) == canonical(entry["message"]), "Migration target mismatch")
            else:
                require(target is None and quarantine in QUARANTINE, "Invalid quarantine")
            counts[quarantine or "mapped"] = counts.get(quarantine or "mapped", 0) + 1
        require(seen == set(originals), "Untracked legacy diagnostic variants")
        return counts
