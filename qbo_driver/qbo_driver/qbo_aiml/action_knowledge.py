"""Offline, non-executable action recognition candidate. No ROS or model calls."""
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re
import unicodedata

SET_COLOR = "action.nose.set_color"
TEST_LEDS = "action.nose.test_leds"
COLORS = dict(off="éteint", red="rouge", blue="bleu", violet="violet",
              green="vert", yellow="jaune", magenta="magenta", white="blanc")
CODES = tuple(COLORS)


def canonical(text):
    """Finite whole-utterance match, never a substring or fuzzy action."""
    if not isinstance(text, str) or not text or len(text) > 180:
        return None
    if any(unicodedata.category(c).startswith("C") for c in text):
        return None
    t = text.strip().lower().replace("’", "'")
    t = "".join(c for c in unicodedata.normalize("NFD", t)
                if unicodedata.category(c) != "Mn")
    t = re.sub(r" +([?!.])$", r"\1", t)
    if not re.fullmatch(r"[a-z]+(?:[ '\-]+[a-z]+)*[?!.]?", t):
        return None
    return " ".join(re.sub(r"['-]", " ", t.rstrip("?!.")).split())


def digest(path):
    # Textual fingerprint independent of CRLF and final newline convention.
    return hashlib.sha256(Path(path).read_text(encoding="utf-8").rstrip("\n").encode()).hexdigest()


@dataclass(frozen=True)
class ActionProposal:
    action_id: str
    color: str | None = None

    def as_dict(self):
        return dict(action_id=self.action_id,
                    arguments={"color": self.color} if self.color is not None else {},
                    status="blocked_pending_qboard2_audit", authorized=False,
                    executed=False, response=None)


class ActionKnowledge:
    def __init__(self, knowledge_dir):
        self.directory = Path(knowledge_dir)
        d = json.loads((self.directory / "intents.json").read_text(encoding="utf-8"))
        if set(d) != {"schema", "sources", "colors", "set_color", "test_leds"} or d["schema"] != 1 or d["colors"] != COLORS:
            raise ValueError("Invalid action registry")
        self.sources = d["sources"]
        if set(self.sources) != {"qbo_msgs/msg/Nose.msg", "qbo_msgs/srv/TestLeds.srv",
                                "qbo_arduqbo/src/controllers/nose_controller.cpp"}:
            raise ValueError("Invalid source inventory")
        self._phrases = {}
        def add(text, proposal):
            key = canonical(text)
            if not key or (key in self._phrases and self._phrases[key] != proposal):
                raise ValueError(f"Invalid or conflicting phrase {text!r}")
            self._phrases[key] = proposal
        if set(d["set_color"]) != {"fixed", "templates"}:
            raise ValueError("Invalid color schema")
        for entry in d["set_color"]["fixed"]:
            if set(entry) != {"phrase", "color"} or entry["color"] not in COLORS:
                raise ValueError("Invalid color entry")
            add(entry["phrase"], ActionProposal(SET_COLOR, entry["color"]))
        for template in d["set_color"]["templates"]:
            if not isinstance(template, str) or template.count("{color}") != 1:
                raise ValueError("Invalid color template")
            for color, label in COLORS.items():
                if color != "off":
                    add(template.replace("{color}", label), ActionProposal(SET_COLOR, color))
        for phrase in d["test_leds"]:
            add(phrase, ActionProposal(TEST_LEDS))
        if not self._phrases:
            raise ValueError("Empty action registry")

    def resolve(self, text):
        return self._phrases.get(canonical(text))

    @property
    def phrase_count(self):
        return len(self._phrases)

    def verify_sources(self, source_root):
        for relative, proof in self.sources.items():
            path = Path(source_root) / relative
            content = path.read_text(encoding="utf-8")
            if digest(path) != proof["sha256"] or not all(w in content for w in proof["witnesses"]):
                raise ValueError(f"Source drift: {relative}")
        msg = (Path(source_root) / "qbo_msgs/msg/Nose.msg").read_text()
        for code, color in enumerate(CODES):
            if f"# {code} = {color.capitalize()}" not in msg:
                raise ValueError("Wire color mapping changed")

    def verify_migration(self, data_dir):
        """Check all legacy actions, including quarantined phrases, exactly once."""
        data_dir = Path(data_dir)
        ledger = json.loads((self.directory / "migration.json").read_text(encoding="utf-8"))
        if ledger["schema"] != 1 or ledger["source"] != "qa_nose_ch.json":
            raise ValueError("Invalid migration header")
        path = data_dir / ledger["source"]
        if digest(path) != ledger["sha256"]:
            raise ValueError("Action corpus drift")
        expected = {}
        for file in sorted(data_dir.glob("*.json")):
            for i, row in enumerate(json.loads(file.read_text(encoding="utf-8"))):
                if row.get("meta", {}).get("intent_kind") not in {"set", "test", "command"}:
                    for q in row["question_variants"]:
                        if self.resolve(q) is not None:
                            raise ValueError(f"Non-action collision: {file.name}:{i}: {q}")
                    continue
                if file != path:
                    raise ValueError(f"Unmigrated action source: {file}")
                for j, phrase in enumerate(row["question_variants"]):
                    expected[i, j] = (phrase, row)
        for entry in ledger["variants"]:
            key = entry["row"], entry["variant"]
            if key not in expected:
                raise ValueError("Duplicate or unknown migration key")
            phrase, row = expected.pop(key)
            if phrase != entry["phrase"]:
                raise ValueError("Migration phrase mismatch")
            target, args = entry["target"], entry["arguments"]
            if target is None:
                if args is not None or entry["reason"] == "mapped":
                    raise ValueError("Invalid quarantine")
                samples = [phrase]
                for label in COLORS.values():
                    samples.append(phrase.replace("{color}", label))
                for code in range(8):
                    samples.append(phrase.replace("{color_code}", str(code)))
                if any(self.resolve(q) for q in samples):
                    raise ValueError("Quarantine collision")
            else:
                if entry["reason"] != "mapped":
                    raise ValueError("Invalid mapped reason")
                kind = row["meta"]["intent_kind"]
                if target == SET_COLOR and kind == "set":
                    raw = row["intent"]["params"]["color"]
                    if raw == "{color}" and args == {"color": "{color}"}:
                        for color, label in COLORS.items():
                            if color != "off" and self.resolve(phrase.replace("{color}", label)) != ActionProposal(target, color):
                                raise ValueError("Template migration mismatch")
                        if self.resolve(phrase):
                            raise ValueError("Literal placeholder accepted")
                    elif type(raw) is int and 0 <= raw < len(CODES) and args == {"color": CODES[raw]}:
                        if self.resolve(phrase) != ActionProposal(target, CODES[raw]):
                            raise ValueError("Fixed migration mismatch")
                    else:
                        raise ValueError("Invalid legacy color binding")
                elif target == TEST_LEDS and kind == "test" and args == {}:
                    if self.resolve(phrase) != ActionProposal(target):
                        raise ValueError("Test migration mismatch")
                else:
                    raise ValueError("Invalid legacy action binding")
        if expected or not ledger["variants"]:
            raise ValueError("Incomplete migration")
        return ledger["variants"]
