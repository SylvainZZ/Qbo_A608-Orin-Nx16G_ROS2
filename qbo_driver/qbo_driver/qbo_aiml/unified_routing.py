"""Experimental four-family dispatcher, without ROS, models or side effects.

The caller supplies typed diagnostics or an utterance, and separately supplies
trusted telemetry. Shape checks do not authenticate the caller or its data.
"""
from dataclasses import asdict
from pathlib import Path

from . import knowledge_v2, technical_knowledge
from .action_knowledge import ActionKnowledge, canonical
from .diagnostic_synthesis import DiagnosticSynthesis
from .technical_reads import normalize_phrase, read_field

UNKNOWN = "Je ne sais pas répondre à cette question."
MISSING_READ = "Je ne dispose pas actuellement des données nécessaires pour te répondre."
NOSE_UNAVAILABLE = (
    "Je ne dispose pas actuellement des informations nécessaires pour vérifier le fonctionnement de mon nez."
)

# Previously restricted whole-utterance aliases from phase 2, not general
# synonym replacement or an embedding-driven permission.
IDENTITY_ALIASES = (
    "Parle-moi un peu de toi", "Parle-moi de toi", "Peux-tu me parler de toi",
    "Présente-toi s'il te plaît", "Est-ce que tu peux te présenter",
    "Quel est ton prénom ?", "C'est quoi ton prénom ?", "Comment tu t'appelles ?",
    "Comment t'appelles-tu ?", "Quel est ton nom ?",
)
NOSE_STATUS_ALIASES = (
    "Est-ce que ton nez fonctionne correctement ?", "Ton nez fonctionne-t-il ?",
    "Ton nez fonctionne ?", "Le nez fonctionne", "État du nez", "Statut LED nez",
    "Est-ce que la LED du nez marche", "Est-ce que ton nez fonctionne ?",
    "Quelle est la couleur du nez",
)


def _result(reason, family=None, intent_id=None, response=None, details=None):
    return dict(family=family, intent_id=intent_id, reason=reason,
                response=response, details=details,
                # Neither recognition nor a spoken response authorizes an action.
                authorized=False, executed=False)


class UnifiedRouter:
    def __init__(self, knowledge_dir, data_dir, source_root):
        root = Path(knowledge_dir)
        self.dialog = knowledge_v2.load_knowledge(root / "conversation", data_dir)
        self.technical = technical_knowledge.load_knowledge(root / "technical_reads", data_dir)
        self.actions = ActionKnowledge(root / "actions")
        self.diagnostics = DiagnosticSynthesis(root / "diagnostics")
        self.actions.verify_sources(source_root)
        self.action_migration = self.actions.verify_migration(data_dir)
        self.diagnostics.verify_sources(source_root)

        self.dialog_exact = {}
        for fid, entry in self.dialog["intents"].items():
            for phrase in entry["question_variants"]:
                self._add_dialog(phrase, fid)
        for phrase in IDENTITY_ALIASES:
            self._add_dialog(phrase, "conversation.identity")
        self.nose_status = frozenset(map(canonical, NOSE_STATUS_ALIASES))
        # Check all dialogue and read aliases, including blocked reads. A
        # collision is a registry error, never a preferred family.
        candidates = [
            q for entry in self.dialog["intents"].values()
            for q in entry["question_variants"]
        ] + list(IDENTITY_ALIASES) + list(NOSE_STATUS_ALIASES) + [
            q for field in self.technical["fields"].values() for q in field.phrases
        ]
        for phrase in candidates:
            if len(self._matches(phrase)) != 1:
                raise ValueError(f"Ambiguous or invalid routing alias: {phrase!r}")

    def _add_dialog(self, phrase, fid):
        key = canonical(phrase)
        if (key is None or fid not in self.dialog["intents"] or
                (key in self.dialog_exact and self.dialog_exact[key] != fid)):
            raise ValueError("Invalid or conflicting dialogue alias")
        self.dialog_exact[key] = fid

    def _matches(self, text):
        key = canonical(text)
        if key is None:
            return []
        hits = []
        if key in self.dialog_exact:
            hits.append(("conversation", self.dialog_exact[key]))
        field = self.technical["exact"].get(normalize_phrase(text))
        if field is not None:
            hits.append(("technical", field))
        if key in self.nose_status:
            hits.append(("technical", None))
        action = self.actions.resolve(text)
        if action is not None:
            hits.append(("action", action))
        return hits

    def route(self, request, *, snapshot=None, now_s=None):
        """Strict envelope; never infer a diagnostic or action from a free message.

        The clock and snapshot are supplied independently by the eventual trusted
        adapter, not taken from the utterance or a user-supplied context JSON.
        The diagnostic envelope is only for that adapter, not a public text API.
        """
        if type(request) is not dict:
            return _result("invalid_request")
        kind = request.get("kind")
        if kind == "diagnostics":
            if set(request) != {"kind", "batch"}:
                return _result("invalid_request")
            details = self.diagnostics.synthesize(request["batch"])
            return _result(details["reason"], "diagnostic",
                           response=details["response"], details=details)
        if kind != "utterance" or set(request) != {"kind", "text"}:
            return _result("invalid_request")
        text = request["text"]
        if not isinstance(text, str) or not text.strip() or len(text) > 400:
            return _result("invalid_request")
        # No quotes, embedded line breaks, mixed punctuation or invisible control
        # characters can disappear during normalization and produce a command.
        hits = self._matches(text)
        if not hits:
            return _result("unrecognized", response=UNKNOWN)
        if len(hits) != 1:
            return _result("ambiguous_family", response=UNKNOWN)
        family, target = hits[0]
        if family == "conversation":
            entry = self.dialog["intents"][target]
            # Fixed first audited variant for repeatability in this phase.
            return _result("matched", family, target, entry["response_variants"][0])
        if family == "action":
            proposal = target.as_dict()
            return _result(proposal["status"], family, target.action_id,
                           details=proposal)
        if target is None:
            return _result("unregistered_field", family, response=NOSE_UNAVAILABLE)
        decision = read_field(target, {} if snapshot is None else snapshot, now_s,
                              fields=self.technical["fields"])
        details = asdict(decision)
        if decision.reason == "matched":
            details["unit"] = self.technical["fields"][target].unit
        return _result(decision.reason, family, target,
                       decision.answer or MISSING_READ, details)
