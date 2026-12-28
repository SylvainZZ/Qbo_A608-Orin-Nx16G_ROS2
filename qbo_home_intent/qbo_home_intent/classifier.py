"""Compatibility classifier sharing the parser's action index and matching."""
from __future__ import annotations

import re
from pathlib import Path

from .execution_policy import CONTROL_ACTIONS, READ_ACTIONS
from .private_data import private_resource
from .reference import load_actions

INTENT_UNKNOWN, INTENT_CONTROL, INTENT_QUERY, INTENT_STATUS, INTENT_CANCEL = range(5)
CANCEL = re.compile(r"\b(annule|annuler|laisse tomber|oublie|ne fais rien)\b")
QUESTION = re.compile(r"\b(quelle|quel|combien|est ce|est il|est elle|sais tu|peux tu me dire)\b")
NEGATION = re.compile(r"\b(ne|pas|jamais|sans|sauf|ni|non)\b")
STATUS = re.compile(r"\b(statut|status|rapport|resume|bilan|recapitulatif)\b")


def matches(text, index):
    """Longest non-overlapping phrases, preserving every distinct occurrence.

    Full tokens only. Equal phrases retain all possible meanings.
    """
    found = []
    for phrase, values in index.items():
        for match in re.finditer(r"(?<!\w)" + re.escape(phrase) + r"(?!\w)", text):
            found.append((match.start(), match.end(), values))
    selected = []
    for start, end, values in sorted(found, key=lambda x: (-(x[1] - x[0]), x[0])):
        if not any(start < b and end > a for a, b, _ in selected):
            selected.append((start, end, values))
    return sorted(selected, key=lambda x: x[0])


def family(actions):
    if actions and actions <= CONTROL_ACTIONS:
        return INTENT_CONTROL
    if actions and actions <= READ_ACTIONS:
        return INTENT_QUERY
    return INTENT_UNKNOWN


class IntentClassifier:
    INTENT_UNKNOWN = INTENT_UNKNOWN
    INTENT_CONTROL = INTENT_CONTROL
    INTENT_QUERY = INTENT_QUERY
    INTENT_STATUS = INTENT_STATUS
    INTENT_CANCEL = INTENT_CANCEL

    def __init__(self, actions_path: Path | None = None):
        self._index = load_actions(actions_path or private_resource("config/actions.yaml"))

    def classify(self, normalized_text: str) -> int:
        if CANCEL.search(normalized_text):
            return INTENT_CANCEL
        actions = set().union(*(v for _, _, v in matches(normalized_text, self._index)))
        if QUESTION.search(normalized_text) and actions & CONTROL_ACTIONS:
            return INTENT_UNKNOWN
        return family(actions) if actions else (INTENT_STATUS if STATUS.search(normalized_text) else INTENT_UNKNOWN)
