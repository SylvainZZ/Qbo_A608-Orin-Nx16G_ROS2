"""Experimental deterministic synthesis of a batch selected by the caller.

No ROS, speech, model, time window, alarm policy, or state mutation.
The caller owns priority, freshness, selection and delivery.
"""
from collections import Counter
from .diagnostic_knowledge import canonical, level_name
from .dynamic_diagnostics import DynamicDiagnostics, MAX_MESSAGE

MAX_STATUSES = 16
LEVEL_LABELS = {"ok": "normal", "warn": "avertissement",
                "error": "erreur", "stale": "données périmées"}
# The same jtop state is reported by several categories of the same Orin.
# Opaque errors are excluded: equal spoken text may hide distinct details.
SHARED_JTOP = frozenset("diagnostic.orin_jtop." + x
                        for x in ("waiting", "expired", "disconnected"))


def _result(reason, **fields):
    return dict(reason=reason, response=None, statuses=[], events=[],
                received_count=0, unique_count=0, duplicates=0,
                merged_events=0, unknown_count=0, severity_counts={},
                uncertain=False) | fields


def _parse_status(value):
    if type(value) is not dict or set(value) != {"key", "severity", "message"}:
        return None
    key, message = value["key"], value["message"]
    level = level_name(value["severity"])
    if (not isinstance(key, str) or not 1 <= len(key) <= 512
            or key.count("|") != 1 or not key.isprintable()
            or not all(canonical(x) for x in key.split("|"))
            or not isinstance(message, str) or not message.strip()
            or len(message) > MAX_MESSAGE or not message.isprintable()
            or level not in LEVEL_LABELS):
        return None
    identity = tuple(canonical(x) for x in key.split("|"))
    return identity, level, message


def _count_phrase(counts):
    parts = [f"{counts[level]} état" + ("s" if counts[level] > 1 else "")
             + f" au niveau {label}" for level, label in LEVEL_LABELS.items()
             if counts[level]]
    return ", ".join(parts[:-1]) + " et " + parts[-1] if len(parts) > 1 else parts[0]


class DiagnosticSynthesis:
    def __init__(self, knowledge_dir):
        self.registry = DynamicDiagnostics(knowledge_dir)

    def verify_sources(self, source_root):
        self.registry.verify_sources(source_root)

    def synthesize(self, batch):
        """One selected observation per source/status, with exact duplicates allowed.

        Unknown observations are explicit in the result and in speech. Contradictory
        observations for one status reject the batch rather than selecting a winner.
        """
        if not isinstance(batch, (list, tuple)):
            return _result("invalid_batch")
        n = len(batch)
        if not n:
            return _result("empty_batch")
        if n > MAX_STATUSES:
            return _result("batch_too_large", received_count=n)
        unique = {}
        for index, item in enumerate(batch):
            parsed = _parse_status(item)
            if parsed is None:
                return _result("invalid_status", received_count=n, invalid_index=index)
            identity, severity, msg = parsed
            if identity in unique:
                prev = unique[identity]
                if (severity, msg) != (prev["severity"], prev["message"]):
                    return _result("conflicting_status", received_count=n,
                                   conflicting_indices=[prev["indices"][0], index])
                prev["indices"].append(index)
            else:
                unique[identity] = dict(key=item["key"], severity=severity,
                                        message=msg, indices=[index])

        statuses, events, shared, unknown = [], [], {}, Counter()
        counts = Counter()
        jtop_states = set()
        for identity, item in unique.items():
            severity = item["severity"]
            counts[severity] += 1
            decision = self.registry.resolve(item["key"], severity, item["message"])
            status = dict(key=item["key"], severity=severity, indices=item["indices"],
                          reason=decision.reason, event_indices=[])
            statuses.append(status)
            if not decision.events:
                unknown[severity] += 1
            for event in decision.events:
                ref = len(statuses) - 1
                token = (identity[0], event.intent_id, event.possible_levels,
                         event.response, event.value, event.unit)
                if event.intent_id.startswith("diagnostic.orin_jtop."):
                    jtop_states.add((event.intent_id, event.possible_levels))
                # Only collapse known shared jtop states; never merge different
                # servos, numeric measurements, unknown errors or opaque text.
                if event.intent_id in SHARED_JTOP and token in shared:
                    i = shared[token]
                    events[i]["status_indices"].append(ref)
                else:
                    i = len(events)
                    events.append(dict(intent_id=event.intent_id,
                                       possible_levels=list(event.possible_levels),
                                       value=event.value, unit=event.unit,
                                       response=event.response, status_indices=[ref]))
                    if event.intent_id in SHARED_JTOP:
                        shared[token] = i
                status["event_indices"].append(i)

        # The level counts are counts of unique *statuses*, never fault counts.
        # Keep the caller's order, with no autonomous priority or suppression.
        parts = []
        if n > 1:
            parts.append("J’ai reçu " + _count_phrase(counts) + ".")
        seen = set()
        announced_unknown = set()
        for status in statuses:
            if not status["event_indices"]:
                level = status["severity"]
                if level not in announced_unknown:
                    count = unknown[level]
                    label = "un diagnostic" if count == 1 else f"{count} diagnostics"
                    parts.append("Je ne peux pas interpréter " + label + " au niveau "
                                 + LEVEL_LABELS[level] + ".")
                    announced_unknown.add(level)
            for i in status["event_indices"]:
                if i not in seen:
                    parts.append(events[i]["response"])
                    seen.add(i)
        uncertain = any(len(e["possible_levels"]) > 1 for e in events)
        if uncertain:
            parts.append("Le niveau exact de certains éléments des diagnostics composés reste indéterminé.")
        differing_jtop = len(jtop_states) > 1
        if differing_jtop:
            parts.append("Les indications de jtop diffèrent selon les diagnostics reçus.")
        unknown_count = sum(unknown.values())
        reason = "unrecognized" if not events else "partial" if unknown_count else "matched"
        return _result(reason, response=" ".join(parts), statuses=statuses,
                       events=events, received_count=n, unique_count=len(unique),
                       duplicates=n-len(unique),
                       merged_events=sum(len(s["event_indices"]) for s in statuses)-len(events),
                       unknown_count=unknown_count,
                       severity_counts={k: counts[k] for k in LEVEL_LABELS if counts[k]},
                       uncertain=uncertain or differing_jtop,
                       differing_jtop=differing_jtop)
