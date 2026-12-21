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
                uncertain=False, speech_segments=[]) | fields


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


def _unknown_phrase(level, count):
    """Describe the emitted level, not an interpretation of the unknown message."""
    singular = {
        "ok": "Un diagnostic indique un état normal, mais je ne connais pas la signification précise de son message.",
        "warn": "Un diagnostic signale un avertissement dont je ne connais pas la signification.",
        "error": "Un diagnostic signale une erreur que je ne suis pas en mesure d’identifier précisément.",
        "stale": "Un diagnostic indique que des informations ne sont plus à jour, sans que je puisse préciser lesquelles.",
    }
    plural = {
        "ok": "indiquent un état normal, mais je ne connais pas la signification précise de leurs messages.",
        "warn": "signalent des avertissements dont je ne connais pas la signification.",
        "error": "signalent des erreurs que je ne suis pas en mesure d’identifier précisément.",
        "stale": "indiquent que des informations ne sont plus à jour, sans que je puisse préciser lesquelles.",
    }
    return singular[level] if count == 1 else f"{count} diagnostics " + plural[level]


PAN_REGISTER = "diagnostic.head_pan_joint.register"
TILT_REGISTER = "diagnostic.head_tilt_joint.register"


def _speech_segments(statuses, events):
    """Presentation only. The technical events and provenance are left intact.

    Equal events from the same hardware and with equal levels/values may share
    a spoken segment at the first occurrence. A specific audited pair of
    adjacent pan/tilt register errors is also formulated together. Unknown
    reports never join recognized events.
    """
    units, seen, equal, unknown = [], set(), {}, {}
    for ref, status in enumerate(statuses):
        if not status["event_indices"]:
            level = status["severity"]
            if level not in unknown:
                unknown[level] = dict(kind="unknown", level=level,
                                      event_indices=[], status_indices=[])
                units.append(unknown[level])
            unknown[level]["status_indices"].append(ref)
        for i in status["event_indices"]:
            if i in seen:
                continue
            seen.add(i)
            e = events[i]
            hardware = tuple(sorted({canonical(statuses[j]["key"].split("|")[0])
                                     for j in e["status_indices"]}))
            token = (hardware, e["intent_id"], tuple(e["possible_levels"]),
                     e["value"], e["unit"], e["response"])
            if token not in equal:
                equal[token] = dict(kind="event", event_indices=[], status_indices=[])
                units.append(equal[token])
            unit = equal[token]
            unit["event_indices"].append(i)
            unit["status_indices"].extend(e["status_indices"])

    def axis(unit):
        if unit["kind"] != "event" or len(unit["event_indices"]) != 1:
            return None
        e = events[unit["event_indices"][0]]
        if (e["intent_id"] in (PAN_REGISTER, TILT_REGISTER)
                and e["possible_levels"] == ["error"]
                and e["value"] is None and e["unit"] is None
                and all(canonical(statuses[j]["key"].split("|")[0]) == "qbo_dynamixel"
                        for j in e["status_indices"])):
            return e["intent_id"]
        return None

    segments = []
    pos = 0
    while pos < len(units):
        u = units[pos]
        indices = u["event_indices"]
        refs = sorted(set(u["status_indices"]))
        if u["kind"] == "unknown":
            text = _unknown_phrase(u["level"], len(refs))
        elif (pos+1 < len(units) and
              {axis(u), axis(units[pos+1])} == {PAN_REGISTER, TILT_REGISTER}):
            pos += 1
            other = units[pos]
            indices = indices + other["event_indices"]
            refs = sorted(set(refs + other["status_indices"]))
            text = "Mes deux servomoteurs de tête présentent une erreur de lecture de registre."
        else:
            e = events[indices[0]]
            text = e["response"]
            if len(indices) > 1:
                if e["intent_id"] == "diagnostic.orin_jtop.error":
                    text = (f"Mon contrôleur Orin signale une erreur de jtop dans {len(refs)} diagnostics distincts. "
                            "Je ne peux pas en préciser la cause.")
                else:
                    text += f" Cette information figure dans {len(refs)} diagnostics distincts."
        segments.append(dict(kind=u["kind"], text=text, event_indices=indices,
                             status_indices=refs))
        pos += 1
    return segments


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

        # No mandatory status count in speech; the counters remain structured.
        segments = _speech_segments(statuses, events)
        ambiguous = [i for i,e in enumerate(events) if len(e["possible_levels"]) > 1]
        uncertain = bool(ambiguous)
        if uncertain:
            segments.append(dict(kind="uncertainty",
                text="Le niveau exact de certains éléments des diagnostics composés reste indéterminé.",
                event_indices=ambiguous,
                status_indices=sorted({j for i in ambiguous for j in events[i]["status_indices"]})))
        differing_jtop = len(jtop_states) > 1
        if differing_jtop:
            indices = [i for i,e in enumerate(events)
                       if e["intent_id"].startswith("diagnostic.orin_jtop.")]
            segments.append(dict(kind="jtop_disagreement",
                text="Les indications de jtop diffèrent selon les diagnostics reçus.",
                event_indices=indices,
                status_indices=sorted({j for i in indices for j in events[i]["status_indices"]})))
        unknown_count = sum(unknown.values())
        reason = "unrecognized" if not events else "partial" if unknown_count else "matched"
        return _result(reason, response=" ".join(x["text"] for x in segments), speech_segments=segments, statuses=statuses,
                       events=events, received_count=n, unique_count=len(unique),
                       duplicates=n-len(unique),
                       merged_events=sum(len(s["event_indices"]) for s in statuses)-len(events),
                       unknown_count=unknown_count,
                       severity_counts={k: counts[k] for k in LEVEL_LABELS if counts[k]},
                       uncertain=uncertain or differing_jtop,
                       differing_jtop=differing_jtop)
