"""Version 1 in-process AIML contract; NOT a ROS or JSON trust boundary.

Only a future trusted adapter may construct observations. A Python type,
source label or timestamp cannot authenticate a remote producer. The clock
is local monotonic time; no wall/ROS time conversion is performed here.
"""
from dataclasses import dataclass
import time

from .diagnostic_synthesis import MAX_STATUSES
from .integration_contract import MAX_TEXT, MAX_RESPONSE, project
from .technical_reads import finite_number, read_field
from .unified_routing import MISSING_READ

SCHEMA_VERSION = 1
DIAGNOSTIC_MAX_AGE_S = 5.0
READ_FAILURES = frozenset(("missing_data", "stale_data", "wrong_source",
    "wrong_unit", "wrong_frame", "invalid_sample", "invalid_value",
    "out_of_bounds", "invalid_timestamp", "invalid_clock", "invalid_snapshot"))
Scalar = float | int | bool | str | None


@dataclass(frozen=True)
class Utterance:
    text: str
    version: int = SCHEMA_VERSION


@dataclass(frozen=True)
class DiagnosticObservation:
    key: str
    severity: str
    message: str
    observed_at_s: float


@dataclass(frozen=True)
class DiagnosticBatch:
    observations: tuple[DiagnosticObservation, ...]
    version: int = SCHEMA_VERSION


@dataclass(frozen=True)
class TelemetrySample:
    field_id: str
    source: str
    key: str
    unit: str
    value: Scalar
    observed_at_s: float
    valid: bool = True
    frame: str | None = None

    def routing_sample(self):
        return dict(source=self.source, key=self.key, unit=self.unit, value=self.value,
                    observed_at_s=self.observed_at_s, valid=self.valid, frame=self.frame)


@dataclass(frozen=True)
class TelemetrySnapshot:
    samples: tuple[TelemetrySample, ...] = ()


@dataclass(frozen=True)
class DiagnosticStatus:
    key: str
    severity: str
    reason: str
    indices: tuple[int, ...]
    event_indices: tuple[int, ...]
    observed_at_s: tuple[float, ...]


@dataclass(frozen=True)
class DiagnosticEvent:
    intent_id: str
    possible_levels: tuple[str, ...]
    value: Scalar
    unit: str | None
    response: str
    status_indices: tuple[int, ...]


@dataclass(frozen=True)
class SpeechSegment:
    kind: str
    text: str
    event_indices: tuple[int, ...]
    status_indices: tuple[int, ...]


@dataclass(frozen=True)
class DiagnosticSummary:
    received_count: int
    unique_count: int
    duplicates: int
    merged_events: int
    unknown_count: int
    severity_counts: tuple[tuple[str, int], ...]
    uncertain: bool
    statuses: tuple[DiagnosticStatus, ...]
    events: tuple[DiagnosticEvent, ...]
    speech_segments: tuple[SpeechSegment, ...]


@dataclass(frozen=True)
class StructuredReply:
    success: bool
    response_text: str
    reason: str
    family: str | None = None
    intent_id: str | None = None
    path: str | None = None
    telemetry: TelemetrySample | None = None
    diagnostics: DiagnosticSummary | None = None
    version: int = SCHEMA_VERSION
    authorized: bool = False
    executed: bool = False


def _fail(reason):
    return StructuredReply(False, "", reason)


def _speech(text):
    return (type(text) is str and 0 < len(text) <= MAX_RESPONSE
            and bool(text.strip()) and text.isprintable()
            and "{" not in text and "}" not in text)


def _bounded(value, limit=512, empty=False):
    return (type(value) is str and len(value) <= limit and
            (empty and value == "" or bool(value.strip()) and value.isprintable()))


def _fresh(stamp, now, max_age):
    return finite_number(stamp) and 0 <= stamp <= now and now - stamp <= max_age


def _snapshot(context, fields):
    if (type(context) is not TelemetrySnapshot or type(context.samples) is not tuple
            or len(context.samples) > len(fields)):
        raise ValueError("Invalid snapshot")
    samples = {}
    for item in context.samples:
        if (type(item) is not TelemetrySample or type(item.field_id) is not str
                or item.field_id not in fields or item.field_id in samples
                or not _bounded(item.source) or not _bounded(item.key)
                or not _bounded(item.unit, 32, True)
                or (item.frame is not None and not _bounded(item.frame))
                or type(item.valid) is not bool
                or type(item.value) not in (int, float, bool, str, type(None))
                or (isinstance(item.value, str) and len(item.value) > 80)
                or type(item.observed_at_s) not in (int, float)):
            raise ValueError("Invalid sample shape")
        samples[item.field_id] = item
    return samples


def _summary(details, observations):
    return DiagnosticSummary(
        details["received_count"], details["unique_count"], details["duplicates"],
        details["merged_events"], details["unknown_count"],
        tuple(details["severity_counts"].items()), details["uncertain"],
        tuple(DiagnosticStatus(s["key"], s["severity"], s["reason"], tuple(s["indices"]),
              tuple(s["event_indices"]), tuple(observations[i].observed_at_s for i in s["indices"]))
              for s in details["statuses"]),
        tuple(DiagnosticEvent(e["intent_id"], tuple(e["possible_levels"]), e["value"],
              e["unit"], e["response"], tuple(e["status_indices"])) for e in details["events"]),
        tuple(SpeechSegment(s["kind"], s["text"], tuple(s["event_indices"]),
              tuple(s["status_indices"])) for s in details["speech_segments"]))


class StructuredAdapter:
    """No actuation, ROS subscriptions, storage, network, or authorization.

    Success means a valid result to be interpreted by the caller, including
    abstentions and valid diagnostic batches with unknown events. It does NOT
    mean a measurement exists, a fault is recognized, or an action succeeded.
    """
    def __init__(self, router, presentation=None, *, clock=time.monotonic):
        self.router = router
        self.presentation = presentation
        self.clock = clock

    def handle(self, request, *, snapshot=None):
        if (type(request) not in (Utterance, DiagnosticBatch)
                or type(request.version) is not int or request.version != SCHEMA_VERSION):
            return _fail("invalid_request")
        now = self.clock()
        if not finite_number(now) or now < 0:
            return _fail("invalid_clock")
        try:
            if type(request) is DiagnosticBatch:
                if snapshot is not None:
                    return _fail("invalid_request")
                return self._diagnostics(request, now)
            if not _bounded(request.text, MAX_TEXT):
                return _fail("invalid_request")
            fields = self.router.base.technical["fields"]
            try:
                samples = _snapshot(TelemetrySnapshot() if snapshot is None else snapshot, fields)
            except ValueError:
                return _fail("invalid_snapshot")
            raw = {fid: item.routing_sample() for fid, item in samples.items()}
            trace = self.router.route(dict(kind="utterance", text=request.text),
                                      snapshot=raw, now_s=now)
            result = trace["result"]
            if (trace["path"] not in ("deterministic", "semantic", "abstained")
                    or result["authorized"] is not False or result["executed"] is not False):
                return _fail("invalid_route")
            if trace["semantic"]["reason"] in ("embedding_unavailable", "invalid_scores"):
                return _fail("embedding_failure")
            family, fid, reason = (result[k] for k in ("family", "intent_id", "reason"))
            if family == "technical" and fid in fields and reason in READ_FAILURES | {"matched"}:
                # A sample may expire DURING inference; validate again using
                # the same local clock, never a timestamp supplied by the request.
                end = self.clock()
                if not finite_number(end) or end < now:
                    return _fail("invalid_clock")
                decision = read_field(fid, raw, end, fields=fields) if reason == "matched" else None
                final_reason = decision.reason if decision is not None else reason
                if final_reason == "matched":
                    if not _speech(decision.answer):
                        return _fail("invalid_response")
                    return StructuredReply(True, decision.answer, "matched", family, fid,
                                           trace["path"], telemetry=samples[fid])
                if final_reason not in READ_FAILURES:
                    return _fail("invalid_route")
                text = (self.presentation.missing_reads[fid] if self.presentation is not None
                        else MISSING_READ)
                return StructuredReply(True, text, final_reason, family, fid, trace["path"])
            # Preserve validated conversation, quarantine, and abstention policy.
            reply = project("conversation", trace)
            if self.presentation is not None:
                reply = self.presentation.apply(reply)
            return StructuredReply(reply.success, reply.response_text, reply.reason,
                                   reply.family, reply.intent_id, reply.path)
        except Exception:
            return _fail("router_failure")

    def _diagnostics(self, request, now):
        items = request.observations
        if type(items) is not tuple or not 1 <= len(items) <= MAX_STATUSES:
            return _fail("invalid_batch")
        for item in items:
            if (type(item) is not DiagnosticObservation or not _bounded(item.key)
                    or type(item.severity) is not str or item.severity not in ("ok", "warn", "error", "stale")
                    or not _bounded(item.message, 2048)):
                return _fail("invalid_status")
            if not _fresh(item.observed_at_s, now, DIAGNOSTIC_MAX_AGE_S):
                return _fail("invalid_diagnostic_timestamp")
        batch = [dict(key=i.key, severity=i.severity, message=i.message) for i in items]
        trace = self.router.route(dict(kind="diagnostics", batch=batch), snapshot={}, now_s=now)
        r = trace["result"]
        if (trace["path"] != "deterministic" or r["family"] != "diagnostic"
                or r["authorized"] is not False or r["executed"] is not False):
            return _fail("invalid_route")
        if r["reason"] not in ("matched", "partial", "unrecognized"):
            return _fail(r["reason"])
        if not _speech(r["response"]):
            return _fail("invalid_response")
        end = self.clock()
        if not finite_number(end) or end < now:
            return _fail("invalid_clock")
        if any(not _fresh(i.observed_at_s, end, DIAGNOSTIC_MAX_AGE_S) for i in items):
            return _fail("invalid_diagnostic_timestamp")
        return StructuredReply(True, r["response"], r["reason"], "diagnostic",
                               path="deterministic", diagnostics=_summary(r["details"], items))
