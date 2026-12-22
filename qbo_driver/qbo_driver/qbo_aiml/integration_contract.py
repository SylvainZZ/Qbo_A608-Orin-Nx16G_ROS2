"""Experimental GenerateText boundary (3D.7A), not connected to the ROS node.

Only text crosses the legacy interface. Neither client-supplied params nor
an apparently typed JSON snapshot establishes the origin/freshness of data.
"""
from dataclasses import dataclass
import json
import math
import time

from .answer_policy import ACTION_UNCONFIRMED
from .unified_routing import MISSING_READ, NOSE_UNAVAILABLE, UNKNOWN

MAX_CONTEXT = 16384
MAX_TEXT = 400
MAX_RESPONSE = 8192
LEVELS = {"0": "ok", "ok": "ok", "info": "ok", "1": "warn",
          "warn": "warn", "warning": "warn", "2": "error", "error": "error",
          "3": "stale", "stale": "stale"}


@dataclass(frozen=True)
class Reply:
    success: bool
    response_text: str
    reason: str
    family: str | None = None
    intent_id: str | None = None
    path: str | None = None


def _fail(reason):
    return Reply(False, "", reason)


def _unique_pairs(pairs):
    obj = {}
    for key, value in pairs:
        if key in obj:
            raise ValueError("Duplicate JSON key")
        obj[key] = value
    return obj


def _bad_constant(value):
    raise ValueError("Non-finite JSON constant")


def _finite_float(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Non-finite JSON number")
    return number


def parse_request(kind, text, context_json):
    """Translate the existing wire format; ignore contextual params, not trust them."""
    if (type(kind) is not str or kind not in ("conversation", "diagnostic")
            or type(text) is not str or len(text) > MAX_TEXT
            or type(context_json) is not str or len(context_json) > MAX_CONTEXT):
        raise ValueError("Invalid request")
    context = json.loads(context_json or "{}", object_pairs_hook=_unique_pairs,
                         parse_constant=_bad_constant, parse_float=_finite_float)
    if type(context) is not dict or type(context.get("params", {})) is not dict:
        raise ValueError("Invalid context")
    if kind == "conversation":
        if not text.strip() or not text.isprintable():
            raise ValueError("Invalid utterance")
        return {"kind": "utterance", "text": text}
    if "batch" in context:
        raise ValueError("Batch not supported by GenerateText")
    key, severity, msg = (context.get(k) for k in ("key", "severity", "message"))
    level = LEVELS.get(str(severity).strip().lower()) if type(severity) in (str, int) else None
    if (type(key) is not str or not level or type(msg) is not str
            or not 1 <= len(key) <= 512 or key.count("|") != 1
            or not key.isprintable() or not all(p.strip() for p in key.split("|"))
            or not msg.strip() or len(msg) > 2048 or not msg.isprintable()):
        raise ValueError("Invalid diagnostic")
    return {"kind": "diagnostics", "batch": [
        {"key": key, "severity": level, "message": msg}]}


def project(kind, trace):
    """Project a trusted internal route onto the old two-field contract.

    A valid conversational abstention is a successful *text* response, while
    an infrastructure error or unrecognized diagnostic is not. Action proposals
    and diagnostic provenance never leave this interface as executable data.
    """
    result = trace["result"]
    path = trace["path"]
    if (path not in ("deterministic", "semantic", "abstained")
            or result["authorized"] is not False or result["executed"] is not False):
        return _fail("invalid_route")
    if trace["semantic"]["reason"] in ("embedding_unavailable", "invalid_scores"):
        return _fail("embedding_failure")
    reason, family, fid = (result[k] for k in ("reason", "family", "intent_id"))
    answer = result["response"]
    if kind == "conversation":
        if family == "conversation" and reason == "matched":
            pass
        elif family == "technical" and reason in ("missing_data", "unregistered_field"):
            # No trusted telemetry is available in this adapter.
            answer = MISSING_READ if reason == "missing_data" else NOSE_UNAVAILABLE
        elif family == "action" and path == "deterministic" and reason == "blocked_pending_qboard2_audit":
            answer = ACTION_UNCONFIRMED
            reason = "action_unconfirmed"
        elif family is None and reason in ("unrecognized", "ambiguous_family"):
            answer = UNKNOWN
        else:
            return _fail("unsupported_result")
    elif kind == "diagnostic":
        if family != "diagnostic" or path != "deterministic" or reason != "matched":
            return Reply(False, "", reason, family, fid, path)
    else:
        return _fail("invalid_request")
    if (type(answer) is not str or not answer.strip() or len(answer) > MAX_RESPONSE
            or not answer.isprintable() or "{" in answer or "}" in answer):
        return _fail("invalid_response")
    return Reply(True, answer, reason, family, fid, path)


class GenerateTextAdapter:
    """No ROS, telemetry subscriptions, persistence, execution or LLM rewrite.

    The router is constructed and owned by the caller, not by the payload.
    """
    def __init__(self, router):
        self.router = router

    def handle(self, kind, text, context_json=""):
        try:
            request = parse_request(kind, text, context_json)
        except (ValueError, TypeError, RecursionError):
            return _fail("invalid_request")
        try:
            trace = self.router.route(request, snapshot={}, now_s=time.monotonic())
            return project(kind, trace)
        except Exception:
            # No exception text or raw payload in speech.
            return _fail("router_failure")
