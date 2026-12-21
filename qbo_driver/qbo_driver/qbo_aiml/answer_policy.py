"""Conservative response selection over the existing QA index, without ROS or actions."""
from dataclasses import dataclass
import json
import math
import re
import unicodedata

DEFAULT_THRESHOLDS = {"listen": 0.70, "dialog": 0.75, "diagnostic": 0.88}
DEFAULT_MARGIN = 0.025
UNKNOWN = "Je ne sais pas répondre à cette question."
ACTION_UNCONFIRMED = "Je ne peux pas confirmer une action sans retour du contrôleur."
MISSING_DATA = "Je ne dispose pas actuellement des données nécessaires pour te répondre."
NOSE_STATUS_UNAVAILABLE = (
    "Je ne dispose pas actuellement des informations nécessaires pour vérifier le fonctionnement de mon nez."
)

_ALLOWED = {"conversation", "get", "explain"}
_ACTIONS = {"set", "test", "command"}
_STOP = set("""a au aux avec c ce ces cela ca d de des du dans elle en es est et etre
il ils j je l la le les leur lui m ma me mes moi mon n nous on ou par pour qu que
quel quelle quels quelles qui s sa se ses son sur t ta te tes toi ton tu un une
vous votre vos peux peut pourriez pourrais pourrait pouvez stp svp plait""".split())
# Preserve negation and interrogative/semantic modifiers (e.g. pourquoi, nominale).
_WORDS = {"voltage": "tension",
          "volts": "tension", "volt": "tension", "actuel": "actuelle",
          "actuels": "actuelle", "actuelles": "actuelle"}
_PLACEHOLDER = re.compile(r"\{([A-Za-z_][A-Za-z0-9_]*)\}")
_NUMERIC = {"voltage", "nominal_voltage", "capacity", "estimated_runtime", "runtime",
            "estimated_power", "estimated_extras", "color_code"}
_UNAVAILABLE = {"", "n/a", "na", "none", "null", "unknown", "nan", "inf", "infinity",
                "indisponible", "inconnu", "non disponible", "undefined", "--"}


def normalize(text):
    text = unicodedata.normalize("NFKD", text.casefold())
    text = "".join(c for c in text if not unicodedata.combining(c))
    return " ".join(re.findall(r"[a-z0-9]+", text))


# Explicit self-introduction paraphrases; map to an existing question, never a new answer.
_SELF_INTRO = {normalize(q) for q in (
    "Parle-moi un peu de toi", "Parle-moi de toi", "Peux-tu me parler de toi",
    "Présente-toi s'il te plaît", "Est-ce que tu peux te présenter",
)}


# Restricted to complete, unambiguous formulations, not a global synonym
# substitution. Third-person names, negations and explicit tests are not rewritten.
_SELF_NAME = {normalize(q) for q in (
    "Quel est ton prénom ?", "C'est quoi ton prénom ?", "Comment tu t'appelles ?",
    "Comment t'appelles-tu ?", "Quel est ton nom ?",
)}
_NOSE_STATUS = {normalize(q) for q in (
    "Est-ce que ton nez fonctionne correctement ?", "Ton nez fonctionne-t-il ?",
    "Ton nez fonctionne ?", "Le nez fonctionne", "État du nez", "Statut LED nez",
    "Est-ce que la LED du nez marche", "Est-ce que ton nez fonctionne ?",
)}


def query_text(text):
    normalized = normalize(text)
    if normalized in _SELF_INTRO:
        return "tu peux te présenter"
    if normalized in _SELF_NAME:
        return "C'est quoi ton nom ?"
    if normalized in _NOSE_STATUS:
        # The existing explain entry is deliberately blocked by _accept:
        # the corpus cannot establish a live state. Never call a test.
        return "le nez est operationnel"
    return text


def kind(item):
    return item.get("meta", {}).get("intent_kind", "")


def category(item):
    return {"conversation": "dialog", "explain": "dialog", "get": "listen",
            "diagnostic": "diagnostic", "set": "listen", "test": "listen",
            "command": "listen"}.get(kind(item))


def entry_identity(item):
    # Distinguish identical variants belonging to different axes/alarms.
    return json.dumps({k: v for k, v in item.items() if k != "_source_file"},
                      sort_keys=True, ensure_ascii=False)


def _variants(item):
    return item.get("question_variants", [item.get("question", "")])


def _tokens(text):
    return {_WORDS.get(word, word) for word in normalize(_PLACEHOLDER.sub("", text)).split()
            if word not in _STOP}


def _overlap(query, variant):
    left, right = _tokens(query), _tokens(variant)
    common = len(left & right)
    if not left or not right:
        return 0.0, False
    coverage = common / len(left)
    negation = {"pas", "jamais", "aucun", "sans"}
    if left & negation != right & negation:
        return coverage, False
    # A single common generic topic is not enough for a longer question.
    supported = coverage >= 2 / 3 and common >= min(2, len(left)) and common / len(right) >= 0.5
    return coverage, supported


@dataclass(frozen=True)
class Decision:
    item: object = None
    score: float = 0.0
    reason: str = "unknown"


def _distinct(candidates):
    best = {}
    for c in candidates:
        try:
            item, score = c["item"], float(c["score"])
            if not math.isfinite(score):
                continue
            identity = entry_identity(item)
            if identity not in best or score > best[identity][1]:
                best[identity] = (item, score)
        except (KeyError, TypeError, ValueError):
            continue
    return sorted(best.values(), key=lambda pair: (-pair[1], entry_identity(pair[0])))


def _live_status_explanation(item):
    # This legacy answer claims there is no nose fault even without telemetry.
    return kind(item) == "explain" and item.get("meta", {}).get("domain") == "nose" and any(
        normalize(q) == "le nez est operationnel" for q in _variants(item))


def _accept(item, score):
    if kind(item) in _ACTIONS:
        return Decision(score=score, reason="action_unconfirmed")
    if _live_status_explanation(item):
        return Decision(score=score, reason="missing_state")
    if kind(item) not in _ALLOWED:
        return Decision(score=score, reason="category_blocked")
    return Decision(item, score, "matched")


def select_conversation(candidates, sentence, thresholds, margin=DEFAULT_MARGIN):
    """Exact known phrasing first, otherwise threshold + lexical support + margin.

    Search all variants in the existing small flat index; never select a diagnostic.
    Action entries act as blockers, not as responses. No lower-ranked answer is used
    when an otherwise supported winner is an action or lacks runtime parameters.
    """
    sentence = query_text(sentence)
    normalized = normalize(sentence)
    if not normalized:
        return Decision(reason="empty")
    ranked = [(item, score) for item, score in _distinct(candidates)
              if kind(item) in _ALLOWED | _ACTIONS]
    exact = [(item, score) for item, score in ranked
             if any(normalize(q) == normalized for q in _variants(item))]
    if exact:
        # Exact conflicting categories must not silently choose an action or a read.
        groups = {(kind(item), item.get("meta", {}).get("domain"),
                   item.get("meta", {}).get("component")) for item, _ in exact}
        if len(exact) > 1 and (len(groups) != 1 or kind(exact[0][0]) != "conversation"):
            return Decision(score=exact[0][1], reason="ambiguous")
        return _accept(*exact[0])

    # Exact meaningful words (ignoring articles) are particularly useful for
    # technical questions like "quelle est la tension actuelle de la batterie".
    tokens = _tokens(sentence)
    technical = [(item, score) for item, score in ranked if kind(item) in {"get", "explain"}
                 and tokens and any(tokens == _tokens(q) for q in _variants(item))]
    if len(technical) == 1 and technical[0][1] >= thresholds[category(technical[0][0])]:
        # A supported action with the same words is still ambiguous.
        if any(kind(item) in _ACTIONS and any(tokens == _tokens(q) for q in _variants(item))
               for item, _ in ranked):
            return Decision(score=technical[0][1], reason="ambiguous")
        return _accept(*technical[0])

    supported = [(item, score) for item, score in ranked
                 if any(_overlap(sentence, q)[1] for q in _variants(item))]
    if not supported:
        return Decision(score=ranked[0][1] if ranked else 0.0, reason="no_lexical_support")
    item, score = supported[0]
    if score < thresholds[category(item)]:
        return Decision(score=score, reason="below_threshold")
    if len(supported) > 1 and score - supported[1][1] < margin:
        return Decision(score=score, reason="ambiguous")
    return _accept(item, score)


def _valid_value(field, value):
    if isinstance(value, bool):
        return field not in _NUMERIC
    if isinstance(value, (int, float)):
        try:
            return math.isfinite(value)
        except OverflowError:
            return False
    if not isinstance(value, str) or value.strip().casefold() in _UNAVAILABLE:
        return False
    if "{" in value or "}" in value or len(value) > 300:
        return False
    if field in _NUMERIC:
        try:
            return bool(re.fullmatch(r"[+-]?(?:\d+(?:[.,]\d+)?|[.,]\d+)", value.strip())) and math.isfinite(
                float(value.strip().replace(",", ".")))
        except ValueError:
            return False
    return True


def render_answer(item, params, choose):
    """Render only complete valid templates. Never publish unresolved placeholders."""
    answers = item.get("answer", [])
    if isinstance(answers, str):
        answers = [answers]
    complete = []
    for template in answers if isinstance(answers, list) else []:
        if not isinstance(template, str) or not template.strip():
            continue
        fields = _PLACEHOLDER.findall(template)
        if any(field not in params or not _valid_value(field, params[field]) for field in fields):
            continue
        rendered = _PLACEHOLDER.sub(lambda m: str(params[m.group(1)]), template)
        if "{" not in rendered and "}" not in rendered:
            complete.append(rendered)
    return choose(complete) if complete else None


def missing_data_answer(item):
    if item.get("meta", {}).get("domain") == "battery":
        answers = item.get("answer", "")
        if isinstance(answers, str) and set(_PLACEHOLDER.findall(answers)) == {"voltage"}:
            return "Je ne dispose pas actuellement de la tension de ma batterie."
    return MISSING_DATA


def conversation_answer(decision, params, choose):
    """Return the same text and outcome for ROS and the standalone test engine."""
    if decision.item is None:
        return {
            "action_unconfirmed": ACTION_UNCONFIRMED,
            "missing_state": NOSE_STATUS_UNAVAILABLE,
        }.get(decision.reason, UNKNOWN), decision.reason
    answer = render_answer(decision.item, params, choose)
    if answer is None:
        return missing_data_answer(decision.item), "missing_parameters"
    return answer, decision.reason


def route_diagnostic(key):
    hw, sep, cat = key.partition("|")
    if not sep or not hw.strip() or not cat.strip():
        return None
    hw, cat = normalize(hw), normalize(cat)
    if hw in {"dynamixel", "qbo dynamixel"}:
        pan, tilt = "pan" in cat.split(), "tilt" in cat.split()
        if pan == tilt:
            return None
        return ("head_pan_joint" if pan else "head_tilt_joint", "dynamixel")
    if hw == "qboard 1":
        sensors = any(word in cat.split() for word in ("sensor", "sensors", "sens"))
        motor = any(word in cat.split() for word in ("motor", "base", "odometry"))
        if sensors == motor:
            return None
        return ("sensors" if sensors else "motor", "Qboard_1")
    if hw == "qboard 5":
        return ("mouth", "Qboard_5") if "mouth" in cat.split() else None
    if hw == "qboard 3" and not {"battery", "batterie"} & set(cat.split()):
        return None
    if hw == "qboard 4" and "imu" not in cat.split():
        return None
    return {"qboard 3": ("battery", "Qboard_3"), "qboard 4": ("imu", "Qboard_4"),
            "lcd": ("lcd", "LCD"), "orin nx 16g": ("hardware", "orin-nx-16g")}.get(hw)


def normalize_severity(severity):
    if isinstance(severity, bool):
        return None
    return {"0": "info", "ok": "info", "info": "info", "1": "warn", "warning": "warn",
            "warn": "warn", "2": "error", "error": "error"}.get(str(severity).strip().lower())


def select_diagnostic(candidates, key, severity, message, threshold):
    """Match the actual emitted diagnostic, never invent a different fault.

    Severity must agree exactly with the corpus label: a higher severity does
    not justify announcing a lower-severity template or a different fault.
    """
    route, severity = route_diagnostic(key), normalize_severity(severity)
    if not route or not severity or not normalize(message):
        return Decision(reason="unknown_route_or_severity")
    matches = [(item, score) for item, score in _distinct(candidates)
               if kind(item) == "diagnostic"
               and (item["meta"].get("domain"), item["meta"].get("component")) == route
               and normalize_severity(item["meta"].get("severity_min")) == severity
               and any(normalize(q) == normalize(message) for q in _variants(item))]
    if len(matches) != 1:
        return Decision(reason="unrecognized_or_ambiguous_diagnostic")
    item, score = matches[0]
    if score < threshold:
        return Decision(score=score, reason="below_threshold")
    return Decision(item, score, "matched")
