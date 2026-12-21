"""3D.6A: restricted second-pass technical selection (experimental only).

An existing typed selection must succeed before the ranking constraint may
be relaxed. No new fields, unit conversion, context inference or action.
"""
from dataclasses import asdict
import re

from .answer_policy import normalize
from .semantic_integration import SemanticRouter
from .semantic_selection import (select, has, RULES, BAT, VOLT, CPU, GPU, PAN,
                                 TILT, HEAD, TEMP, RATE, TECH_FLOOR)
from .technical_reads import read_field
from .semantic_routing import rank_distinct
from .unified_routing import _result, MISSING_READ

MAX_TOP_GAP = 0.020
# Extra distinguishing evidence beyond the original selector. In particular,
# bare voltage, degrees or charge cannot resolve a close intentional tie.
CURRENT = r"actuelle|actuel|instantanee|instantane|mesuree|mesures|mesure|maintenant"
NOMINAL = r"nominal|nominale|nominaux|nominalement"
HEAT = r"temperature|chauffe"
USAGE = r"charge|utilisation|taux|pourcentage|sollicites|occupee"
STRONG = {
    "battery.voltage": (BAT, VOLT, CURRENT),
    "battery.nominal_voltage": (BAT, VOLT, NOMINAL),
    "battery.capacity": (BAT, r"capacite|ah|ampere heure|amperes heures"),
    "battery.type": (BAT, r"chimie|chimique|technologie"),
    "battery.external_power": (r"secteur|prise murale|alimentation externe",),
    "battery.charge_mode": (r"mode de charge|regime de recharge|mode de recharge",),
    "battery.extras": (r"accessoires|auxiliaires|extras", r"puissance|watts|consommation"),
    "orin.cpu_temp": (CPU, HEAT),
    "orin.gpu_temp": (GPU, HEAT),
    "orin.cpu": (CPU, USAGE),
    "orin.gpu": (GPU, USAGE),
    "orin.ram": (r"ram|memoire vive|memoire de travail", USAGE),
    "orin.power": (r"orin|carte de calcul", r"puissance|watts|consommation"),
    "orin.fan_rpm": (r"ventilateur", r"rpm|tours par minute|rotations par minute"),
    "base.x": (r"odom|odometrie|odometrique", r"abscisse|position x|coordonnee x"),
    "base.speed": (r"vitesse", r"longitudinale|translation|lineaire"),
    "base.angular_speed": (r"vitesse", r"angulaire|rotation", r"odom|odometrie|odometrique|base"),
    "range.front_left": (r"laser|capteur", r"avant|devant", r"gauche", r"distance"),
    "range.front_right": (r"laser|capteur", r"avant|devant", r"droit|droite", r"distance"),
    "range.floor": (r"capteur", r"sol|inferieur", r"distance"),
}
for axis, axis_pattern in (("pan", PAN), ("tilt", TILT)):
    for quantity, pattern in (("temperature", HEAT), ("voltage", VOLT),
                              ("position", r"angle|position|radians|rad")):
        STRONG[f"head.{axis}.{quantity}"] = (HEAD, axis_pattern, pattern)
# No reranking for torque: enabled/disabled must not be interpreted as
# mechanical torque magnitude. Existing exact/3D.5C contracts unchanged.
assert set(STRONG) <= set(RULES)

# Only a complete interrogative about the state of external power can
# reinterpret the adjective "active". This is not a general action bypass.
STATE = re.compile(
    r"(?:qbo )?(?:ton alimentation externe est elle|est ce que ton alimentation externe est)"
    r"(?: actuellement| maintenant)? active"
)
READ_START = re.compile(
    r"(?:qbo )?(?:quel|quelle|quels|quelles|combien|a quel|a quelle|a combien|"
    r"donne|indique|lis|communique|dis|dans quel|de quelle|est ce que)\b"
)
EXTRA_BLOCK = (r"consigne|objectif|cible|souhaite|souhaitee|desire|desiree|"
               r"limite|limites|precision|incertitude|erreur|difference|ecart|"
               r"variation|evolution|negatif|positive|positif|fusible|cable|"
               r"virtuel|simule|theorique|debranche|brancher|"
               r"activer|desactiver|tester|verifier|changer|modifier|"
               r"puissance maximale|vitesse maximale|seuil|temperature ambiante|"
               r"restant|restante|restants|restantes|kelvins|newton|newtons|par seconde|par heure|par minute")
# "tours par minute" is handled explicitly as the registered RPM unit.
UNSUPPORTED_POWER = r"intensite|ampere|amperes|courant|energie|joules|ohm|ohms|resistance|frequence|hertz"


def evidence(q, fid):
    pats = STRONG.get(fid)
    if not pats or not all(has(q, p) for p in pats):
        return "missing_distinguishing_evidence"
    # Reject conflicting explicit qualifiers even when the original selector
    # found only one registered interpretation.
    if fid.startswith("battery.") and has(q, CURRENT) and has(q, NOMINAL):
        return "conflicting_voltage_qualifiers"
    if fid.startswith("head.") and has(q, PAN) and has(q, TILT):
        return "conflicting_axes"
    if fid.startswith("range.") and sum(has(q,p) for p in (r"gauche",r"droit|droite",r"sol|inferieur")) > 1:
        return "conflicting_sensors"
    if fid.startswith("orin.") and has(q, GPU) and has(q, r"cpu|processeur central|coeurs de calcul|calculateur"):
        return "conflicting_processors"
    if fid != "battery.capacity" and has(q, UNSUPPORTED_POWER):
        return "unsupported_additional_quantity"
    if fid == "battery.capacity" and has(q, r"courant|intensite|energie|joules|ohm|ohms|resistance|frequence|hertz"):
        return "unsupported_additional_quantity"
    return None


class TechnicalDisambiguationRouter(SemanticRouter):
    def route(self, request, *, snapshot=None, now_s=None):
        trace = super().route(request, snapshot=snapshot, now_s=now_s)
        old_reason = trace["semantic"]["reason"]
        # Protect semantic reads (including previously accepted new inputs)
        # against explicit setpoints, unsupported magnitudes and mixed
        # qualifiers. Exact deterministic results are never touched.
        if trace["path"] == "semantic" and trace["result"]["family"] == "technical":
            q = normalize(request["text"])
            fid = trace["result"]["intent_id"]
            if (has(re.sub(r"tours par minute|rotations par minute", "rpm", q), EXTRA_BLOCK)
                    or (fid.startswith("battery.") and has(q, CURRENT) and has(q, NOMINAL))):
                exact = self.base.route(request, snapshot=snapshot, now_s=now_s)
                return dict(result=exact, path="abstained",
                            semantic=dict(trace["semantic"], reason="unsupported_read_qualifier"))
        # All other existing answers and hard refusals remain unchanged.
        if trace["path"] != "abstained" or old_reason not in (
                "ambiguous_read_rank", "not_global_top1", "action_or_state_blocked"):
            return trace
        ranked = trace["semantic"]["top"]
        text = request["text"]
        q = normalize(text)
        state = old_reason == "action_or_state_blocked"
        # Whole request grammar + punctuation, then re-run every older
        # selection guard; only the adjective is normalized for this check.
        if state and (not text.rstrip().endswith("?") or not STATE.fullmatch(q)):
            return trace
        if not state and not READ_START.match(q):
            return trace
        clean = re.sub(r"\bactive\b", "presente", text, flags=re.I) if state else text
        if has(re.sub(r"tours par minute|rotations par minute", "rpm", q), EXTRA_BLOCK):
            return trace
        choice = select(clean, ranked, self.bank)
        fid = choice.candidate_id
        if (choice.reason != "technical_selected" or fid not in self.base.technical["fields"]
                or (state and fid != "battery.external_power") or evidence(q, fid)):
            return trace
        candidate = next((r for r in ranked if r["candidate_id"] == fid and r["family"] == "technical"), None)
        if candidate is None or candidate["score"] < TECH_FLOOR:
            return trace
        gap = ranked[0]["score"] - candidate["score"]
        if gap > MAX_TOP_GAP:
            return trace
        # No promotion over action, dialogue, diagnostic or legacy distractors.
        # Also refuse a close non-technical contender: its semantics have not
        # been resolved by the technical signatures.
        # Include every distinct candidate, not merely the displayed top five.
        # The benchmark score provider caches the original inference.
        try:
            full_rank = rank_distinct(self.bank, self.score_provider(text))
        except (ValueError, TypeError, OverflowError):
            return trace
        except Exception:
            return trace
        if full_rank[:5] != ranked:
            return trace
        competitors = [r for r in full_rank if r["candidate_id"] != fid and
                       r["score"] >= candidate["score"] - MAX_TOP_GAP]
        if any(r["family"] != "technical" for r in competitors):
            return trace
        # A second field with its own strong evidence means a mixed request.
        if any(other != fid and evidence(q, other) is None for other in STRONG):
            # The generic CPU vocabulary overlaps "processeur graphique".
            # Only suppress that generic CPU signature for an explicitly
            # graphical referent, without an explicit CPU marker.
            others = {other for other in STRONG if other != fid and evidence(q, other) is None}
            if fid in ("orin.gpu", "orin.gpu_temp") and has(q, r"processeur graphique") and not has(q,r"cpu|processeur central|coeurs de calcul|calculateur"):
                others -= {"orin.cpu", "orin.cpu_temp"}
            if others:
                return trace
        reading = read_field(fid, {} if snapshot is None else snapshot, now_s,
                             fields=self.base.technical["fields"])
        details = asdict(reading)
        if reading.reason == "matched":
            details["unit"] = self.base.technical["fields"][fid].unit
        return dict(result=_result(reading.reason, "technical", fid,
                                   reading.answer or MISSING_READ, details),
                    path="semantic", semantic=dict(reason="technical_disambiguated",
                    top=ranked, selection=asdict(choice), previous_reason=old_reason,
                    top_gap=gap, evidence=list(STRONG[fid]), state_interrogative=state))
