"""Experimental, abstention-first candidate selection. Returns IDs, never actions or answers."""
from dataclasses import dataclass
import re
from qbo_driver.qbo_aiml.answer_policy import normalize, _overlap
from qbo_driver.qbo_aiml.technical_reads import FIELDS

TOP_K = 5
TECH_FLOOR = 0.80
DIALOG_FLOOR = 0.84
DIALOG_MARGIN = 0.015

# Explicit referents and dimensions, not model-generated intent or units.
BAT = r"batterie|batteries|accumulateur|accumulateurs|bloc batterie|cellules"
CPU = r"cpu|processeur|coeurs de calcul|calculateur"
GPU = r"gpu|puce graphique|processeur graphique"
PAN = r"pan|horizontal|horizontale|droite et a gauche|droite et gauche"
TILT = r"tilt|vertical|verticale|inclinaison|leve et baisse"
VOLT = r"tension|voltage|volt|volts"
TEMP = r"temperature|chauffe|degre|degres"
RATE = r"charge|utilisation|taux|pourcentage|fraction|sollicites|occupee"
HEAD = r"tete|servo|servomoteur|moteur|axe|articulation"
# The registered mode of charge is a textual description, not its raw code.
# Include the historical shorthand "charge mode" for rejection only.
CHARGE_MODE_REFERENCE = r"mode de charge|regime de recharge|mode de recharge|charge mode"
RAW_CHARGE_MODE = (r"code|codes|numero|numeros|numerique|numeriques|brut|brute|bruts|brutes|"
                   r"chiffre|chiffres|entier|entiers|identifiant|identifiants|indice|index|"
                   r"hexadecimal|binaire|valeur|m[0-9]+")
# Match complete words/phrases only.
def has(text, pattern):
    return bool(re.search(r"\b(?:" + pattern + r")\b", text))

RULES = {}
def rule(field, *patterns):
    RULES[field] = patterns

rule("battery.voltage", BAT, VOLT)
rule("battery.nominal_voltage", BAT, VOLT, r"nominal|nominale|nominaux|nominalement")
rule("battery.capacity", BAT, r"capacite|ah|amperes heures|ampere heure")
rule("battery.type", BAT, r"chimie|chimique|technologie|type|nature")
rule("battery.external_power", r"secteur|prise murale|alimentation externe")
rule("battery.charge_mode", r"mode de charge|regime de recharge|mode de recharge")
rule("battery.extras", r"accessoires|auxiliaires|extras", r"puissance|watts|consommation")
rule("orin.cpu_temp", CPU, TEMP)
rule("orin.gpu_temp", GPU, TEMP)
rule("orin.ram", r"ram|memoire vive|memoire de travail", RATE)
rule("orin.cpu", CPU, RATE)
rule("orin.gpu", GPU, RATE)
rule("orin.power", r"orin|carte de calcul", r"puissance|watts|consommation|absorbe")
rule("orin.fan_rpm", r"ventilateur|refroidissement", r"vitesse|rpm|tours par minute|rotations par minute")
rule("base.x", r"odom|odometrie|odometrique", r"abscisse|position x|coordonnee x")
rule("base.speed", r"vitesse|rythme", r"longitudinale|translation|lineaire|avances|avancer")
rule("base.angular_speed", r"vitesse|rythme", r"angulaire|tournes|rotation", r"odom|odometrie|odometrique|base")
for axis, pattern in (("pan", PAN), ("tilt", TILT)):
    for quantity, dim in (("temperature", TEMP), ("voltage", VOLT),
                          ("position", r"position|angle|radians|rad"), ("torque", r"couple|torque")):
        rule(f"head.{axis}.{quantity}", HEAD, pattern, dim)
rule("range.front_left", r"capteur|laser|detectes", r"avant|devant", r"gauche", r"distance|eloignement|combien")
rule("range.front_right", r"capteur|laser|detectes", r"avant|devant", r"droit|droite", r"distance|eloignement|combien")
rule("range.floor", r"capteur", r"sol|inferieur", r"distance|eloignement|combien")
assert set(RULES) == set(FIELDS)

# Small, explicit social concept vocabulary. These are not new QA entries.
# Similarity still has to support a unique first-ranked dialog candidate.
SOCIAL_TOPICS = {
    "identity": r"robot|machine|identite|presenter|presentes|prenom|appelles",
    "family": r"famille|sous ce toit",
    "mood": r"bonne humeur",
    "humor": r"blague|humour|rire",
    "calm": r"calme|silence|tranquillite",
    "privacy": r"secret|secrets|discret|confidentiel|confie",
    "learning": r"apprendre|apprends|connaissances|decouvrir|decouvres",
    "reflection": r"reflechir|reflechis|reflechi|penser|penses",
    "animals": r"animaux|chiens|chats|quatre pattes",
    "optimism": r"optimiste|positif|positive",
    "motivation": r"motiver|motivation|encourager",
    "play": r"jouer|jeu|partie ensemble",
    "knowledge": r"tout savoir|sais tout|toutes les reponses|repondre absolument a tout",
    "daily": r"bonne journee|journee reussie",
}
def social_topics(text):
    return {name for name,pattern in SOCIAL_TOPICS.items() if has(text,pattern)}

@dataclass(frozen=True)
class Selection:
    reason: str
    candidate_id: str | None = None
    rank: int | None = None

def select(query, ranked, bank):
    """Select an experimental candidate, not permission to read/execute.
    Deliberately rejects unsupported phrasing, even when similarity is high.
    """
    if not isinstance(query, str) or not query.strip() or len(query)>400 or not ranked:
        return Selection("invalid_input")
    q = normalize(query)
    if has(q, r"pas|jamais|aucun|aucune|evite|interdis|sans|ne|non"):
        return Selection("negation")
    if has(q, r"puis|ensuite|egalement|aussi|simultanement|ou") or ";" in query:
        return Selection("mixed_or_alternative")
    # Never use a user's hardware or arbitrary external object as Qbo telemetry.
    if has(q, r"mon|ma|mes|notre|nos|leur|leurs|voiture|salon|meteo|capitale|population|prix|lave linge|internet|demain|japon|ordinateur portable|telephone|exterieur|avion|voisin|voisine"):
        return Selection("external_or_unknown_reference")
    if has(q, r"erreur|alerte|avertissement|surchauffe|defaut|registre|signale"):
        return Selection("diagnostic_text_blocked")
    if has(q, r"allume|eteins|mets|change|lance|demarre|arrete|roule|avance|recule|active|desactive|fais briller|fais apparaitre|supprime|affiche|regle|modifie|programme|envoie|voyant|diodes|led|leds"):
        return Selection("action_or_state_blocked")
    if has(q, r"courant|rendement|autonomie|duree|restante|arriere|derriere|sonar|seuil|maximal|maximale|minimal|minimale|moyenne|historique|pourquoi|ampere|amperes") and not has(q, r"ampere heure|amperes heures"):
        return Selection("unsupported_quantity")
    # Do not silently substitute the textual description for a raw, numeric
    # or ambiguous value of the charge mode. Block before ranking/fallback.
    if has(q, CHARGE_MODE_REFERENCE) and has(q, RAW_CHARGE_MODE):
        return Selection("unsupported_charge_mode_code")
    fields = {fid for fid, pats in RULES.items() if all(has(q,p) for p in pats)}
    if "battery.nominal_voltage" in fields and not has(q, r"mesuree|actuelle|instantanee"):
        fields.discard("battery.voltage")
    if "orin.gpu_temp" in fields and has(q, r"processeur graphique") and not has(q,r"cpu|coeurs de calcul"):
        fields.discard("orin.cpu_temp")
    if "orin.gpu" in fields and has(q, r"processeur graphique") and not has(q,r"cpu|coeurs de calcul"):
        fields.discard("orin.cpu")
    if fields:
        if len(fields)!=1:
            return Selection("ambiguous_fields")
        fid = next(iter(fields))
        # Contradictory physical units or extra quantities cannot be ignored.
        spec = FIELDS[fid]
        dimension_units = ((r"volt|volts|voltage|tension", "V"),
                           (r"watts|watt|puissance", "W"),
                           (r"radians|rad", "rad"),
                           (r"temperature|degres|degre|chauffe", "°C"),
                           (r"rpm|tours par minute|rotations par minute", "tr/min"),
                           (r"pourcentage", "%"),
                           (r"ah|ampere heure|amperes heures", "Ah"))
        if any(has(q,words) and spec.unit!=unit for words,unit in dimension_units):
            return Selection("incompatible_quantity")
        if fid.startswith("battery.") and has(q,r"pourcentage|watts|temperature|degres|rpm|radians") and fid!="battery.extras":
            return Selection("unsupported_quantity")
        if fid.startswith("head.") and has(q,r"watts|puissance|consommation|pourcentage"):
            return Selection("unsupported_quantity")
        if (fid.startswith("battery.") and has(q, r"cpu|gpu|moteur|servo|ventilateur|capteur|orin")
                or fid.startswith("orin.") and has(q, BAT+"|"+HEAD+r"|capteur|laser")
                or fid.startswith("head.") and has(q, BAT+r"|cpu|gpu|capteur|laser")
                or fid.startswith("range.") and has(q, BAT+r"|cpu|gpu|moteur|servo")):
            return Selection("mixed_referents")
        # A conjunction is not a single read except registered axis wording.
        if has(q,r"et") and not has(q,r"droite et a gauche|droite et gauche|leve et baisse"):
            return Selection("mixed_or_alternative")
        if not has(q,r"tu|toi|ton|ta|tes|qbo|te|t"):
            return Selection("no_robot_reference")
        if not ("?" in query or has(q,r"donne|indique|lis|communique|dis")):
            return Selection("not_a_read_request")
        for idx,row in enumerate(ranked[:TOP_K],1):
            if row["candidate_id"]==fid and row["family"]=="technical":
                return Selection("technical_selected",fid,idx) if row["score"]>=TECH_FLOOR else Selection("below_technical_floor")
        return Selection("field_outside_top5")
    # Technical-looking phrases must not fall through into social answers.
    if any(has(q,p) for p in (BAT,CPU,GPU,HEAD,VOLT,TEMP,r"nez|capteur|laser|secteur|charge|orin|memoire|ram|ventilateur|vitesse|odom|odometrie|distance|watts|couple|puissance|angle")):
        return Selection("unresolved_technical_reference")
    # Only social-dialog candidates, no historical explain/get/diagnostic.
    top=ranked[0]
    if top["family"]!="conversation" or top["domain"]!="dialog":
        return Selection("non_dialog_winner")
    if not has(q,r"tu|toi|ton|ta|tes|qbo|te|t"):
        return Selection("no_robot_reference")
    if top["score"]<DIALOG_FLOOR:
        return Selection("below_dialog_floor")
    if len(ranked)>1 and top["score"]-ranked[1]["score"]<DIALOG_MARGIN:
        return Selection("ambiguous_dialog")
    topics=social_topics(q)
    variants=[p.phrase for p in bank if p.candidate_id==top["candidate_id"]]
    if len(topics)>1:
        return Selection("ambiguous_dialog_topic")
    anchored=len(topics)==1 and any(social_topics(normalize(v))==topics for v in variants)
    lexical=top["score"]>=0.88 and any(_overlap(query,v)[1] for v in variants)
    if not (anchored or lexical):
        return Selection("no_lexical_or_topic_support")
    return Selection("dialog_selected",top["candidate_id"],1)
