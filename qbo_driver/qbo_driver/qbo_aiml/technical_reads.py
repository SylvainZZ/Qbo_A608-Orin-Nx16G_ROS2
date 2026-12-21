"""Experimental technical reads: explicit intent registry and typed telemetry.
No ROS, inference, action, or access to live data. Caller supplies a snapshot.
"""
from dataclasses import dataclass
import math
import re
import unicodedata


@dataclass(frozen=True)
class Field:
    source: str
    key: str
    unit: str
    label: str
    phrases: tuple
    value_type: str = "number"
    minimum: float | None = None
    maximum: float | None = None
    max_age_s: float = 3.0
    static: bool = False
    choices: tuple = ()
    frame: str | None = None


BAT = "Qboard_3|Battery Controller"
ORIN_TEMP = "orin-nx-16g|OrinA608Diag_node: A608 Temp"
ORIN_RES = "orin-nx-16g|OrinA608Diag_node: A608 Fan/RAM/CPU"
ORIN_POWER = "orin-nx-16g|OrinA608Diag_node: A608 Power"
ODOM = "/qbo_arduqbo/base_ctrl/odom"

# Explicitly supported fields, based on previously observed diagnostics or ROS
# messages. Source IDs here are the proposed normalized snapshot contract,
# not a guarantee of how every ROS adapter currently names them.
FIELDS = {
    "battery.voltage": Field(BAT, "Voltage (V)", "V", "La tension actuelle de ma batterie",
        ("Quelle est la tension actuelle de la batterie ?", "Quelle est la tension actuelle de ta batterie ?",
         "Combien de volts possède ta batterie ?", "Quel est le voltage de la batterie",
         "Tension actuelle batterie", "Donne la tension batterie", "Voltage batterie",
         "Indique la tension mesurée de ta batterie maintenant"), minimum=0),
    "battery.nominal_voltage": Field(BAT, "_Nominal Voltage (V)", "V", "La tension nominale de ma batterie",
        ("Quelle est la tension nominale de ta batterie ?", "Quelle est la tension nominale",
         "Tension nominale batterie", "Voltage nominal batterie",
         "Donne la tension nominale et non une mesure instantanée"), minimum=0.001, static=True),
    "battery.capacity": Field(BAT, "_Capacity (Ah)", "Ah", "La capacité nominale de ma batterie",
        ("Quelle est la capacité de ta batterie ?", "Quelle est la capacite batterie",
         "Capacité batterie", "Combien d'Ah la batterie"), minimum=0.001, static=True),
    "battery.type": Field(BAT, "_Type", "", "La technologie de ma batterie",
        ("Quel est le type de batterie", "Quelle technologie utilise ta batterie ?", "Chimie batterie"),
        value_type="text", static=True, choices=("LiFePO4", "Li-ion", "NiMH", "Pb")),
    "battery.external_power": Field(BAT, "External Power", "", "L’alimentation externe",
        ("Es-tu relié à une alimentation secteur externe ?", "Alimentation externe active",
         "Es-tu branché sur le secteur ?"), value_type="bool"),
    "battery.charge_mode": Field(BAT, "Charge Mode Description", "", "Mon mode de charge",
        ("Quel est le mode de charge", "Description du mode de charge", "Quel est ton mode de charge ?"),
        value_type="text", choices=("Sur batterie", "Battery operation", "Charge",
                                    "Charging", "En charge", "Alimentation externe")),
    "battery.extras": Field(BAT, "Estimated Extras W (W)", "W", "La puissance additionnelle estimée",
        ("Quelle est la puissance extras", "Combien de watts supplémentaires sont estimés pour les accessoires ?"),
        minimum=0),
    "orin.cpu_temp": Field(ORIN_TEMP, "CPU °C", "°C", "La température de mon processeur",
        ("Quelle est la température de ton processeur ?", "Quelle est la température CPU ?")),
    "orin.gpu_temp": Field(ORIN_TEMP, "GPU °C", "°C", "La température de mon GPU",
        ("Quelle est la température de ton GPU ?", "Quelle est la température GPU ?")),
    "orin.ram": Field(ORIN_RES, "RAM %", "%", "Mon utilisation de mémoire vive",
        ("Combien de mémoire vive utilises-tu ?", "Quel pourcentage de RAM utilises-tu ?"), minimum=0, maximum=100),
    "orin.cpu": Field(ORIN_RES, "CPU %", "%", "Mon utilisation CPU",
        ("Quel est ton taux d'utilisation CPU ?", "Quelle est ta charge CPU ?"), minimum=0, maximum=100),
    "orin.gpu": Field(ORIN_RES, "GPU %", "%", "Mon utilisation GPU",
        ("Quel est ton taux d'utilisation GPU ?", "Quelle est ta charge GPU ?"), minimum=0, maximum=100),
    "orin.power": Field(ORIN_POWER, "VDD_IN W", "W", "La puissance consommée par mon Orin",
        ("Quelle puissance consomme ton Orin ?", "Quelle est la puissance consommée par ton processeur Orin ?"), minimum=0),
    "orin.fan_rpm": Field(ORIN_RES, "FAN RPM", "tr/min", "La vitesse de mon ventilateur",
        ("À quelle vitesse tourne ton ventilateur ?", "Combien de tours par minute fait ton ventilateur ?"), minimum=0),
    "base.x": Field(ODOM, "pose.pose.position.x", "m", "Ma position X dans le repère odom",
        ("Quelle est ta position X dans odom ?",), max_age_s=0.5, frame="odom"),
    "base.speed": Field(ODOM, "twist.twist.linear.x", "m/s", "Ma vitesse longitudinale odométrique",
        ("Quelle est ta vitesse longitudinale ?", "À quelle vitesse avances-tu ?"), max_age_s=0.5, frame="base_footprint"),
    "base.angular_speed": Field(ODOM, "twist.twist.angular.z", "rad/s", "Ma vitesse angulaire odométrique",
        ("Quelle est ta vitesse angulaire ?",), max_age_s=0.5, frame="base_footprint"),
}
for axis, direction in (("pan", "horizontal"), ("tilt", "vertical")):
    source = f"qbo_dynamixel|head_{axis}_joint"
    FIELDS[f"head.{axis}.temperature"] = Field(source, "Temperature", "°C",
        f"La température de mon moteur {direction}",
        (f"Quelle est la température du moteur {direction} de ta tête ?",
         f"Quelle est la température du moteur {direction} ?"))
    FIELDS[f"head.{axis}.voltage"] = Field(source, "Voltage", "V",
        f"La tension de mon moteur {direction}",
        (f"Quelle est la tension du moteur {direction} de ta tête ?",), minimum=0)
    FIELDS[f"head.{axis}.position"] = Field(f"/joint_states|head_{axis}_joint", "position", "rad",
        f"La position angulaire de mon moteur {direction}",
        (f"Quelle est la position du moteur {direction} de ta tête ?",), max_age_s=0.5)
    FIELDS[f"head.{axis}.torque"] = Field(source, "Torque Enabled", "",
        f"Le couple de mon moteur {direction}",
        (f"Le couple du moteur {direction} est-il activé ?",), value_type="bool")
for side, name in (("front_left", "avant gauche"), ("front_right", "avant droit"), ("floor", "de sol")):
    FIELDS[f"range.{side}"] = Field(f"/qbo_arduqbo/sens_ctrl/{side}/range", "range", "m",
        f"La distance mesurée par mon capteur {name}",
        (f"Quelle distance mesure ton capteur {name} ?",), minimum=0.10 if side == "floor" else 0.04,
        maximum=0.80 if side == "floor" else 1.0, max_age_s=1.0)

# Deliberately do not infer availability of obsolete outputs (AX power,
# battery remaining runtime, rear disabled sensors, QBoard2 nose/mouth).
# Old corpus entries for these are not evidence of live measurement.


def normalize_phrase(text):
    if not isinstance(text, str) or len(text) > 400:
        return ""
    # Normalize case, accents, apostrophes, whitespace and final question mark;
    # preserve interior punctuation, negations, and every meaningful word.
    s = unicodedata.normalize("NFKD", text.casefold())
    s = "".join(c for c in s if not unicodedata.combining(c))
    return " ".join(s.replace("’", "'").strip().rstrip("?").split())


def build_registry(fields):
    registry = {}
    for field_id, spec in fields.items():
        for phrase in spec.phrases:
            key = normalize_phrase(phrase)
            if not key or (key in registry and registry[key] != field_id):
                raise ValueError(f"Ambiguous technical phrase: {phrase}")
            registry[key] = field_id
    return registry


REGISTRY = build_registry(FIELDS)


@dataclass(frozen=True)
class ReadDecision:
    reason: str
    field_id: str | None = None
    answer: str | None = None
    value: object = None


def resolve_intent(question):
    """Conservative explicit read phrases; never route an unknown command."""
    field_id = REGISTRY.get(normalize_phrase(question))
    return field_id


def finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def read_field(field_id, snapshot, now_s, *, fields=None):
    """Validate a preclassified field against a typed, trusted snapshot contract.
    Timestamp and now must use the same local monotonic clock domain.
    A future SBE adapter must establish authenticity; this validates shape only.
    """
    fields = FIELDS if fields is None else fields
    if not isinstance(field_id, str) or field_id not in fields:
        return ReadDecision("unknown_field")
    spec = fields[field_id]
    def fail(reason):
        return ReadDecision(reason, field_id)
    if not finite_number(now_s) or now_s < 0:
        return fail("invalid_clock")
    if not isinstance(snapshot, dict):
        return fail("invalid_snapshot")
    if field_id not in snapshot:
        return fail("missing_data")
    sample = snapshot[field_id]
    if not isinstance(sample, dict):
        return fail("invalid_sample")
    if sample.get("source") != spec.source or sample.get("key") != spec.key:
        return fail("wrong_source")
    if sample.get("valid") is not True:
        return fail("invalid_sample")
    if spec.frame is not None and sample.get("frame") != spec.frame:
        return fail("wrong_frame")
    if sample.get("unit") != spec.unit:
        return fail("wrong_unit")
    stamp = sample.get("observed_at_s")
    if not finite_number(stamp) or stamp < 0 or stamp > now_s:
        return fail("invalid_timestamp")
    if now_s - stamp > spec.max_age_s:
        return fail("stale_data")
    value = sample.get("value")
    if spec.value_type == "number":
        if not finite_number(value):
            return fail("invalid_value")
        if ((spec.minimum is not None and value < spec.minimum)
                or (spec.maximum is not None and value > spec.maximum)):
            return fail("out_of_bounds")
        display = f"{value:.8g}".replace(".", ",")
    elif spec.value_type == "bool":
        if type(value) is not bool:
            return fail("invalid_value")
        display = "activé" if value else "désactivé"
    elif spec.value_type == "text":
        if (not isinstance(value, str) or not re.fullmatch(r"[\wÀ-ÿ /().+-]{1,80}", value)
                or value.strip().casefold() in {"", "n/a", "none", "null", "unknown", "nan", "indisponible"}):
            return fail("invalid_value")
        choices = {x.casefold(): x for x in spec.choices}
        if value.strip().casefold() not in choices:
            return fail("invalid_value")
        display = choices[value.strip().casefold()]
        display = {"Battery operation": "sur batterie", "Charging": "en charge",
                   "Charge": "en charge", "Sur batterie": "sur batterie",
                   "En charge": "en charge", "Alimentation externe": "sur alimentation externe"}.get(display, display)
    else:
        return fail("invalid_field_definition")
    suffix = f" {spec.unit}" if spec.unit else ""
    if spec.value_type == "bool" and field_id == "battery.external_power":
        answer = "Mon alimentation externe est présente." if value else "Mon alimentation externe est absente."
    else:
        answer = f"{spec.label} est de {display}{suffix}." if spec.value_type == "number" else f"{spec.label} est {display}."
    return ReadDecision("matched", field_id, answer, value)


def answer_question(question, snapshot, now_s):
    field_id = resolve_intent(question)
    if field_id is None:
        return ReadDecision("unknown_intent")
    return read_field(field_id, snapshot, now_s)
