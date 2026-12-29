"""Response builder: generates natural language spoken responses in French."""

from __future__ import annotations

import json
from decimal import Decimal, InvalidOperation
import re


class ResponseBuilder:
    def build_query_response(self, entity_id: str, state: str,
                             attributes_json: str, device_class: str) -> str:
        # Legacy caller uses the same validated formatter as HomeExecutor.
        return format_read_response("read_state", device_class, state, attributes_json)[1]

    def build_clarification_request(self, missing_slot: str, candidates: list[str]) -> str:
        prompts = {
            "area": "Dans quelle pièce ?",
            "device_class": "Quel type d'appareil ?",
            "name": "Lequel ?",
            "value": "Quelle valeur ?",
            "action": "Quelle action ou information souhaitez-vous exactement ?",
        }
        question = prompts.get(missing_slot, "Pouvez-vous préciser ?")
        if candidates:
            options = ", ".join(candidates[:5])
            return f"Je ne suis pas sûr. {question} ({options})"
        return question

    def build_confirmation_request(self, warning: str) -> str:
        return warning or "Confirmez-vous cette action ?"

    def build_error_response(self, error_code: str) -> str:
        messages = {
            "NOT_CONNECTED": "Je ne peux pas accéder à la maison pour l'instant.",
            "ENTITY_NOT_FOUND": "Je n'ai pas trouvé cet équipement.",
            "ACTION_NOT_SUPPORTED": "Cette action n'est pas supportée pour cet équipement.",
            "TIMEOUT": "Home Assistant n'a pas répondu à temps.",
            "REJECTED": "Je ne peux pas effectuer cette action.",
            "OPENING_STEP_BY_STEP": "Cet équipement fonctionne par impulsions. Je ne peux pas garantir une ouverture ou une fermeture.",
            "OPENING_COMMAND_UNVERIFIED": "Je ne connais pas une commande d'ouverture dédiée et vérifiée pour cet équipement.",
            "OPENING_FEEDBACK_NOT_QUALIFIED": "Je ne dispose pas d'un retour de position qualifié pour cet équipement.",
            "OPENING_FEEDBACK_READ_ONLY": "Ce capteur est uniquement un retour d'état.",
            "OPENING_CONFIRMATION_REQUIRED": "Je ne peux pas traiter cette commande sans protection de confirmation.",
        }
        return messages.get(error_code, "Une erreur s'est produite.")

    def build_unknown_response(self) -> str:
        return "Je n'ai pas compris. Pouvez-vous reformuler ?"


# Finite numeric states and canonical units only. No guessed units or raw
# HA attributes in speech. Generic sensors without units are unitless.
_TYPED = {
    "temperature": ("HA_TEMPERATURE_VALUE", "La température", {"°C", "°F", "K"}),
    "power": ("HA_POWER_VALUE", "La puissance", {"mW", "W", "kW", "MW", "GW"}),
    "energy": ("HA_ENERGY_VALUE", "L'énergie", {"Wh", "kWh", "MWh", "GWh", "J", "kJ", "MJ", "GJ"}),
    "battery": ("HA_BATTERY_VALUE", "Le niveau de batterie", {"%"}),
}
_GENERIC_UNITS = frozenset({"%", "V", "mV", "A", "mA", "VA", "kVA", "var", "kvar",
    "Hz", "kHz", "lx", "lm", "s", "min", "h", "d", "m", "cm", "mm", "km",
    "m/s", "km/h", "L", "mL", "m³", "L/min", "L/h", "m³/h", "Pa", "hPa", "bar",
    "ppm", "ppb", "µg/m³", "mg/m³", "g", "kg", "B", "kB", "MB", "GB",
    "°", "°C", "°F", "K", "W/m²", "kWh/m²", "dB", "kPa"}) | frozenset(
    unit for _, _, units in _TYPED.values() for unit in units
)
_STATES = {
    "light": {
        "on": ("la lumière est allumée", "HA_LIGHT_ON"),
        "off": ("la lumière est éteinte", "HA_LIGHT_OFF"),
    },
    "switch": {
        "on": ("l'interrupteur est activé", "HA_SWITCH_ON"),
        "off": ("l'interrupteur est désactivé", "HA_SWITCH_OFF"),
    },
    "binary_sensor": {
        "on": ("le capteur est actif", "HA_BINARY_SENSOR_ON"),
        "off": ("le capteur est inactif", "HA_BINARY_SENSOR_OFF"),
    },
    "cover": {
        "open": ("l'équipement est ouvert", "HA_COVER_OPEN"),
        "closed": ("l'équipement est fermé", "HA_COVER_CLOSED"),
        "opening": ("l'équipement est en cours d'ouverture", "HA_COVER_OPENING"),
        "closing": ("l'équipement est en cours de fermeture", "HA_COVER_CLOSING"),
    },
    "climate": {
        "off": ("le chauffage ou la climatisation est arrêté", "HA_CLIMATE_OFF"),
        "heat": ("le mode est chauffage", "HA_CLIMATE_HEAT"),
        "cool": ("le mode est refroidissement", "HA_CLIMATE_COOL"),
        "heat_cool": ("le mode est chauffage et refroidissement", "HA_CLIMATE_HEAT_COOL"),
        "auto": ("le mode est automatique", "HA_CLIMATE_AUTO"),
        "dry": ("le mode est déshumidification", "HA_CLIMATE_DRY"),
        "fan_only": ("le mode est ventilation seule", "HA_CLIMATE_FAN_ONLY"),
    },
}
_OPENING_STATES = {
    "closed": ("l'ouvrant est fermé", "HA_OPENING_CLOSED"),
    "not_closed": ("l'ouvrant n'est pas en position fermée", "HA_OPENING_NOT_CLOSED"),
    "open": ("l'ouvrant est ouvert", "HA_OPENING_OPEN"),
    "not_open": ("l'ouvrant n'est pas en position ouverte", "HA_OPENING_NOT_OPEN"),
    "indication_open": ("le retour de position indique ouvert à cet instant", "HA_OPENING_INDICATION_OPEN"),
    "indication_closed": ("le retour de position indique fermé à cet instant", "HA_OPENING_INDICATION_CLOSED"),
}
READ_CODES_BY_CLASS = {
    **{kind: frozenset(code for _, code in states.values()) for kind, states in _STATES.items()},
    **{kind: frozenset({spec[0]}) for kind, spec in _TYPED.items()},
    "sensor": frozenset({"HA_SENSOR_VALUE", *[spec[0] for spec in _TYPED.values()]}),
    "select": frozenset({"HA_SELECT_OPTION"}),
}
READ_CODES_BY_CLASS["binary_sensor"] |= frozenset(code for _, code in _OPENING_STATES.values())
READ_SUCCESS_CODES = frozenset().union(*READ_CODES_BY_CLASS.values())
LIGHT_SUCCESS_CODES = READ_CODES_BY_CLASS["light"]
_NUMERIC = re.compile(r"[+-]?(?:\d+(?:\.\d+)?|\.\d+)(?:[eE][+-]?\d{1,2})?")


def _invalid(state, kind):
    if state == "unknown":
        text = ("Home Assistant ne connaît pas l'état de cette lumière." if kind == "light"
                else "Home Assistant ne connaît pas l'état de cet équipement.")
        return False, text, "STATE_UNKNOWN"
    if state == "unavailable":
        text = ("Cette lumière est actuellement indisponible dans Home Assistant." if kind == "light"
                else "Cet équipement est actuellement indisponible dans Home Assistant.")
        return False, text, "STATE_UNAVAILABLE"
    text = ("Je n'ai pas reçu d'état valide pour cette lumière." if kind == "light"
            else "Je n'ai pas reçu d'état valide de Home Assistant.")
    return False, text, "STATE_INVALID"


def _number(state):
    if not isinstance(state, str) or len(state) > 64 or not _NUMERIC.fullmatch(state):
        return None
    try:
        number = Decimal(state)
        if not number.is_finite() or not -20 <= number.adjusted() <= 20 or abs(number.as_tuple().exponent) > 40:
            return None
        return format(number, "f").replace(".", ",")
    except (InvalidOperation, ValueError):
        return None


def _attributes(raw):
    try:
        result = json.loads(raw or "{}")
        return result if isinstance(result, dict) else None
    except (TypeError, ValueError, RecursionError):
        return None


def _metadata_error(code):
    return False, "Je n'ai pas reçu une mesure ou un état exploitable dans Home Assistant.", code


def format_read_response(action, kind, state, attributes_json):
    """Inform about one HA snapshot, never assert physical actuation or guess."""
    if not isinstance(state, str) or state in ("unknown", "unavailable", ""):
        return _invalid(state, kind)
    if kind in _STATES:
        entry = _STATES[kind].get(state)
        if entry is None:
            return _invalid(state, kind)
        spoken, code = entry
        return True, f"D'après Home Assistant, {spoken}.", code
    attrs = _attributes(attributes_json)
    if attrs is None:
        return _metadata_error("INVALID_ATTRIBUTES")
    if kind == "select":
        options = attrs.get("options")
        # A select is a known HA catalog value, not arbitrary sensor text.
        if (not isinstance(options, list) or not state.strip() or len(state) > 64
                or not state.isprintable() or state != state.strip()
                or state not in options):
            return _invalid(state, kind)
        return True, f"D'après Home Assistant, le mode sélectionné est {state}.", "HA_SELECT_OPTION"
    if kind not in _TYPED and kind != "sensor":
        return _invalid(state, kind)
    value = _number(state)
    if value is None:
        return _invalid(state, kind)
    declared = attrs.get("device_class")
    unit = attrs.get("unit_of_measurement")
    typed = kind if kind in _TYPED else (declared if isinstance(declared, str) and declared in _TYPED else None)
    if kind in _TYPED and declared not in (None, "", kind):
        return _metadata_error("DEVICE_CLASS_MISMATCH")
    if typed:
        code, label, units = _TYPED[typed]
        if not isinstance(unit, str) or unit not in units:
            return _metadata_error("UNIT_INVALID")
        if typed == "battery" and not 0 <= Decimal(state) <= 100:
            return _invalid(state, kind)
    else:
        code, label = "HA_SENSOR_VALUE", "La valeur"
        if unit is not None and (not isinstance(unit, str) or (unit and unit not in _GENERIC_UNITS)):
            return _metadata_error("UNIT_INVALID")
    suffix = f" {unit}" if unit else ""
    return True, f"D'après Home Assistant, {label.lower()} est de {value}{suffix}.", code


def format_opening_feedback(binding, state, attributes_json):
    """Report only the physical proposition approved for this contact."""
    if state not in ("on", "off"):
        return _invalid(state, "binary_sensor")
    attrs = _attributes(attributes_json)
    if attrs is None:
        return _metadata_error("INVALID_ATTRIBUTES")
    if binding.feedback_device_class and attrs.get("device_class") != binding.feedback_device_class:
        return _metadata_error("DEVICE_CLASS_MISMATCH")
    meaning = binding.feedback_states.get(state)
    if meaning not in _OPENING_STATES:
        return False, "Je ne dispose pas d'un retour de position qualifié pour cet équipement.", "READ_NOT_QUALIFIED"
    spoken, code = _OPENING_STATES[meaning]
    return True, f"D'après Home Assistant, {spoken}.", code


def light_state_response(state):
    return format_read_response("read_state", "light", state, "")
