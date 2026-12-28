"""B1 executor: simulated intents and read-only HA queries."""

from __future__ import annotations

import json
import random
import time

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from qbo_ha_interfaces.srv import GetEntityState

from .execution_policy import READ_ACTIONS, validate_target, validate_parameters


class HomeExecutor:
    _TIMEOUT_S = 15.0
    _CONNECT_TIMEOUT_S = 2.0

    def __init__(self, node: Node) -> None:
        self._node = node
        # ReentrantCallbackGroup allows response callbacks to run while the
        # service handler thread is blocked in the polling loop below.
        _cbg = ReentrantCallbackGroup()
        self._state_cli = node.create_client(GetEntityState, "/ha_bridge/get_entity_state", callback_group=_cbg)

    def execute(
        self,
        action: str,
        entity_id: str,
        device_class: str,
        parameters: dict[str, str],
        dry_run: bool = False,
        label: str = "",
    ) -> tuple[bool, str, str]:
        """Return (success, spoken_response, technical_message)."""
        if not validate_target(entity_id, device_class, action) or not validate_parameters(action, parameters):
            return False, "Je ne peux pas traiter cette demande.", "INVALID_REQUEST"
        if dry_run:
            return True, "Simulation uniquement. Aucun équipement n'a été sollicité.", "SIMULATED"
        if action in READ_ACTIONS:
            return self._execute_read(action, entity_id, label=label, device_class=device_class)
        # Second, intentional B1 interlock: no write client exists in this
        # executor. Even a direct Python caller cannot send an HA command.
        return False, "Les commandes domotiques sont désactivées.", "READ_ONLY"

    def _execute_read(self, action: str, entity_id: str, label: str = "", device_class: str = "") -> tuple[bool, str, str]:
        """Handle query actions by reading entity state from HA."""
        import json as _json
        ok, state, attrs_raw = self.read_state(entity_id)
        if not ok:
            return False, "Je ne peux pas lire l'état de cet appareil.", attrs_raw

        try:
            attrs = _json.loads(attrs_raw) if attrs_raw else {}
        except (ValueError, TypeError):
            attrs = {}

        unit = attrs.get("unit_of_measurement", "")
        name = label.lower() if label else (attrs.get("friendly_name") or entity_id.split(".")[-1].replace("_", " "))

        # Convert Wh to kWh for readability
        display_state = state
        display_unit = unit
        if unit == "Wh":
            try:
                kwh = float(state) / 1000
                display_state = f"{kwh:.1f}"
                display_unit = "kWh"
            except (ValueError, TypeError):
                pass

        value_str = f"{display_state} {display_unit}".strip()

        _read_variants: dict[str, list[str]] = {
            "read_temperature": [
                f"La {name} est de {value_str}.",
                f"Il fait {value_str} ({name}).",
                f"{name.capitalize()} : {value_str}.",
            ],
            "read_power": [
                f"La {name} est de {value_str}.",
                f"{name.capitalize()} : {value_str}.",
            ],
            "read_energy": [
                f"La {name} est de {value_str}.",
                f"{name.capitalize()} : {value_str}.",
            ],
        }

        if action == "read_state":
            variants = self._build_read_state_variants(name, state, attrs, device_class)
        else:
            variants = _read_variants.get(action, [f"{name.capitalize()} : {value_str}."])
        return True, random.choice(variants), f"state={state} unit={unit}"

    @staticmethod
    def _build_read_state_variants(
        name: str, state: str, attrs: dict, device_class: str
    ) -> list[str]:
        # Translations for raw HA states
        _STATE_FR: dict[str, str] = {
            "on": "allumé", "off": "éteint",
            "open": "ouvert", "closed": "fermé", "closing": "en cours de fermeture", "opening": "en cours d'ouverture",
            "unavailable": "indisponible", "unknown": "inconnu",
            "heat": "en chauffe", "cool": "en refroidissement", "auto": "automatique",
            "idle": "en veille",
        }

        if device_class == "cover":
            pos = attrs.get("current_position")
            if pos is not None:
                ouvert = state == "open"
                etat = "ouvert" if ouvert else "fermé"
                return [
                    f"Le {name} est {etat} à {pos} %.",
                    f"{name.capitalize()} : {etat}, position {pos} %.",
                    f"Oui, le {name} est {etat} ({pos} %)." if ouvert else f"Non, le {name} est {etat} ({pos} %).",
                ]
            etat = _STATE_FR.get(state, state)
            return [
                f"Le {name} est {etat}.",
                f"{name.capitalize()} : {etat}.",
            ]

        if device_class in ("light", "switch"):
            etat = _STATE_FR.get(state, state)
            allume = state == "on"
            return [
                f"La {name} est {etat}.",
                f"{'Oui' if allume else 'Non'}, la {name} est {etat}.",
                f"{name.capitalize()} : {etat}.",
            ]

        if device_class == "climate":
            current = attrs.get("current_temperature", "?")
            setpoint = attrs.get("temperature", "?")
            return [
                f"Le {name} : {current} °C mesurés, consigne {setpoint} °C.",
                f"Il fait {current} °C, consigne réglée à {setpoint} °C.",
            ]

        if device_class == "select":
            return [
                f"Le {name} est en mode {state}.",
                f"Mode actuel du {name} : {state}.",
            ]

        if device_class == "battery":
            unit = attrs.get("unit_of_measurement", "%")
            return [
                f"La batterie du {name} est à {state} {unit}.",
                f"{name.capitalize()} : {state} {unit} de charge.",
            ]

        etat = _STATE_FR.get(state, state)
        return [f"{name.capitalize()} : {etat}."]

    def read_state(self, entity_id: str) -> tuple[bool, str, str]:
        """Return (success, state_value, attributes_json)."""
        if not self._state_cli.wait_for_service(timeout_sec=self._CONNECT_TIMEOUT_S):
            return False, "", "NOT_CONNECTED"

        req = GetEntityState.Request()
        req.entity_id = entity_id

        future = self._state_cli.call_async(req)
        if not self._wait(future):
            return False, "", "TIMEOUT"

        resp = future.result()
        if resp.success:
            return True, resp.entity_state.state, resp.entity_state.attributes
        return False, "", resp.error_message

    def _wait(self, future) -> bool:
        """Poll until future done; the MultiThreadedExecutor handles response dispatch."""
        deadline = time.monotonic() + self._TIMEOUT_S
        while not future.done():
            if time.monotonic() > deadline:
                return False
            time.sleep(0.01)
        return True
