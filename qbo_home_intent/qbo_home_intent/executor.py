"""Read-only Home Intent executor: bounded snapshot and validated formulation."""

from __future__ import annotations

import time

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from qbo_ha_interfaces.srv import GetEntityState

from .execution_policy import READ_ACTIONS, validate_target, validate_parameters
from .response_builder import (format_read_response, format_opening_feedback, light_state_response,
                               LIGHT_SUCCESS_CODES, READ_SUCCESS_CODES)

# Codes that may safely cross the ROS response boundary. Do not relay
# arbitrary bridge text or raw HA state/attributes.
READ_FAILURE_CODES = frozenset({
    "NOT_CONNECTED", "NOT_READY", "DISCONNECTED", "SESSION_CHANGED",
    "REQUEST_TIMEOUT", "ROS_TIMEOUT", "TIMEOUT", "REQUEST_REJECTED",
    "REQUEST_FAILED", "BUSY", "PROTOCOL_ERROR", "ENTITY_NOT_FOUND",
    "INTERNAL_ERROR", "READ_FAILED", "INVALID_RESPONSE", "ENTITY_MISMATCH",
    "STATE_UNKNOWN", "STATE_UNAVAILABLE", "STATE_INVALID", "READ_NOT_QUALIFIED",
    "INVALID_ATTRIBUTES", "UNIT_INVALID", "DEVICE_CLASS_MISMATCH",
})


def read_failure(code: str) -> tuple[bool, str, str]:
    safe = code if isinstance(code, str) and code in READ_FAILURE_CODES else "READ_FAILED"
    if safe in {"NOT_CONNECTED", "NOT_READY", "DISCONNECTED", "SESSION_CHANGED"}:
        spoken = "Je ne peux pas accéder à Home Assistant pour l'instant."
    elif safe in {"REQUEST_TIMEOUT", "ROS_TIMEOUT", "TIMEOUT"}:
        spoken = "Home Assistant n'a pas répondu à temps."
    elif safe == "ENTITY_NOT_FOUND":
        spoken = "Home Assistant n'a pas retrouvé cet équipement."
    else:
        spoken = "Je n'ai pas pu lire un état fiable dans Home Assistant."
    return False, spoken, safe


class HomeExecutor:
    _TIMEOUT_S = 15.0
    _CONNECT_TIMEOUT_S = 2.0

    def __init__(self, node: Node, opening_bindings=()) -> None:
        self._node = node
        self._opening_commands = {b.command_entity_id for b in opening_bindings}
        self._opening_feedback = {b.feedback_entity_id: b for b in opening_bindings if b.feedback_entity_id}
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
        """Return (success, spoken_response, sanitized result code)."""
        if not validate_target(entity_id, device_class, action) or not validate_parameters(action, parameters):
            return False, "Je ne peux pas traiter cette demande.", "INVALID_REQUEST"
        if entity_id in getattr(self, "_opening_commands", ()):
            # Commands require the node's confirmation path; an actuator
            # must never be treated as a physical feedback source here.
            return read_failure("READ_NOT_QUALIFIED") if action in READ_ACTIONS else (
                False, "Les commandes domotiques sont désactivées.", "READ_ONLY")
        binding = getattr(self, "_opening_feedback", {}).get(entity_id)
        if binding and (action != "read_state" or not binding.feedback_states):
            return read_failure("READ_NOT_QUALIFIED")
        if dry_run:
            return True, "Simulation uniquement. Aucun équipement n'a été sollicité.", "SIMULATED"
        if action in READ_ACTIONS:
            return self._execute_read(action, entity_id, label=label, device_class=device_class)
        # B1 interlock: no write client exists, even for direct callers.
        return False, "Les commandes domotiques sont désactivées.", "READ_ONLY"

    def _execute_read(self, action: str, entity_id: str, label: str = "",
                      device_class: str = "") -> tuple[bool, str, str]:
        ok, state, detail = self.read_state(entity_id)
        if not ok:
            return read_failure(detail)
        binding = getattr(self, "_opening_feedback", {}).get(entity_id)
        if binding:
            return format_opening_feedback(binding, state, detail)
        return format_read_response(action, device_class, state, detail)

    def read_state(self, entity_id: str) -> tuple[bool, str, str]:
        """One on-demand bridge request, with no retry or cached fallback."""
        try:
            if not self._state_cli.wait_for_service(timeout_sec=self._CONNECT_TIMEOUT_S):
                return False, "", "NOT_CONNECTED"
            req = GetEntityState.Request()
            req.entity_id = entity_id
            future = self._state_cli.call_async(req)
            if not self._wait(future):
                # ROS cancellation is local; an eventual late response must
                # never be used or turned into a second request.
                try:
                    future.cancel()
                except Exception:
                    pass
                return False, "", "TIMEOUT"
            resp = future.result()
            if resp is None:
                return False, "", "INVALID_RESPONSE"
            if not resp.success:
                code = resp.error_message
                return False, "", code if isinstance(code, str) and code in READ_FAILURE_CODES else "READ_FAILED"
            state = resp.entity_state
            if state.entity_id != entity_id or state.domain != entity_id.partition(".")[0]:
                return False, "", "ENTITY_MISMATCH"
            if not isinstance(state.state, str) or not isinstance(state.attributes, str):
                return False, "", "INVALID_RESPONSE"
            return True, state.state, state.attributes
        except Exception:
            return False, "", "INTERNAL_ERROR"

    def _wait(self, future) -> bool:
        deadline = time.monotonic() + self._TIMEOUT_S
        while time.monotonic() < deadline:
            if future.done():
                return True
            time.sleep(0.01)
        return False
