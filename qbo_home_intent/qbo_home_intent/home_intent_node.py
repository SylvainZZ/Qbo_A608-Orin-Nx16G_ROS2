"""ROS2 node: home intent pipeline (parse → resolve → execute)."""

from __future__ import annotations

import re
import uuid

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from qbo_home_interfaces.msg import HomeIntent, HomeParameter, HomeTarget, IntentResult
from qbo_home_interfaces.srv import ExecuteHomeIntent, ParseHomeCommand, ResolveHomeIntent

from .dialogue_context import DialogueContextManager
from .executor import HomeExecutor, READ_SUCCESS_CODES, READ_FAILURE_CODES
from .normalizer import normalize
from .resolver import HomeResolver
from .response_builder import ResponseBuilder
from .slot_extractor import SlotExtractor
from .validator import IntentValidator
from .opening_bindings import validate_opening_links
from .reference import load_areas
from .private_data import private_resource
from .execution_policy import (
    CONTROL_ACTIONS, CONTROL_DOMAINS, PARAM_UNITS, family_matches, fingerprint, parameter_dict,
    validate_parameters, validate_target,
)

# Default device_class inferred from action when the user doesn't name an object type
_ACTION_DEFAULT_CLASS: dict[str, str] = {
    "set_brightness": "light",
    "set_color": "light",
    "open": "cover",
    "close": "cover",
    "stop": "cover",
    "set_position": "cover",
    "set_temperature": "climate",
    "select_option": "select",
    "read_temperature": "temperature",
    "read_power": "power",
    "read_energy": "energy",
}


class HomeIntentNode(Node):
    def __init__(self) -> None:
        super().__init__("home_intent")

        self._resolver = HomeResolver()
        self._extractor = SlotExtractor(objects=self._resolver.objects)
        self._validator = IntentValidator()
        validate_opening_links(self._resolver.opening_bindings,
                               load_areas(private_resource("config/areas.yaml")), self._validator)
        self._executor = HomeExecutor(self, opening_bindings=self._resolver.opening_bindings)
        self._response = ResponseBuilder()
        self._context = DialogueContextManager()

        # ReentrantCallbackGroup lets service callbacks run concurrently so the
        # executor thread is free to process ha_bridge client responses.
        _cbg = ReentrantCallbackGroup()
        self.create_service(ParseHomeCommand, "~/parse", self._handle_parse, callback_group=_cbg)
        self.create_service(ResolveHomeIntent, "~/resolve", self._handle_resolve, callback_group=_cbg)
        self.create_service(ExecuteHomeIntent, "~/execute", self._handle_execute, callback_group=_cbg)

        self.get_logger().info("home_intent node ready")

    # ------------------------------------------------------------------
    # Service handlers
    # ------------------------------------------------------------------

    def _handle_parse(
        self,
        request: ParseHomeCommand.Request,
        response: ParseHomeCommand.Response,
    ) -> ParseHomeCommand.Response:
        try:
            intent = self._parse(request.text, request.session_id)
            response.intent = intent

            if request.resolve or request.execute:
                intent = self._resolve(intent, request.session_id)
                response.intent = intent

            if request.execute and intent.status == HomeIntent.STATUS_RESOLVED:
                result = self._execute(intent, dry_run=False, session_id=request.session_id)
                response.result = result
                response.success = result.success
            else:
                response.result = self._build_status_result(intent, request.session_id)
                response.success = not request.execute

        except Exception:  # noqa: BLE001
            self.get_logger().error("parse handler error")
            response.success = False
            response.error_message = "INTERNAL_ERROR"

        return response

    def _handle_resolve(
        self,
        request: ResolveHomeIntent.Request,
        response: ResolveHomeIntent.Response,
    ) -> ResolveHomeIntent.Response:
        try:
            # Never resolve client-supplied slots as authoritative.
            fresh = self._parse(request.intent.raw_text, request.session_id)
            fresh.request_id = request.intent.request_id or fresh.request_id
            response.resolved_intent = self._resolve(fresh, request.session_id)
            response.success = True
        except Exception:  # noqa: BLE001
            self.get_logger().error("resolve handler error")
            response.success = False
            response.error_message = "INTERNAL_ERROR"
        return response

    def _handle_execute(
        self,
        request: ExecuteHomeIntent.Request,
        response: ExecuteHomeIntent.Response,
    ) -> ExecuteHomeIntent.Response:
        try:
            submitted = request.intent
            fresh = self._parse(submitted.raw_text, "")
            fresh.request_id = submitted.request_id or fresh.request_id
            fresh = self._resolve(fresh, "")
            if fresh.status != HomeIntent.STATUS_RESOLVED or fresh.confirmation_required:
                # A client cannot clear a confirmation bit or turn a rejected
                # or ambiguous utterance into an executable intent.
                result = self._build_status_result(fresh, "")
            elif not submitted.request_id or fingerprint(submitted) != fingerprint(fresh):
                result = self._refusal(fresh, "INTENT_MISMATCH")
            else:
                result = self._execute(fresh, dry_run=request.dry_run)
            response.result = result
            response.success = result.success
        except Exception:  # noqa: BLE001
            self.get_logger().error("execute handler error")
            response.success = False
            response.error_message = "INTERNAL_ERROR"
        return response

    # ------------------------------------------------------------------
    # Pipeline steps
    # ------------------------------------------------------------------

    def _parse(self, text: str, session_id: str) -> HomeIntent:
        normalized = normalize(text)
        slots = self._extractor.extract(normalized)
        if "?" in text and slots.intent_type == HomeIntent.INTENT_CONTROL:
            slots.reason = "QUERY_CONTROL_CONFLICT"
            slots.missing_slot = ""

        intent = HomeIntent()
        intent.request_id = str(uuid.uuid4())
        intent.stamp = self.get_clock().now().to_msg()
        intent.raw_text = text
        intent.intent_type = slots.intent_type
        intent.action = slots.action
        intent.target = HomeTarget(
            area=slots.area,
            device_class=slots.device_class,
            name=slots.name,
            entity_id=slots.entity_id,
        )
        intent.parameters = [
            HomeParameter(name=k, value=v, unit=PARAM_UNITS.get(k, "")) for k, v in slots.parameters.items()
        ]
        intent.reason_code = slots.reason
        intent.missing_slot = slots.missing_slot
        intent.confidence = 0.0 if slots.reason else 1.0  # grammar match, not a probability
        intent.status = (HomeIntent.STATUS_NEEDS_CLARIFICATION if slots.missing_slot else
                         HomeIntent.STATUS_REJECTED if slots.reason else HomeIntent.STATUS_PARSED)
        return intent

    def _build_status_result(self, intent: HomeIntent, session_id: str) -> IntentResult:
        result = IntentResult()
        result.request_id = intent.request_id
        result.stamp = self.get_clock().now().to_msg()
        result.intent = intent
        result.success = False
        result.status = IntentResult.STATUS_NOT_EXECUTED
        result.error_code = "NOT_EXECUTED"
        if intent.intent_type == HomeIntent.INTENT_CANCEL:
            result.status = IntentResult.STATUS_CANCELLED
            result.error_code = "CANCELLED"
            result.spoken_response = "Demande annulée."
        elif intent.status == HomeIntent.STATUS_NEEDS_CLARIFICATION:
            result.error_code = "NEEDS_CLARIFICATION"
            result.status = IntentResult.STATUS_NEEDS_CLARIFICATION
            result.spoken_response = self._response.build_clarification_request(
                intent.missing_slot, list(intent.candidates)
            )
        elif intent.status == HomeIntent.STATUS_REJECTED:
            result.status = IntentResult.STATUS_FAILED
            result.error_code = "REJECTED"
            code = intent.reason_code if intent.reason_code in {
                "OPENING_COMMAND_UNVERIFIED", "OPENING_STEP_BY_STEP", "OPENING_FEEDBACK_NOT_QUALIFIED",
                "OPENING_FEEDBACK_READ_ONLY", "OPENING_CONFIRMATION_REQUIRED",
            } else "REJECTED"
            result.spoken_response = self._response.build_error_response(code)
        elif intent.status == HomeIntent.STATUS_RESOLVED and intent.confirmation_required:
            result.status = IntentResult.STATUS_NEEDS_CONFIRMATION
            result.error_code = "NEEDS_CONFIRMATION"
            # Recompute the validated warning even for stateless parse/execute.
            # Do not depend on a pending session from an earlier utterance.
            _, warning = self._validator.get_risk(
                intent.target.entity_id, intent.target.entity_id.partition(".")[0],
                intent.action, parameter_dict(intent.parameters) or {},
            )
            result.spoken_response = self._response.build_confirmation_request(warning)
        elif intent.status == HomeIntent.STATUS_RESOLVED:
            result.spoken_response = "Intention identifiée, non exécutée."
        else:
            result.spoken_response = self._response.build_unknown_response()
        return result

    def _refusal(self, intent: HomeIntent, code: str) -> IntentResult:
        result = IntentResult()
        result.request_id = intent.request_id
        result.stamp = self.get_clock().now().to_msg()
        result.intent = intent
        result.success = False
        result.status = IntentResult.STATUS_FAILED
        result.error_code = code
        result.spoken_response = (
            "Les commandes domotiques sont désactivées."
            if code == "READ_ONLY" else "Je ne peux pas effectuer cette demande."
        )
        return result

    def _resolve(self, intent: HomeIntent, session_id: str) -> HomeIntent:
        if intent.status != HomeIntent.STATUS_PARSED:
            if intent.intent_type == HomeIntent.INTENT_CANCEL and session_id:
                self._context.close(session_id)
            return intent
        # Neither cancellation, status nor
        # an unknown utterance can be resolved as an executable action.
        if not family_matches(intent.intent_type, intent.action):
            intent.status = HomeIntent.STATUS_REJECTED
            if intent.intent_type == HomeIntent.INTENT_CANCEL and session_id:
                self._context.close(session_id)
            return intent
        params_dict = parameter_dict(intent.parameters)
        if params_dict is None or not validate_parameters(intent.action, params_dict):
            intent.status = HomeIntent.STATUS_REJECTED
            intent.reason_code = "INVALID_PARAMETERS"
            return intent
        # A reviewed functional relationship is scoped to these exact
        # physical endpoints, never to the switch or binary_sensor domain.
        bindings = getattr(self._resolver, "opening_bindings", ())
        supplied_id = intent.target.entity_id
        binding = next((b for b in bindings if supplied_id and supplied_id in
                        (b.command_entity_id, b.feedback_entity_id)), None)
        mapped_open = False
        if binding:
            if intent.target.area and intent.target.area != binding.area:
                intent.status = HomeIntent.STATUS_NEEDS_CLARIFICATION
                intent.reason_code = "TARGET_NOT_FOUND_OR_CONFLICT"
                intent.missing_slot = "area"
                return intent
            from_command = supplied_id == binding.command_entity_id
            kind = "switch" if from_command else "binary_sensor"
            if intent.target.device_class not in ("", kind):
                intent.status = HomeIntent.STATUS_REJECTED
                intent.reason_code = "CAPABILITY_REJECTED"
                return intent
            if intent.intent_type == HomeIntent.INTENT_QUERY:
                explicit_command_id = from_command and re.search(
                    r"(?<!\w)" + re.escape(supplied_id) + r"(?!\w)", normalize(intent.raw_text))
                if (intent.action != "read_state" or explicit_command_id
                        or not binding.feedback_entity_id or not binding.feedback_states):
                    intent.status = HomeIntent.STATUS_REJECTED
                    intent.reason_code = "OPENING_FEEDBACK_NOT_QUALIFIED"
                    return intent
                intent.target.entity_id = binding.feedback_entity_id
                intent.target.device_class = "binary_sensor"
            elif not from_command:
                intent.status = HomeIntent.STATUS_REJECTED
                intent.reason_code = "OPENING_FEEDBACK_READ_ONLY"
                return intent
            elif intent.action != "open" or binding.command_mode != "dedicated_open":
                # In particular a toggle / step pulse is not an open command.
                intent.status = HomeIntent.STATUS_REJECTED
                intent.reason_code = ("OPENING_STEP_BY_STEP" if binding.command_mode == "step_by_step"
                                      else "OPENING_COMMAND_UNVERIFIED")
                return intent
            else:
                intent.action = "turn_on"
                intent.target.device_class = "switch"
                mapped_open = True
        # Infer device_class from action when the user doesn't specify an object type
        if not intent.target.device_class and intent.action and not intent.target.entity_id:
            intent.target.device_class = _ACTION_DEFAULT_CLASS.get(intent.action, "")

        if not (intent.target.device_class or intent.target.entity_id or intent.target.name):
            intent.status = HomeIntent.STATUS_NEEDS_CLARIFICATION
            intent.reason_code = "TARGET_TYPE_MISSING"
            intent.missing_slot = "device_class"
            return intent

        candidates = self._resolver.resolve(
            # For an exact bound endpoint, the functional area was checked
            # above; the HA entity itself may be unassigned in the inventory.
            area="" if binding else intent.target.area,
            device_class=intent.target.device_class,
            name=intent.target.name,
            entity_id=intent.target.entity_id,
            allowed_domains=CONTROL_DOMAINS.get(intent.action),
        )

        if not candidates:
            intent.status = HomeIntent.STATUS_NEEDS_CLARIFICATION
            intent.reason_code = "TARGET_NOT_FOUND_OR_CONFLICT"
            intent.missing_slot = "name"
            return intent

        if len(candidates) > 1:
            intent.status = HomeIntent.STATUS_NEEDS_CLARIFICATION
            intent.reason_code = "TARGET_AMBIGUOUS"
            intent.missing_slot = "name" if intent.target.area else "area"
            intent.candidates = [c.get("label", "") or "Équipement" for c in candidates[:5]]
            return intent

        # A partial inventory is not evidence that the speaker meant its only
        # registered actuator. Generic controls require an independent location
        # or concrete target before resolution, even with one candidate.
        if (intent.intent_type == HomeIntent.INTENT_CONTROL and not intent.target.entity_id
                and not intent.target.area and not intent.target.name):
            intent.status = HomeIntent.STATUS_NEEDS_CLARIFICATION
            intent.reason_code = "TARGET_SCOPE_REQUIRED"
            intent.missing_slot = "area"
            return intent

        obj = candidates[0]
        endpoint = obj.get("entity_id", "")
        # Generic resolution must not accidentally pick an opening actuator
        # or unqualified feedback when no explicit binding was selected.
        resolved_binding = next((b for b in bindings if endpoint in
                                 (b.command_entity_id, b.feedback_entity_id)), None)
        if resolved_binding and not binding:
            if endpoint == resolved_binding.command_entity_id or intent.intent_type == HomeIntent.INTENT_CONTROL:
                intent.status = HomeIntent.STATUS_REJECTED
                intent.reason_code = ("OPENING_COMMAND_UNVERIFIED" if intent.intent_type == HomeIntent.INTENT_CONTROL
                                      else "OPENING_FEEDBACK_NOT_QUALIFIED")
                return intent
            if not resolved_binding.feedback_states:
                intent.status = HomeIntent.STATUS_REJECTED
                intent.reason_code = "OPENING_FEEDBACK_NOT_QUALIFIED"
                return intent
        intent.target.entity_id = endpoint
        intent.target.area = binding.area if binding else obj.get("area", "")
        intent.target.name = obj.get("label", intent.target.name)
        intent.target.device_class = obj.get("device_class", intent.target.device_class)
        intent.target.aliases = obj.get("aliases", [])

        valid, _ = self._validator.validate_action(intent.target.device_class, intent.action)
        if not valid or not validate_target(intent.target.entity_id, intent.target.device_class, intent.action):
            intent.status = HomeIntent.STATUS_REJECTED
            intent.reason_code = "CAPABILITY_REJECTED"
            self.get_logger().warn("Intent capability or target rejected")
            return intent

        canonical = self._validator.canonical_parameters(intent.target.device_class, intent.action, params_dict)
        if canonical is None:
            intent.status = HomeIntent.STATUS_REJECTED
            intent.reason_code = "CAPABILITY_VALUE_REJECTED"
            return intent
        params_dict = canonical
        intent.parameters = [HomeParameter(name=k, value=v, unit=PARAM_UNITS.get(k, ""))
                             for k, v in canonical.items()]
        risk, warning = self._validator.get_risk(
            intent.target.entity_id,
            intent.target.entity_id.split(".")[0],
            intent.action,
            params_dict,
        )
        if mapped_open and (not self._validator.confirmation_required(risk) or not warning.strip()):
            intent.status = HomeIntent.STATUS_REJECTED
            intent.reason_code = "OPENING_CONFIRMATION_REQUIRED"
            return intent
        intent.risk_level = risk
        intent.confirmation_required = self._validator.confirmation_required(risk)
        intent.status = HomeIntent.STATUS_RESOLVED
        intent.reason_code = ""

        # Store pending action in dialogue context when confirmation needed
        if intent.confirmation_required and session_id:
            session = self._context.get_or_create(session_id)
            session.waiting_confirmation = True
            session.pending_action = {
                "action": intent.action,
                "entity_id": intent.target.entity_id,
                "device_class": intent.target.device_class,
                "parameters": params_dict,
                "warning": warning,
            }
            self._context.update(session)

        return intent

    def _execute(self, intent: HomeIntent, dry_run: bool, session_id: str = "") -> IntentResult:
        # _execute is a second entry boundary, including the parse+execute
        # path. A caller cannot turn a non-resolved intent into a command.
        if intent.status != HomeIntent.STATUS_RESOLVED or intent.confirmation_required:
            return self._build_status_result(intent, session_id)
        if not family_matches(intent.intent_type, intent.action):
            return self._refusal(intent, "INTENT_FAMILY_MISMATCH")
        params_dict = parameter_dict(intent.parameters)
        if params_dict is None or not validate_parameters(intent.action, params_dict):
            return self._refusal(intent, "INVALID_PARAMETERS")
        if not validate_target(intent.target.entity_id, intent.target.device_class, intent.action):
            return self._refusal(intent, "INVALID_TARGET")
        valid, _ = self._validator.validate_action(intent.target.device_class, intent.action)
        if not valid:
            return self._refusal(intent, "CAPABILITY_REJECTED")
        if self._validator.canonical_parameters(intent.target.device_class, intent.action, params_dict) != params_dict:
            return self._refusal(intent, "CAPABILITY_VALUE_REJECTED")
        risk, _ = self._validator.get_risk(
            intent.target.entity_id, intent.target.entity_id.split(".")[0], intent.action, params_dict,
        )
        if self._validator.confirmation_required(risk):
            intent.confirmation_required = True
            return self._build_status_result(intent, session_id)
        for binding in getattr(self._resolver, "opening_bindings", ()):
            if intent.target.entity_id == binding.command_entity_id:
                # Any qualified command already returned for confirmation
                # above; never let a bound actuator be read as position.
                return self._refusal(intent, "READ_ONLY" if intent.action in CONTROL_ACTIONS else
                                     "OPENING_FEEDBACK_NOT_QUALIFIED")
            if intent.target.entity_id == binding.feedback_entity_id and not binding.feedback_states:
                return self._refusal(intent, "OPENING_FEEDBACK_NOT_QUALIFIED")
        if intent.action in CONTROL_ACTIONS and not dry_run:
            return self._refusal(intent, "READ_ONLY")

        result = IntentResult()
        result.request_id = intent.request_id
        result.stamp = self.get_clock().now().to_msg()
        result.intent = intent
        success, spoken, _technical = self._executor.execute(
            action=intent.action,
            entity_id=intent.target.entity_id,
            device_class=intent.target.device_class,
            parameters=params_dict,
            dry_run=dry_run,
            label=intent.target.name,
        )
        result.success = success
        result.status = (
            IntentResult.STATUS_SIMULATED if success and dry_run else
            IntentResult.STATUS_SUCCESS if success else IntentResult.STATUS_FAILED
        )
        result.spoken_response = spoken
        result.error_code = ("SIMULATED" if success and dry_run else "" if success else
                             _technical if isinstance(_technical, str) and _technical in READ_FAILURE_CODES
                             else "EXECUTION_FAILED")
        # No device was modified during B1, including a successful simulation.
        # Avoid echoing raw HA responses and private entity/parameter data.
        result.technical_message = ("SIMULATED" if success and dry_run else
                                    _technical if success and isinstance(_technical, str) and _technical in READ_SUCCESS_CODES else "")
        return result
