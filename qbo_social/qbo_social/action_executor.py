#!/usr/bin/env python3
"""
Action Executor - Orchestrateur principal des actions comportementales.
Reçoit les intents, route vers les handlers appropriés, et publie les résultats.
"""

import rclpy
from rclpy.node import Node
import json
import re
import time
from rclpy.executors import ExternalShutdownException
import sys
import os

from qbo_msgs.msg import BehaviorIntent, SocialEvent
from std_msgs.msg import Header

class SocialActionExecutor(Node):
    """
    Orchestrateur principal des actions comportementales.

    Responsabilités :
    - Recevoir les intents via /qbo_social/intent
    - Router vers le handler approprié
    - Exécuter l'action
    - Publier ACTION_DONE ou ACTION_FAILED
    """

    def __init__(self, *, parameter_overrides=None):
        super().__init__('qbo_social_action_executor', parameter_overrides=parameter_overrides)
        self.declare_parameter('energy_bootstrap_only', False)
        if self.get_parameter('energy_bootstrap_only').value:
            from qbo_social.clients.bringup_client import BringupClient
            self.bringup_client = BringupClient(self, wait=False)
            self.bootstrap_pub = self.create_publisher(SocialEvent, '/qbo_social/bootstrap_result', 10)
            self.bootstrap_sub = self.create_subscription(BehaviorIntent, '/qbo_social/bootstrap_intent',
                                                          self._on_bootstrap, 10)
            self.bootstrap_timer = self.create_timer(0.25, self._poll_bootstrap)
            self._bootstrap_pending = {}
            self._bootstrap_attempted = {}
            self.declare_parameter('energy_announcements_enabled', False)
            if self.get_parameter('energy_announcements_enabled').value:
                from qbo_social.clients.tts_client import TTSClient
                from qbo_social.energy_speech import SpeechLedger
                self.tts_client = TTSClient(self, wait=False)
                self._speech_ledger = SpeechLedger()
                self._speech_decision = None
                self._speech_stamp = 0
                self._speech_received = 0.0
                self._speech_transit = 0.0
                self._speech_next = None
                self._speech_inflight = None
                self.speech_pub = self.create_publisher(SocialEvent, '/qbo_social/energy_announcement_result', 10)
                self.speech_sub = self.create_subscription(BehaviorIntent, '/qbo_social/energy_announcement_intent', self._on_speech, 10)
                self.speech_decision_sub = self.create_subscription(SocialEvent, '/qbo_social/energy_decision', self._on_speech_decision, 10)
                self.speech_timer = self.create_timer(0.25, self._poll_speech)
                self.get_logger().info('Action Executor: restricted energy announcements enabled')
            self.dialogue = None
            self.declare_parameter('energy_dialogue_enabled', False)
            if self.get_parameter('energy_announcements_enabled').value and self.get_parameter('energy_dialogue_enabled').value:
                from qbo_social.dialogue_ros import DialogueExecutor
                self.dialogue = DialogueExecutor(self)
            self.get_logger().info('Action Executor: restricted authorized profile bootstrap')
            return

        # Import des clients
        sys.path.append(os.path.join(os.path.dirname(__file__), 'clients'))
        from follower_client import FollowerClient
        from bringup_client import BringupClient
        from display_client import DisplayClient
        from tts_client import TTSClient
        from aiml_client import AimlClient


        # =============================
        # 1. INITIALISER LES CLIENTS
        # =============================
        self.get_logger().info("Initializing clients...")

        self.follower_client = FollowerClient(self)
        self.bringup_client = BringupClient(self)
        self.display_client = DisplayClient(self)
        self.tts_client = TTSClient(self)
        self.aiml_client = AimlClient(self)

        # =============================
        # 2. ENREGISTRER LES HANDLERS
        # =============================
        self.handlers = {}
        self._register_handlers()

        # =============================
        # 3. CRÉER SUBSCRIBER/PUBLISHER
        # =============================
        self.sub_intent = self.create_subscription(
            BehaviorIntent,
            '/qbo_social/intent',
            self._on_intent,
            10
        )

        self.pub_event = self.create_publisher(
            SocialEvent,
            '/qbo_social/events',
            10
        )

        self.get_logger().info(
            f"SocialActionExecutor started with {len(self.handlers)} handlers"
        )

    # =============================
    # ENREGISTREMENT DES HANDLERS
    # =============================
    def _on_bootstrap(self, intent):
        if intent.intent_type not in ('BOOTSTRAP_MINIMAL', 'BOOTSTRAP_PROFILE'):
            return
        try:
            row = json.loads(intent.payload_json)
            arm_id = row.get('arm_id')
            profile = row.get('profile')
            allowed = ('MINIMAL',) if intent.intent_type == 'BOOTSTRAP_MINIMAL' else ('VOICE_OUTPUT', 'VOICE_INPUT', 'CONVERSATION_ENGINE')
            stamp = intent.stamp.sec * 1_000_000_000 + intent.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if (not isinstance(row, dict) or set(row) != {'profile', 'arm_id'}
                    or profile not in allowed or profile in self._bootstrap_pending or not isinstance(arm_id, str)
                    or not re.fullmatch(r'[a-f0-9]{32}', arm_id) or self._bootstrap_attempted.get(profile) == arm_id
                    or stamp <= 0 or not -2.0 <= age < 3.0):
                return
        except (ValueError, TypeError, AttributeError, OverflowError):
            return
        self._bootstrap_attempted[profile] = arm_id
        try:
            nodes = self.get_node_names_and_namespaces()
            managers = [(name, namespace) for name, namespace in nodes if name == 'qbo_bringup_manager']
            if managers != [('qbo_bringup_manager', '/')]:
                self._bootstrap_result(profile, arm_id, 'REFUSED', 'Unique Bringup Manager not confirmed')
                return
            future = (self.bringup_client.request_minimal_bootstrap(arm_id) if profile == 'MINIMAL'
                      else self.bringup_client.request_dependent_bootstrap(profile, arm_id))
            if future is None:
                self._bootstrap_result(profile, arm_id, 'REFUSED', 'ManageProfile service unavailable')
                return
            self._bootstrap_pending[profile] = (arm_id, future, time.monotonic() + 20.0)
            self._bootstrap_result(profile, arm_id, 'REQUESTED', 'Request sent; waiting for manager response')
        except Exception as exc:
            self._bootstrap_result(profile, arm_id, 'INDETERMINATE', type(exc).__name__)

    def _poll_bootstrap(self):
        for profile, (arm_id, future, deadline) in list(self._bootstrap_pending.items()):
            if not future.done() and time.monotonic() < deadline:
                continue
            del self._bootstrap_pending[profile]
            if not future.done():
                try:
                    self.bringup_client.service.remove_pending_request(future)
                except Exception:
                    pass
                self._bootstrap_result(profile, arm_id, 'INDETERMINATE', 'Response timeout; no retry, check STATUS')
                continue
            try:
                response = future.result()
                if response.success and response.profile_state == 2:
                    self._bootstrap_result(profile, arm_id, 'LAUNCH_CONFIRMED', response.message)
                else:
                    self._bootstrap_result(profile, arm_id, 'REFUSED_OR_FAILED', response.message)
            except Exception as exc:
                self._bootstrap_result(profile, arm_id, 'INDETERMINATE', type(exc).__name__)

    def _bootstrap_result(self, profile, arm_id, status, message):
        event = SocialEvent()
        stamp = self.get_clock().now().to_msg()
        event.header.stamp = event.stamp = stamp
        event.header.frame_id = 'qbo_social'
        event.source = 'action_executor'
        event.event_type = 'MINIMAL_BOOTSTRAP_RESULT' if profile == 'MINIMAL' else 'PROFILE_BOOTSTRAP_RESULT'
        event.payload_json = json.dumps({
            'profile': profile, 'arm_id': arm_id, 'result': status, 'message': message,
            'launch_confirmed': status == 'LAUNCH_CONFIRMED', 'hardware_ready': None,
        })
        self.bootstrap_pub.publish(event)
        self.get_logger().info(f'Bootstrap {profile}: {status}: {message}')

    def _on_speech_decision(self, event):
        from qbo_social.energy_behavior import valid_decision
        if event.source != 'system_mode_manager' or event.event_type != 'ENERGY_DECISION_UPDATED':
            return
        try:
            row = json.loads(event.payload_json)
            stamp = event.stamp.sec * 1_000_000_000 + event.stamp.nanosec
            transit = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp <= self._speech_stamp or stamp <= 0 or not -2.0 <= transit < 3.0 or not valid_decision(row):
                return
            self._speech_decision, self._speech_stamp = row, stamp
            self._speech_received, self._speech_transit = time.monotonic(), max(0.0, transit)
        except (ValueError, TypeError, AttributeError, OverflowError):
            return

    def _on_speech(self, intent):
        from qbo_social.energy_speech import PHRASES, INTENT, TEST_INTENT
        try:
            row = json.loads(intent.payload_json)
            if not isinstance(row, dict) or set(row) != {'announcement_id', 'kind', 'decision_stamp_ns'}:
                return
            kind, ident, decision_stamp = row['kind'], row['announcement_id'], row['decision_stamp_ns']
            if (not isinstance(kind, str) or kind not in PHRASES
                    or intent.intent_type != (TEST_INTENT if kind == 'TEST' else INTENT)
                    or not isinstance(ident, str) or not re.fullmatch(r'[a-f0-9]{32}', ident)
                    or type(decision_stamp) is not int or decision_stamp <= 0):
                return
            stamp = intent.stamp.sec * 1_000_000_000 + intent.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            if stamp <= 0 or not -2.0 <= age < 3.0 or decision_stamp > stamp:
                return
            try:
                pubs = self.get_publishers_info_by_topic('/qbo_social/energy_announcement_intent')
            except Exception:
                return
            if [(p.node_name, p.node_namespace) for p in pubs] != [('qbo_social_behavior_engine', '/')]:
                return
            if self._speech_inflight is not None and self._speech_inflight[0] == ident:
                return
            if self._speech_next is not None:
                old_id, old_kind, _, _ = self._speech_next
                if ident == old_id:
                    return
                if kind == 'TEST' or (old_kind.endswith('CRITICAL') and not kind.endswith('CRITICAL')):
                    self._speech_result(ident, kind, 'SUPPRESSED', 'Higher priority announcement waiting')
                    return
                self._speech_result(old_id, old_kind, 'CANCELED', 'Superseded by newer announcement')
            self._speech_next = (ident, kind, decision_stamp, time.monotonic() + (130.0 if self._speech_inflight else 65.0 if self.dialogue is not None and self.dialogue.speaking() else 30.0))
        except (ValueError, TypeError, AttributeError, OverflowError):
            return

    def _poll_speech(self):
        from qbo_social.energy_speech import PHRASES, speech_kind, voice_ready, test_ready
        now = time.monotonic()
        if self._speech_inflight is not None:
            ident, kind, future, deadline = self._speech_inflight
            if not future.done() and now < deadline:
                return
            self._speech_inflight = None
            if not future.done():
                try:
                    self.tts_client.service.remove_pending_request(future)
                except Exception:
                    pass
                self._speech_result(ident, kind, 'INDETERMINATE', 'TTS timeout; no retry')
            else:
                try:
                    self._speech_result(ident, kind, 'TTS_CONFIRMED' if future.result().success else 'TTS_FAILED',
                                        'TTS service response; physical audibility not inferred')
                except Exception as exc:
                    self._speech_result(ident, kind, 'INDETERMINATE', type(exc).__name__)
        if self._speech_next is None:
            return
        # The physical TTS queue is shared. D5 takes precedence over all new
        # dialogue speech; only a previously issued bounded speech can finish.
        if self.dialogue is not None and self.dialogue.speaking():
            return
        ident, kind, decision_stamp, deadline = self._speech_next
        if now >= deadline:
            self._speech_next = None
            self._speech_result(ident, kind, 'EXPIRED', 'TTS or qualified decision not available; no retry')
            return
        if (self._speech_stamp < decision_stamp or self._speech_decision is None
                or self._speech_transit + now - self._speech_received >= 3.0):
            return
        row = self._speech_decision
        if (not voice_ready(row) or (kind == 'TEST' and not test_ready(row))
                or (kind != 'TEST' and speech_kind(row) != kind)):
            self._speech_next = None
            self._speech_result(ident, kind, 'CANCELED', 'Current qualified decision or voice profile changed')
            return
        try:
            nodes = self.get_node_names_and_namespaces()
            if ([(n, ns) for n, ns in nodes if n == 'qbo_tts_pico'] != [('qbo_tts_pico', '/')]
                    or not self.tts_client.service.service_is_ready()):
                return
        except Exception:
            return
        self._speech_next = None
        try:
            if not self._speech_ledger.claim(kind):
                self._speech_result(ident, kind, 'SUPPRESSED', 'Persistent attempt cooldown; no retry')
                return
            future = self.tts_client.request_speech(PHRASES[kind])
            if future is None:
                self._speech_result(ident, kind, 'REFUSED', 'TTS unavailable after claim')
                return
            self._speech_inflight = (ident, kind, future, now + 125.0)
            self._speech_result(ident, kind, 'REQUESTED', 'Fixed phrase sent to Pico TTS')
        except Exception as exc:
            self._speech_result(ident, kind, 'INDETERMINATE', type(exc).__name__)

    def _speech_result(self, ident, kind, result, detail):
        event = SocialEvent()
        stamp = self.get_clock().now().to_msg()
        event.header.stamp = event.stamp = stamp
        event.header.frame_id = 'qbo_social'
        event.source = 'action_executor'
        event.event_type = 'ENERGY_ANNOUNCEMENT_RESULT'
        event.payload_json = json.dumps({'announcement_id': ident, 'kind': kind,
                                         'result': result, 'detail': detail,
                                         'audible_confirmed': None})
        self.speech_pub.publish(event)
        self.get_logger().info(f'Energy announcement {kind} {ident}: {result}: {detail}')

    def _register_handlers(self):
        """
        Enregistre tous les handlers d'actions.
        Format : { "INTENT_TYPE": HandlerInstance }
        """

        from aiml_client import QueryAIMLAction
        # Import des actions
        sys.path.append(os.path.join(os.path.dirname(__file__), 'actions'))
        from tracking_actions import (
            TrackFaceHeadOnlyAction, TrackFaceFullAction,
            StopFaceTrackingAction, StartPersonSearchAction, StopPersonSearchAction
        )
        from display_actions import (
            SetNoseColorAction, ShowSmileAction,
            DisplayTextAction, ClearDisplayAction
        )
        from speech_actions import SayShortPhraseAction, SpeakTextAction, StopSpeakingAction
        from social_actions import GreetPersonAction, ExpressRecognitionAction, ExpressEmotionAction
        from profile_actions import StartProfileAction, StopProfileAction

        # Tracking actions
        tracking_handlers = [
            TrackFaceHeadOnlyAction(self, self.follower_client),
            TrackFaceFullAction(self, self.follower_client),
            StopFaceTrackingAction(self, self.follower_client),
            StartPersonSearchAction(self, self.follower_client),
            StopPersonSearchAction(self, self.follower_client),
        ]

        # Display actions
        display_handlers = [
            SetNoseColorAction(self, self.display_client),
            ShowSmileAction(self, self.display_client),
            DisplayTextAction(self, self.display_client),
            ClearDisplayAction(self, self.display_client),
        ]

        # Speech actions
        speech_handlers = [
            SayShortPhraseAction(self, self.tts_client),
            SpeakTextAction(self, self.tts_client),
            StopSpeakingAction(self, self.tts_client),
        ]

        # Social actions
        social_handlers = [
            GreetPersonAction(self, self.display_client, self.tts_client),
            ExpressRecognitionAction(self, self.display_client, self.tts_client),
            ExpressEmotionAction(self, self.display_client, self.tts_client),
        ]

        # Profile actions
        profile_handlers = [
            StartProfileAction(self, self.bringup_client),
            StopProfileAction(self, self.bringup_client),
        ]

        # AIML actions
        aiml_handlers = [
            QueryAIMLAction(self, self.aiml_client, self.tts_client),
        ]

        # Enregistrer tous les handlers
        all_handlers = (
            tracking_handlers +
            display_handlers +
            speech_handlers +
            social_handlers +
            profile_handlers +
            aiml_handlers
        )

        for handler in all_handlers:
            for intent_type in handler.intent_types:
                self.handlers[intent_type] = handler
                self.get_logger().info(
                    f"  Registered: {intent_type} → {handler.__class__.__name__}"
                )

    # =============================
    # DISPATCH DES INTENTS
    # =============================
    def _on_intent(self, intent: BehaviorIntent):
        """
        Callback principal : reçoit un intent et le route vers le handler approprié.
        """
        intent_type = intent.intent_type

        self.get_logger().info(f"RECEIVED → {intent_type}")

        # Chercher le handler correspondant
        handler = self.handlers.get(intent_type)

        if not handler:
            self.get_logger().warn(
                f"⚠ No handler registered for: {intent_type}"
            )
            self._publish_action_failed(intent, "No handler found")
            return

        # Exécuter l'action
        try:
            success = handler.execute(intent)

            if success:
                self.get_logger().info(f"✓ DONE → {intent_type}")
                self._publish_action_done(intent)
            else:
                self.get_logger().warn(f"✗ FAILED → {intent_type}")
                self._publish_action_failed(intent, "Handler returned False")

        except Exception as e:
            self.get_logger().error(
                f"✗ EXCEPTION in {intent_type}: {e}"
            )
            self._publish_action_failed(intent, str(e))

    # =============================
    # PUBLICATION D'ÉVÉNEMENTS
    # =============================
    def _publish_action_done(self, intent: BehaviorIntent):
        """Publie un événement ACTION_DONE."""
        msg = SocialEvent()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.stamp = msg.header.stamp
        msg.event_type = "ACTION_DONE"
        msg.source = "action_executor"
        msg.person_id = intent.target_person_id
        msg.person_name = intent.target_person_name
        msg.confidence = 1.0
        msg.payload_json = json.dumps({
            "intent_type": intent.intent_type,
            "reason": intent.reason
        })
        self.pub_event.publish(msg)

    def _publish_action_failed(self, intent: BehaviorIntent, error: str):
        """Publie un événement ACTION_FAILED."""
        msg = SocialEvent()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.stamp = msg.header.stamp
        msg.event_type = "ACTION_FAILED"
        msg.source = "action_executor"
        msg.person_id = intent.target_person_id
        msg.person_name = intent.target_person_name
        msg.confidence = 0.0
        msg.payload_json = json.dumps({
            "intent_type": intent.intent_type,
            "reason": intent.reason,
            "error": error
        })
        self.pub_event.publish(msg)


# =============================
# MAIN
# =============================
def main(args=None):
    rclpy.init(args=args)
    node = SocialActionExecutor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
