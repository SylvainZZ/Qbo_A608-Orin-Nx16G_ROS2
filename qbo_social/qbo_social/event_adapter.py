#!/usr/bin/env python3

import json

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from qbo_msgs.msg import SocialEvent
from qbo_social.adapters.diagnostics_adapter import DiagnosticsAdapter


class SocialEventAdapter(Node):

    def __init__(self, *, parameter_overrides=None):
        super().__init__('qbo_social_event_adapter', parameter_overrides=parameter_overrides)
        self.declare_parameter('energy_observation_only', False)
        if self.get_parameter('energy_observation_only').value:
            self.pub_event = self.create_publisher(SocialEvent, '/qbo_social/events', 10)
            self.diagnostics_adapter = DiagnosticsAdapter(self, energy_only=True)
            self.declare_parameter('energy_dialogue_enabled', False)
            if self.get_parameter('energy_dialogue_enabled').value:
                from qbo_social.dialogue_ros import DialogueInput
                self.dialogue = DialogueInput(self)
                self.get_logger().info('Qualified energy observations and restricted dialogue input')
            else:
                self.get_logger().info('Energy observation only: no social adapters or inspector')
            return

        # Legacy path stays unchanged pending separate functional qualification.
        from qbo_social.adapters.diagnostics_inspector import DiagnosticsInspector
        from qbo_social.adapters.face_adapter import FaceAdapter
        from qbo_social.adapters.listen_adapter import ListenAdapter

        # ===== Params =====
        # --- Face tracking ---
        # Temps avant considérer un visage comme stable (augmenté pour comportement intelligent)
        self.declare_parameter("face_stable_time", 3.0)
        # Temps avant considérer un visage comme perdu
        self.declare_parameter("face_lost_timeout", 2.0)
        # Confidence minimum pour reconnaissance
        self.declare_parameter("min_confidence", 0.6)

        # --- Diagnostics ---
        # Clés critiques à extraire depuis /diagnostics
        self.declare_parameter("diagnostics_critical_keys", ["External Power", "Power PC"])
        # Nœuds à surveiller
        self.declare_parameter("diagnostics_monitored_nodes", [
            "qbo_dynamixel", "orin-nx-16g", "System",
            "Qboard_3", "Qboard_1", "Qboard_4", "Qboard_5",
            "LCD", "qbo_bringup_manager"
        ])
        # Délai de stabilité avant publication d'un diagnostic
        self.declare_parameter("diagnostics_stability_delay", 3.0)
        # Timeout avant considérer un nœud comme manquant
        self.declare_parameter("diagnostics_node_timeout", 10.0)
        # Fréquence de vérification du watchdog
        self.declare_parameter("diagnostics_check_frequency", 2.0)

        # --- Listen (STT) ---
        # Confidence minimale pour émettre un événement SPEECH_RECOGNIZED
        self.declare_parameter("listen_min_confidence", 0.5)

        # ===== ROS Publishers =====
        self.pub_event = self.create_publisher(
            SocialEvent,
            '/qbo_social/events',
            10
        )

        self.get_logger().info("Publisher created: /qbo_social/events")

        # ===== Adapters =====
        self.get_logger().info("Initializing adapters...")

        # DiagnosticsAdapter avec paramètres ROS
        critical_keys = self.get_parameter("diagnostics_critical_keys").value
        monitored_nodes = self.get_parameter("diagnostics_monitored_nodes").value
        self.diagnostics_adapter = DiagnosticsAdapter(
            self,
            critical_keys=critical_keys,
            monitored_nodes=monitored_nodes
        )
        self.get_logger().info(
            f"  ✓ DiagnosticsAdapter initialized ({len(critical_keys)} clés critiques, "
            f"{len(monitored_nodes)} nœuds surveillés)"
        )

        # DiagnosticsInspector avec paramètres de monitoring
        node_timeout = self.get_parameter("diagnostics_node_timeout").value
        check_frequency = self.get_parameter("diagnostics_check_frequency").value
        self.diagnostics_inspector = DiagnosticsInspector(
            self,
            timeout_s=node_timeout,
            check_hz=check_frequency
        )
        self.get_logger().info(
            f"  ✓ DiagnosticsInspector initialized (timeout={node_timeout}s, freq={check_frequency}Hz)"
        )

        self.face_adapter = FaceAdapter(self)
        self.get_logger().info("  ✓ FaceAdapter initialized")

        # ListenAdapter avec paramètre de confiance
        listen_min_confidence = self.get_parameter("listen_min_confidence").value
        self.listen_adapter = ListenAdapter(
            self,
            min_confidence=listen_min_confidence
        )

        self.get_logger().info("SocialEventAdapter started (with FaceAdapter, DiagnosticsAdapter and ListenAdapter)")

    # =========================
    # EVENT PUBLISHER HELPER
    # =========================
    def _create_event_msg(self, event_type, source, active=True, payload=None):
        """Create a SocialEvent message with specified parameters."""
        msg = SocialEvent()
        now = self.get_clock().now().to_msg()

        # Header complet
        msg.header.stamp = now
        msg.header.frame_id = 'qbo_social'

        # Timestamp
        msg.stamp = now

        # Données de base
        msg.event_type = event_type
        msg.source = source
        msg.person_id = ""
        msg.person_name = ""
        msg.confidence = 0.0
        msg.payload_json = json.dumps(payload) if payload else "{}"

        return msg


def main(args=None):
    rclpy.init(args=args)
    node = SocialEventAdapter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()