#!/usr/bin/env python3
"""Qbo interface: passive ROS 2 collector and independent web server.

Phase 3B: passive ROS collector plus authenticated technical profile control.
"""

import asyncio
from collections import deque
from copy import deepcopy
from datetime import datetime
import json
import math
from pathlib import Path
import signal
import threading

from ament_index_python.packages import get_package_share_directory
from aiohttp import web
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import ParameterDescriptor
from qbo_msgs.msg import WorldState, SocialEvent, BehaviorIntent, DecisionTrace
from qbo_msgs.srv import ManageProfile

from .diagnostics import DiagnosticCache
from .journal import LiveJournal
from .command_marker import CommandMarker
from .network import LanConfig, SESSION_SECONDS
from .maintenance import MaintenanceAuthorization, read_key_digest
from .profile_status import ProfileStatusBridge, SERVICE_NAME
from .sbe_interlock import sbe_interlock
from .web_server import DashboardWeb


class QboDashboardNode(Node):
    """Nœud ROS 2 qui collecte les données et produit des snapshots."""

    def __init__(self):
        super().__init__('qbo_interface_web')

        self.declare_parameter('port', 8080)
        self.declare_parameter(
            'diagnostic_stale_after_s', 10.0,
            descriptor=ParameterDescriptor(read_only=True),
        )
        self.diagnostics = DiagnosticCache(
            self.get_parameter('diagnostic_stale_after_s').value
        )
        self.snapshot_sink = None
        self.journal = LiveJournal()
        # No waiting for a service at startup and no automatic STATUS calls.
        status_client = self.create_client(ManageProfile, SERVICE_NAME)
        self.profile_status = ProfileStatusBridge(status_client, ManageProfile.Request,
                                                   marker=CommandMarker(), guard=self._command_guard)

        # ── Données système ──────────────────────────────────────────────
        self.state = {
            # Système
            'mode': 'UNKNOWN',
            'profile': None,
            'missing_nodes': None,

            'world_received': False,
            'social_received': False,

            # WorldState
            'face_present': False,
            'face_stable': False,
            'person_name': '',
            'engagement': 0.0,
            'tracking_on': False,
            'conv_active': False,
            'ws_health': '',

            # Pipeline intent
            'raw_intent': '',
            'filtered_intent': '',
            'intent_reason': '',

            # Compteurs
            'event_count': 0,
            'intent_count': 0,
            'blocked_count': 0,

            # Log circulaire (14 dernières entrées)
            'log': deque(maxlen=14),
        }

        # ── Position 3D du visage (dernière connue) ──────────────────────
        self.face_position = {
            'x': 0.0,
            'y': 0.0,
            'z': 0.0,
            'distance': 0.0,
            'timestamp': None,
        }

        # ── Tracking de session (reconstitué depuis événements) ──────────
        self.session = {
            'active': False,           # Session en cours ?
            'person_name': '',         # Nom de la personne
            'started_at': None,        # Timestamp début (float)
            'last_recognition': None,  # Dernière fois vue (float)
            'face_lost_at': None,      # Quand le visage a été perdu
            'status': 'idle',          # idle | greeted | lost | timeout
        }

        # ── Subscriptions ROS2 ────────────────────────────────────────────
        self.create_subscription(WorldState, '/qbo_social/world_state', self._on_world, 10)
        self.create_subscription(SocialEvent, '/qbo_social/events', self._on_event, 10)
        self.create_subscription(BehaviorIntent, '/qbo_social/intent', self._on_intent, 10)
        self.create_subscription(BehaviorIntent, '/qbo_social/intent_raw', self._on_raw, 10)
        self.create_subscription(DecisionTrace, '/qbo_social/decision_trace', self._on_trace, 10)
        self.create_subscription(DiagnosticArray, '/diagnostics', self._on_diag, 10)
        self.create_subscription(SocialEvent, '/qbo_social/energy_decision', self.journal.decision, 10)

        self.create_timer(1.0, self._publish_snapshot)

    def _command_guard(self, profile):
        # ROS graph evidence is an interlock, not exclusive ownership of DDS.
        try:
            view = self.diagnostics.snapshot()['bringup']
            if view['state'] not in ('IDLE', 'ACTIVE', 'ERROR'):
                return 'Manager absent, en transition ou diagnostic non exploitable.'
            if profile is not None and not any(
                    row['name'] == profile and row['state'] not in ('DISABLED', 'UNKNOWN')
                    for row in view['profiles']):
                return 'Profil non annoncé ou état indéterminé.'
            nodes = self.get_node_names_and_namespaces()
            if sum(name == 'qbo_bringup_manager' for name, _ in nodes) != 1:
                return 'Un unique Bringup Manager doit être découvert.'
            return sbe_interlock(nodes, self.get_publishers_info_by_topic,
                                 self.get_publisher_names_and_types_by_node,
                                 self.get_subscriber_names_and_types_by_node,
                                 self.get_client_names_and_types_by_node)
        except Exception:
            return 'Graphe ROS ou diagnostics non vérifiables.'

    def _publish_snapshot(self):
        # A single ROS executor thread owns the mutable state. The asyncio
        # thread only receives copies, never the collector's live dictionaries.
        if self.snapshot_sink is not None:
            self.snapshot_sink(self._get_full_state())

    def _get_full_state(self) -> dict:
        """Retourne l'état complet en format JSON-friendly."""
        diagnostics = self.diagnostics.snapshot()
        self.journal.observe_diagnostics(diagnostics['diagnostics']['entries'])
        return deepcopy({
            'timestamp': datetime.now().isoformat(),
            'type': 'snapshot',
            'read_only': True,
            'world_received': self.state['world_received'],
            'social_received': self.state['social_received'],
            'mode': self.state['mode'],
            'profile': self.state['profile'],
            'missing_nodes': self.state['missing_nodes'],
            **diagnostics,
            'journal_live': self.journal.snapshot(),
            'manage_profile_service': self.profile_status.snapshot(),
            'profile_control': self.profile_status.control_snapshot(),
            'world': {
                'face_present': self.state['face_present'],
                'face_stable': self.state['face_stable'],
                'person_name': self.state['person_name'],
                'engagement': self.state['engagement'],
                'tracking_on': self.state['tracking_on'],
                'conv_active': self.state['conv_active'],
                'health': self.state['ws_health'],
            },
            'intent': {
                'raw': self.state['raw_intent'],
                'filtered': self.state['filtered_intent'],
                'reason': self.state['intent_reason'],
            },
            'counters': {
                'events': self.state['event_count'],
                'intents': self.state['intent_count'],
                'blocked': self.state['blocked_count'],
            },
            'session': {
                'active': self.session['active'],
                'person_name': self.session['person_name'],
                'started_at': self.session['started_at'],
                'last_recognition': self.session['last_recognition'],
                'face_lost_at': self.session['face_lost_at'],
                'status': self.session['status'],
            },
            'face_position': {
                'x': self.face_position['x'],
                'y': self.face_position['y'],
                'z': self.face_position['z'],
                'distance': self.face_position['distance'],
                'timestamp': self.face_position['timestamp'],
            },
            'log': list(self.state['log']),
        })

    def _on_diag(self, msg: DiagnosticArray):
        self.diagnostics.ingest(msg.status)

    def _on_world(self, msg: WorldState):
        self.state['world_received'] = True
        self.state['social_received'] = True
        self.state['face_present'] = msg.face_present
        self.state['face_stable'] = msg.face_stable
        self.state['person_name'] = msg.focus_person_name or ''
        self.state['engagement'] = (
            msg.engagement_level if math.isfinite(msg.engagement_level) else None
        )
        self.state['tracking_on'] = msg.tracking_enabled
        self.state['conv_active'] = msg.conversation_active
        self.state['ws_health'] = msg.health_state or ''

    def _on_event(self, msg: SocialEvent):
        self.state['social_received'] = True
        self.state['event_count'] += 1
        ts = datetime.now().strftime('%H:%M:%S')

        try:
            pl = json.loads(msg.payload_json) if msg.payload_json else {}
            if not isinstance(pl, dict):
                pl = {}
        except Exception:
            pl = {}

        et = msg.event_type
        log_entry = {'time': ts, 'type': 'event', 'event_type': et, 'data': {}}

        if et == 'SYSTEM_MODE_CHANGED':
            new_mode = pl.get('mode', '?')
            rs = pl.get('robot_state', {})
            missing = rs.get('missing_required_nodes') if isinstance(rs, dict) else None
            self.state['missing_nodes'] = missing if isinstance(missing, list) else None
            old = self.state['mode']
            self.state['mode'] = new_mode
            log_entry['data'] = {'old_mode': old, 'new_mode': new_mode}

        elif et == 'NODE_MISSING':
            hw = pl.get('hardware', '?')
            ela = pl.get('elapsed_s', 0.0)
            log_entry['data'] = {'hardware': hw, 'elapsed_s': ela}

        elif et == 'NODE_RECOVERED':
            hw = pl.get('hardware', '?')
            log_entry['data'] = {'hardware': hw}

        elif et == 'START_PROFILE':
            log_entry['data'] = {'profile': pl.get('profile'), 'missing': pl.get('missing_nodes', [])}

        elif et == 'FACE_APPEARED':
            # Mise à jour position 3D
            self.face_position['x'] = pl.get('face_x', 0.0)
            self.face_position['y'] = pl.get('face_y', 0.0)
            self.face_position['z'] = pl.get('face_z', 0.0)
            self.face_position['distance'] = pl.get('distance', 0.0)
            self.face_position['timestamp'] = datetime.now().timestamp()

            log_entry['data'] = {
                'person_name': pl.get('person_name', '?'),
                'person_id': pl.get('person_id', ''),
            }

        elif et == 'PERSON_RECOGNIZED':
            # Mise à jour session : dernière reconnaissance
            # Les données sont dans les champs du message, pas dans le payload
            person = msg.person_name or ''
            if person and self.session['active'] and self.session['person_name'] == person:
                self.session['last_recognition'] = datetime.now().timestamp()
                if self.session['status'] == 'lost':
                    self.session['status'] = 'greeted'  # Retour après perte courte

            # Données pour le log depuis les champs du message SocialEvent
            log_entry['data'] = {
                'person_name': msg.person_name or '?',
                'person_id': msg.person_id or '',
                'confidence': f"{msg.confidence:.2f}",
                'known': pl.get('known', False),
            }

        elif et == 'FACE_STABLE':
            # Mise à jour position 3D
            self.face_position['x'] = pl.get('face_x', 0.0)
            self.face_position['y'] = pl.get('face_y', 0.0)
            self.face_position['z'] = pl.get('face_z', 0.0)
            self.face_position['distance'] = pl.get('distance', 0.0)
            self.face_position['timestamp'] = datetime.now().timestamp()

            log_entry['data'] = {
                'person_name': pl.get('person_name', '?'),
                'person_id': pl.get('person_id', ''),
                'distance': pl.get('distance'),
            }

        elif et == 'FACE_LOST':
            # Mise à jour session : visage perdu
            if self.session['active']:
                self.session['face_lost_at'] = datetime.now().timestamp()
                self.session['status'] = 'lost'

            # Invalider la position (plus de visage)
            self.face_position['timestamp'] = None

            elapsed = pl.get('elapsed_s', 0.0)
            log_entry['data'] = {
                'elapsed': elapsed,
                'person_name': pl.get('person_name', '?'),
            }

        log_entry['source'] = msg.source
        log_entry['person_name'] = msg.person_name

        self.state['log'].append(log_entry)

    def _on_intent(self, msg: BehaviorIntent):
        self.state['social_received'] = True
        self.state['intent_count'] += 1
        self.state['filtered_intent'] = msg.intent_type
        self.state['intent_reason'] = msg.reason or ''

        # Mise à jour session : début de session sur GREET_PERSON
        if msg.intent_type == 'GREET_PERSON' and msg.target_person_name:
            now = datetime.now().timestamp()
            self.session['active'] = True
            self.session['person_name'] = msg.target_person_name
            self.session['started_at'] = now
            self.session['last_recognition'] = now
            self.session['face_lost_at'] = None
            self.session['status'] = 'greeted'

        ts = datetime.now().strftime('%H:%M:%S')
        log_entry = {
            'time': ts,
            'type': 'intent',
            'intent_type': msg.intent_type,
            'reason': msg.reason,
            'person_name': msg.target_person_name,
        }
        self.state['log'].append(log_entry)

    def _on_raw(self, msg: BehaviorIntent):
        self.state['social_received'] = True
        self.state['raw_intent'] = msg.intent_type

    def _on_trace(self, msg: DecisionTrace):
        self.state['social_received'] = True
        if msg.suppressed_by_cooldown:
            self.state['blocked_count'] += 1

        # Mise à jour session : détection de timeout ou reset
        reason = msg.reason or ''
        if 'session_timeout_expired' in reason or 'long_loss' in reason:
            # Reset de session
            self.session['active'] = False
            self.session['person_name'] = ''
            self.session['started_at'] = None
            self.session['last_recognition'] = None
            self.session['face_lost_at'] = None
            self.session['status'] = 'idle'

        ts = datetime.now().strftime('%H:%M:%S')
        log_entry = {
            'time': ts,
            'type': 'trace',
            'trigger': msg.triggering_event,
            'chosen_intent': msg.chosen_intent or '—',
            'relevance': (msg.relevance_score if math.isfinite(msg.relevance_score) else None),
            'suppressed': msg.suppressed_by_cooldown,
            'reason': msg.reason or '',
        }
        self.state['log'].append(log_entry)


async def serve(node, executor, static_dir):
    """Run HTTP and ROS together; stop cleanly on SIGINT/SIGTERM."""
    loop = asyncio.get_running_loop()
    stop = asyncio.Event()
    stopping = threading.Event()
    failures = []
    port = node.get_parameter('port').value
    if isinstance(port, bool) or not isinstance(port, int) or not 1 <= port <= 65535:
        raise ValueError("port must be an integer from 1 to 65535")

    network = LanConfig.load()
    maintenance = (MaintenanceAuthorization(password_verifier=network.verify, lease_seconds=SESSION_SECONDS)
                   if network is not None else MaintenanceAuthorization(read_key_digest()))
    dashboard = DashboardWeb(static_dir, node._get_full_state(), node.profile_status, maintenance,
                             commands_enabled=True, network=network)
    node.snapshot_sink = lambda snapshot: loop.call_soon_threadsafe(
        dashboard.set_snapshot, snapshot
    )
    runner = web.AppRunner(dashboard.app, shutdown_timeout=5.0)
    thread = None
    signals = (signal.SIGINT, signal.SIGTERM)

    def spin_ros():
        try:
            while not stopping.is_set() and rclpy.ok():
                executor.spin_once(timeout_sec=0.1)
                if stopping.is_set() or not rclpy.ok():
                    break
                node.profile_status.tick()
        except Exception as exc:
            failures.append(exc)
        finally:
            loop.call_soon_threadsafe(stop.set)

    try:
        for sig in signals:
            loop.add_signal_handler(sig, stop.set)
        await runner.setup()
        host = network.host if network is not None else '127.0.0.1'
        site = web.TCPSite(runner, host, port, ssl_context=network.tls if network else None)
        await site.start()
        node.get_logger().info(
            f'Qbo interface: {"https" if network else "http"}://{host}:{port}'
            f' (maintenance: {"configured" if maintenance.configured else "unavailable"})'
        )
        thread = threading.Thread(target=spin_ros, name='qbo-interface-ros')
        thread.start()
        await stop.wait()
    finally:
        stopping.set()
        try:
            if thread is not None:
                # The collector and STATUS bridge do not wait for service responses.
                thread.join()
        finally:
            node.snapshot_sink = None
            node.profile_status.close()
            try:
                await runner.cleanup()
            finally:
                for sig in signals:
                    loop.remove_signal_handler(sig)
    if failures:
        raise RuntimeError('ROS executor stopped unexpectedly') from failures[0]


def main(args=None):
    """Entry point installed by ament_python."""
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    executor = None
    try:
        static_dir = Path(get_package_share_directory('qbo_interface')) / 'static'
        node = QboDashboardNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        asyncio.run(serve(node, executor, static_dir))
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
