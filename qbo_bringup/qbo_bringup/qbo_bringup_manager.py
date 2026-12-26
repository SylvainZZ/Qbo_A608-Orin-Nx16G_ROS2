#!/usr/bin/env python3
"""
QBO Bringup Manager — Orchestrateur de profils de nœuds

Mimique le comportement des Lifecycle Nodes avec une gestion centralisée
des launch files modulaires. Expose un service ROS 2 pour :
  - Démarrer/arrêter des profils modulaires (MINIMAL, VISION, audio)
  - Interroger l'état des nœuds actifs
  - Gérer le cycle de vie des processus launch
  - Publier l'état du système sur /diagnostics (toutes les 2s)

Architecture :
  Service: /qbo_bringup/manage_profile
  Request: { profile_name, action: START|STOP|RESTART|STATUS }
  Response: { success, message, active_nodes[], profile_state }

  Topic: /diagnostics (diagnostic_msgs/DiagnosticArray)
  - Status global du manager (OK/WARN/ERROR)
  - Status de chaque profil actif (état, PID, dépendances)

Usage:
    ros2 run qbo_bringup qbo_bringup_manager

    # Exemple d'appel service :
    ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile \
        "{profile_name: 'VISION', action: 'START'}"
    # Écouter les diagnostics :
    ros2 topic echo /diagnostics
"""

import os
import sys
from typing import Dict

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from .manager_lock import ManagerLockError, manager_lock
from .profile_process import (
    ProfileProcess, STATE_STOPPED, STATE_STARTING, STATE_RUNNING,
    STATE_STOPPING, STATE_ERROR,
)
from ament_index_python.packages import get_package_share_directory

# Import service
from qbo_msgs.srv import ManageProfile

# Import diagnostics
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue


# =============================================================================
# CONFIGURATION DES PROFILS
# =============================================================================
# Chaque profil référence un launch file dans qbo_bringup/launch/
# Chaque launch est propre à son profil : aucun profil ne lance MINIMAL en plus.

PROFILE_LAUNCH_FILES = {
    "MINIMAL": "profile_minimal.launch.py",
    "VISION": "profile_vision.launch.py",
    "NAVIGATION": "profile_navigation.launch.py",
    "VOICE_OUTPUT": "voice_output.launch.py",
    "VOICE_INPUT": "voice_input.launch.py",
    "CONVERSATION_ENGINE": "conversation_engine.launch.py",
}

# Dépendances techniques : prérequis démarrés séparément par le manager.
PROFILE_DEPENDENCIES = {
    "MINIMAL": [],
    "VISION": ["MINIMAL"],
    "NAVIGATION": ["MINIMAL"],
    "VOICE_OUTPUT": ["MINIMAL"],
    "VOICE_INPUT": ["MINIMAL"],
    "CONVERSATION_ENGINE": ["MINIMAL"],
}

# NAVIGATION reste connue pour STATUS, mais START/RESTART sont refusés.
DISABLED_PROFILES = {
    "NAVIGATION": "pending navigation hardware qualification",
}
AVAILABLE_PROFILES = tuple(
    name for name in PROFILE_LAUNCH_FILES if name not in DISABLED_PROFILES
)

def missing_dependencies(profile, profiles):
    """Return prerequisites not tracked in the RUNNING state."""
    return [
        dep for dep in PROFILE_DEPENDENCIES.get(profile, [])
        if dep not in profiles or profiles[dep].get_state() != STATE_RUNNING
    ]


def tracked_dependents(profile, profiles):
    """Return tracked direct or indirect dependents, including ERROR.

    A retained entry cannot be assumed clean, even if its launch has died.
    """
    required = {profile}
    while True:
        expanded = required | {
            name for name, deps in PROFILE_DEPENDENCIES.items()
            if required.intersection(deps)
        }
        if expanded == required:
            break
        required = expanded
    return [name for name in profiles if name != profile and name in required]


def launch_path_for(profile, launch_dir):
    """Resolve the installed launch file or return None."""
    if not launch_dir:
        return None
    path = os.path.join(launch_dir, PROFILE_LAUNCH_FILES[profile])
    return path if os.path.isfile(path) else None


# =============================================================================
# BRINGUP MANAGER NODE
# =============================================================================

class QboBringupManager(Node):
    """
    Gestionnaire centralisé des profils de nœuds QBO.

    Expose un service ROS 2 pour contrôler les profils de manière similaire
    aux Lifecycle Nodes, sans nécessiter que chaque nœud implémente l'interface
    Lifecycle.
    """

    def __init__(self):
        super().__init__('qbo_bringup_manager')

        # ===== Stockage des profils actifs =====
        self.active_profiles: Dict[str, ProfileProcess] = {}

        # ===== Résolution des chemins des launch files =====
        try:
            self.bringup_pkg_path = get_package_share_directory('qbo_bringup')
            self.launch_dir = os.path.join(self.bringup_pkg_path, 'launch')
        except Exception as e:
            self.get_logger().error(f"Failed to find qbo_bringup package: {e}")
            self.launch_dir = None

        # ===== Service ROS 2 =====
        self.srv = self.create_service(
            ManageProfile,
            '/qbo_bringup/manage_profile',
            self._handle_manage_profile
        )

        # ===== Publisher Diagnostics =====
        self.diagnostics_pub = self.create_publisher(
            DiagnosticArray,
            '/diagnostics',
            10
        )

        # ===== Timer pour publier l'état régulièrement =====
        self.diagnostics_timer = self.create_timer(
            2.0,  # Publier toutes les 2 secondes
            self._publish_diagnostics
        )

        self.get_logger().info("=" * 70)
        self.get_logger().info("QBO Bringup Manager started")
        self.get_logger().info(f"  Service: /qbo_bringup/manage_profile")
        self.get_logger().info(f"  Diagnostics: /diagnostics (published every 2s)")
        self.get_logger().info(f"  Launch directory: {self.launch_dir}")
        self.get_logger().info(f"  Available profiles: {list(AVAILABLE_PROFILES)}")
        self.get_logger().info(f"  Disabled profiles: {list(DISABLED_PROFILES)}")
        self.get_logger().info("  Profile dependencies:")
        for profile, deps in PROFILE_DEPENDENCIES.items():
            if deps:
                self.get_logger().info(f"    {profile} requires: {deps}")
        self.get_logger().info("=" * 70)

    # =========================================================================
    # SERVICE CALLBACK
    # =========================================================================

    def _handle_manage_profile(self, request, response):
        """
        Callback du service ManageProfile.

        Args:
            request.profile_name: Nom du profil (MINIMAL, VISION, etc.)
            request.action: START | STOP | RESTART | STATUS
            request.target_nodes: (optionnel) Liste de nœuds spécifiques

        Returns:
            response avec success, message, active_nodes[], profile_state
        """
        profile = request.profile_name.upper()
        action = request.action.upper()

        self.get_logger().info(f"Service request: {action} profile={profile}")

        # ===== Validation du profil =====
        if profile not in PROFILE_LAUNCH_FILES:
            response.success = False
            response.message = f"Unknown profile: {profile}. Available: {list(AVAILABLE_PROFILES)}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR
            self.get_logger().warn(response.message)
            return response

        # Refuser une demande de démarrage avant tout Popen ou arrêt.
        if profile in DISABLED_PROFILES and action in ("START", "RESTART"):
            response.success = False
            response.message = f"Profile {profile} disabled: {DISABLED_PROFILES[profile]}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_STOPPED
            self.get_logger().warn(response.message)
            return response

        # ===== ACTION: STATUS =====
        if action == "STATUS":
            return self._handle_status(profile, response)

        # ===== ACTION: START =====
        elif action == "START":
            return self._handle_start(profile, response)

        # ===== ACTION: STOP =====
        elif action == "STOP":
            return self._handle_stop(profile, response)

        # ===== ACTION: RESTART =====
        elif action == "RESTART":
            return self._handle_restart(profile, response)

        # ===== ACTION inconnue =====
        else:
            response.success = False
            response.message = f"Unknown action: {action}. Use START|STOP|RESTART|STATUS"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR
            return response

    # =========================================================================
    # ACTIONS HANDLERS
    # =========================================================================

    def _handle_status(self, profile: str, response):
        """Retourne l'état d'un profil (en tenant compte des dépendances)."""
        # Vérifier si le profil tourne directement
        if profile in self.active_profiles:
            proc = self.active_profiles[profile]
            response.success = True
            response.message = f"Profile {profile} state: {self._state_name(proc.get_state())}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = proc.get_state()
            return response

        # Une dépendance n'est jamais une instance du profil.
        if profile in DISABLED_PROFILES:
            response.success = True
            response.message = f"Profile {profile} is STOPPED (disabled: {DISABLED_PROFILES[profile]})"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_STOPPED
            return response

        # Le profil ne tourne pas
        response.success = True
        response.message = f"Profile {profile} is not running (STOPPED)"
        response.active_nodes = list(self.active_profiles.keys())
        response.profile_state = STATE_STOPPED
        return response

    def _handle_start(self, profile: str, response):
        """Démarre un profil (vérifie que les dépendances sont actives)."""
        # Vérifier si déjà actif directement
        if profile in self.active_profiles:
            proc = self.active_profiles[profile]
            if proc.get_state() == STATE_RUNNING:
                response.success = False
                response.message = f"Profile {profile} is already running"
                response.active_nodes = list(self.active_profiles.keys())
                response.profile_state = STATE_RUNNING
                return response

        missing_deps = missing_dependencies(profile, self.active_profiles)

        if missing_deps:
            response.success = False
            response.message = f"Cannot start {profile}: missing required dependencies: {missing_deps}. Start them first."
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR
            self.get_logger().error(response.message)
            return response

        launch_path = launch_path_for(profile, self.launch_dir)
        if launch_path is None:
            response.success = False
            response.message = f"Launch file not found: {PROFILE_LAUNCH_FILES[profile]}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR
            self.get_logger().error(response.message)
            return response

        # Refuse recovery of a prerequisite while dependents are still tracked.
        if self._refuse_if_dependents(profile, "START", response):
            return response

        # Ne jamais remplacer une instance en erreur avant son nettoyage.
        if profile in self.active_profiles:
            if not self.active_profiles[profile].stop():
                response.success = False
                response.message = f"Cannot start {profile}: previous process cleanup failed"
                response.active_nodes = list(self.active_profiles.keys())
                response.profile_state = STATE_ERROR
                return response

        proc = ProfileProcess(profile, launch_path, self.get_logger())
        self.active_profiles[profile] = proc
        success = proc.start()

        if success:
            response.success = True
            response.message = f"Profile {profile} launch running (hardware readiness not checked)"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_RUNNING
        else:
            response.success = False
            response.message = f"Failed to start profile {profile}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR

        return response

    def _handle_stop(self, profile: str, response):
        """Arrête un profil, sans arrêter implicitement ses dépendants."""
        if self._refuse_if_dependents(profile, "STOP", response):
            return response
        if profile not in self.active_profiles:
            response.success = False
            response.message = f"Profile {profile} is not running"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_STOPPED
            return response

        proc = self.active_profiles[profile]
        success = proc.stop()

        if success:
            del self.active_profiles[profile]
            response.success = True
            response.message = f"Profile {profile} stopped successfully"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_STOPPED
        else:
            response.success = False
            response.message = f"Failed to stop profile {profile}"
            response.active_nodes = list(self.active_profiles.keys())
            response.profile_state = STATE_ERROR

        return response

    def _handle_restart(self, profile: str, response):
        """Vérifie les préconditions avant tout arrêt."""
        if self._refuse_if_dependents(profile, "RESTART", response):
            return response

        missing = missing_dependencies(profile, self.active_profiles)
        if missing:
            return self._refuse_operation(
                profile, response,
                f"Cannot restart {profile}: missing required dependencies: {missing}. Start them first."
            )

        if launch_path_for(profile, self.launch_dir) is None:
            return self._refuse_operation(
                profile, response,
                f"Cannot restart {profile}: launch file not found: {PROFILE_LAUNCH_FILES[profile]}"
            )

        if profile in self.active_profiles:
            stop_resp = self._handle_stop(profile, response)
            if not stop_resp.success:
                return stop_resp
        # Recheck dependencies and file in START in case they changed during STOP.
        return self._handle_start(profile, response)

    # =========================================================================
    # HELPERS
    # =========================================================================

    def _refuse_operation(self, profile, response, message):
        """Refuse an operation without changing the tracked profile state."""
        proc = self.active_profiles.get(profile)
        response.success = False
        response.message = message
        response.active_nodes = list(self.active_profiles.keys())
        response.profile_state = proc.get_state() if proc is not None else STATE_STOPPED
        self.get_logger().warn(message)
        return response

    def _refuse_if_dependents(self, profile, action, response):
        dependents = tracked_dependents(profile, self.active_profiles)
        if not dependents:
            return False
        self._refuse_operation(
            profile, response,
            f"Cannot {action.lower()} {profile}: tracked dependent profiles: {dependents}. "
            "Stop them first."
        )
        return True

    def _state_name(self, state: int) -> str:
        """Convertit un code d'état en nom lisible."""
        states = {
            STATE_STOPPED: "STOPPED",
            STATE_STARTING: "STARTING",
            STATE_RUNNING: "RUNNING",
            STATE_STOPPING: "STOPPING",
            STATE_ERROR: "ERROR",
        }
        return states.get(state, "UNKNOWN")

    def _publish_diagnostics(self):
        """
        Publie l'état du manager et de tous les profils actifs sur /diagnostics.
        Appelé périodiquement par le timer.
        """
        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        # ===== Diagnostic global du manager =====
        manager_status = DiagnosticStatus()
        manager_status.name = "qbo_bringup/manager"
        manager_status.hardware_id = "qbo_bringup_manager"

        # Vérifier si tous les profils actifs sont en état RUNNING
        all_running = True
        error_count = 0
        for proc in self.active_profiles.values():
            state = proc.get_state()
            if state == STATE_ERROR:
                error_count += 1
                all_running = False
            elif state != STATE_RUNNING:
                all_running = False

        if error_count > 0:
            manager_status.level = DiagnosticStatus.ERROR
            manager_status.message = f"{error_count} profile(s) in ERROR state"
        elif not all_running and len(self.active_profiles) > 0:
            manager_status.level = DiagnosticStatus.WARN
            manager_status.message = "Some profiles are transitioning"
        elif len(self.active_profiles) == 0:
            manager_status.level = DiagnosticStatus.OK
            manager_status.message = "No active profiles (IDLE)"
        else:
            manager_status.level = DiagnosticStatus.OK
            manager_status.message = f"{len(self.active_profiles)} profile(s) running normally"

        # Ajouter des infos détaillées
        manager_status.values.append(KeyValue(key="active_profiles_count", value=str(len(self.active_profiles))))
        manager_status.values.append(KeyValue(key="active_profiles", value=", ".join(self.active_profiles.keys()) if self.active_profiles else "none"))
        manager_status.values.append(KeyValue(key="available_profiles", value=", ".join(AVAILABLE_PROFILES)))
        manager_status.values.append(KeyValue(key="disabled_profiles", value=", ".join(DISABLED_PROFILES)))

        msg.status.append(manager_status)

        # ===== Diagnostic pour chaque profil actif =====
        for profile_name, proc in self.active_profiles.items():
            profile_status = DiagnosticStatus()
            profile_status.name = f"qbo_bringup/profile/{profile_name}"
            profile_status.hardware_id = profile_name.lower()

            state = proc.get_state()
            state_name = self._state_name(state)

            # Définir le niveau de diagnostic selon l'état
            if state == STATE_RUNNING:
                profile_status.level = DiagnosticStatus.OK
                profile_status.message = f"Profile {profile_name} running"
            elif state == STATE_ERROR:
                profile_status.level = DiagnosticStatus.ERROR
                profile_status.message = f"Profile {profile_name} in ERROR state"
            elif state in [STATE_STARTING, STATE_STOPPING]:
                profile_status.level = DiagnosticStatus.WARN
                profile_status.message = f"Profile {profile_name} {state_name.lower()}"
            else:
                profile_status.level = DiagnosticStatus.STALE
                profile_status.message = f"Profile {profile_name} state: {state_name}"

            # Ajouter des infos détaillées
            profile_status.values.append(KeyValue(key="state", value=state_name))
            profile_status.values.append(KeyValue(key="launch_file", value=proc.launch_file_path))

            if proc.process:
                profile_status.values.append(KeyValue(key="pid", value=str(proc.process.pid)))
                poll_result = proc.process.poll()
                profile_status.values.append(KeyValue(key="alive", value="true" if poll_result is None else "false"))

            # Ajouter les dépendances
            deps = PROFILE_DEPENDENCIES.get(profile_name, [])
            if deps:
                profile_status.values.append(KeyValue(key="dependencies", value=", ".join(deps)))

            msg.status.append(profile_status)

        # Publier le message
        self.diagnostics_pub.publish(msg)

    def shutdown_all_profiles(self):
        """Arrête proprement tous les profils actifs (appelé au shutdown du node)."""
        print("[INFO] Shutting down all active profiles...")
        failed = []
        # All current dependent profiles require MINIMAL. Stop it last.
        profiles = list(reversed(self.active_profiles))
        if "MINIMAL" in profiles:
            profiles.remove("MINIMAL")
            profiles.append("MINIMAL")
        for profile in profiles:
            print(f"[INFO]   Stopping {profile}...")
            if self.active_profiles[profile].stop():
                del self.active_profiles[profile]
            else:
                failed.append(profile)
        if failed:
            print(f"[ERROR] Profile cleanup incomplete: {failed}", flush=True)
        else:
            print("[INFO] All profiles stopped")
        return not failed


# =============================================================================
# MAIN
# =============================================================================

def _run_manager(args=None):
    rclpy.init(args=args)
    node = QboBringupManager()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("[INFO] Shutdown requested, stopping profiles...")
    finally:
        try:
            clean = node.shutdown_all_profiles()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        if not clean:
            raise SystemExit(1)


def main(args=None):
    # Acquire before rclpy.init / Node creation; release after all cleanup.
    try:
        with manager_lock():
            _run_manager(args)
    except ManagerLockError as exc:
        print(f"[ERROR] {exc}", file=sys.stderr, flush=True)
        raise SystemExit(1) from None


if __name__ == '__main__':
    main()
