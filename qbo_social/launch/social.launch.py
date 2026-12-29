"""Production entry point: energy SBE plus authorized profile bootstrap and restricted announcements.

Qbo Bringup Manager and interface remain independent. This launch does not
start any profile without a one-shot authorization from Bringup.
"""
from launch import LaunchDescription
from launch.actions import EmitEvent, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node


# Explicit safe path: no arbitrary legacy parameter file passed to nodes.
NODES = (
    ("event_adapter", "qbo_social_event_adapter", {"energy_observation_only": True, "energy_dialogue_enabled": True}),
    ("world_model", "qbo_social_world_model", {"energy_observation_only": True,
                                              "energy_history_enabled": True,
                                              "energy_history_session_kind": "daily"}),
    ("system_mode_manager", "qbo_system_mode_manager", {"energy_decision_only": True}),
    ("behavior_engine", "qbo_social_behavior_engine", {"energy_behavior_only": True, "energy_announcements_enabled": True, "energy_dialogue_enabled": True,
                                                      "dialogue_memory_enabled": True, "dialogue_memory_retention_days": 90}),
    ("action_executor", "qbo_social_action_executor", {"energy_bootstrap_only": True, "energy_announcements_enabled": True, "energy_dialogue_enabled": True}),
)


def generate_launch_description():
    nodes = [
        Node(package="qbo_social", executable=executable, name=name,
             output="screen", parameters=[parameters],
             sigterm_timeout="10.0", sigkill_timeout="5.0")
        for executable, name, parameters in NODES
    ]
    # A failed component must not leave the rest of the SBE running unnoticed.
    # The independent systemd service restarts the complete passive chain.
    handlers = [
        RegisterEventHandler(OnProcessExit(
            target_action=node,
            on_exit=[EmitEvent(event=Shutdown(reason="SBE energy component exited"))],
        ))
        for node in nodes
    ]
    # Manual entry point and systemd share a graph preflight. This is not a
    # distributed lock; do not start concurrent launch commands.
    preflight = ExecuteProcess(cmd=["ros2", "run", "qbo_social", "energy_runtime_check", "--preflight"],
                               output="screen")

    def after_preflight(event, context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason="Existing SBE or incompatible graph"))]
        return [*handlers, *nodes]

    return LaunchDescription([
        RegisterEventHandler(OnProcessExit(target_action=preflight, on_exit=after_preflight)),
        preflight,
    ])
