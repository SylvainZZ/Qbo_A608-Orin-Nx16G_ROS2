"""Launch HA bridge with operator-owned configuration outside the repository."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context):
    file_arg = LaunchConfiguration("params_file").perform(context)
    private_file = (
        Path(file_arg).expanduser() if file_arg else
        Path.home() / ".config" / "qbo_home_assistant" / "ha_bridge_params.yaml"
    )

    # Do not let empty legacy argument defaults overwrite YAML values.
    overrides = {}
    for name in ("ha_ws_url", "ha_token",
                 "reconnect_delay_s", "all_states_period_s"):
        value = LaunchConfiguration(name).perform(context)
        if value:
            overrides[name] = (
                float(value) if name in
                ("reconnect_delay_s", "all_states_period_s") else value
            )

    parameters = []
    if private_file.is_file():
        parameters.append(str(private_file))
    elif file_arg:
        raise RuntimeError("Specified Home Assistant params_file does not exist")
    elif not (overrides.get("ha_ws_url") and overrides.get("ha_token")):
        raise RuntimeError(
            "Configure ~/.config/qbo_home_assistant/ha_bridge_params.yaml "
            "or provide a private params_file before starting ha_bridge."
        )

    if overrides:
        parameters.append(overrides)

    return [
        Node(
            package="qbo_home_assistant",
            executable="ha_bridge",
            name="ha_bridge",
            output="screen",
            parameters=parameters,
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "params_file",
            default_value="",
            description="Private ROS parameters file (default: ~/.config/qbo_home_assistant/ha_bridge_params.yaml)",
        ),
        DeclareLaunchArgument(
            "ha_ws_url",
            default_value="",
            description="Legacy explicit WebSocket URL override; prefer private params_file",
        ),
        DeclareLaunchArgument(
            "ha_token",
            default_value="",
            description="Legacy explicit token override; prefer private params_file",
        ),
        DeclareLaunchArgument(
            "reconnect_delay_s",
            default_value="",
            description="Optional reconnection delay override (node default 5.0)",
        ),
        DeclareLaunchArgument(
            "all_states_period_s",
            default_value="",
            description="Optional full snapshot interval override (node default 0.0)",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
