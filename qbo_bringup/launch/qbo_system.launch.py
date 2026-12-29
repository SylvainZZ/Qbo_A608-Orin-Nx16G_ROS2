"""Compatibility entry point for the safe installed energy SBE.

Bringup Manager and its startup/profile launches are unchanged.
Legacy automatic social/profile/motor actions are not started here.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_dashboard", default_value="false",
                              description="Deprecated; no legacy dashboard is launched"),
        DeclareLaunchArgument("auto_start_profile", default_value="MINIMAL",
                              description="Deprecated; profiles remain controlled by Bringup Manager"),
        LogInfo(msg="Qbo SBE: safe energy launch; legacy dashboard and auto-profile arguments ignored"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("qbo_social"), "launch", "social.launch.py",
        ]))),
    ])
