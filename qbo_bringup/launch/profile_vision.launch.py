"""Profil VISION : réutilise le launch nominal, sans follower ni mouvement.

MINIMAL est un prérequis géré par le Bringup Manager, pas une inclusion.
"""

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('qbo_vision'),
                    'launch',
                    'qbo_face_vision.launch.py',
                ])
            ),
            launch_arguments={
                'enable_follower': 'false',
                'debug_image': 'false',
            }.items(),
        ),
    ])
