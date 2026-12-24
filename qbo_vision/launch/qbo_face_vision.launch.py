
# Qbo Vision - Phase 4
# Lancement nominal V1.0.0

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    vision_dir = get_package_share_directory('qbo_vision')
    config_dir = os.path.join(vision_dir, 'config')

    enable_follower = LaunchConfiguration('enable_follower')
    debug_image = LaunchConfiguration('debug_image')

    return LaunchDescription([

        # ===== ARGUMENTS =====

        DeclareLaunchArgument(
            'enable_follower',
            default_value='false',
            description='Start the Face Follower node'
        ),

        DeclareLaunchArgument(
            'debug_image',
            default_value='false',
            description='Publish Face Tracker debug image'
        ),

        # ===== USB CAMERA =====

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    vision_dir,
                    'launch',
                    'camera_with_calibration.launch.py'
                )
            )
        ),

        # ===== FACE TRACKER =====

        TimerAction(
            period=2.0,
            actions=[
                Node(
                    package='qbo_vision',
                    executable='face_tracker_node',
                    name='qbo_face_tracker',
                    parameters=[
                        os.path.join(
                            config_dir, 'face_tracker.yaml'
                        ),
                        {
                            'start_enabled': True,
                            'publish_debug_image': ParameterValue(
                                debug_image, value_type=bool
                            ),
                        }
                    ],
                    output='screen'
                )
            ]
        ),

        # ===== FACE RECOGNITION =====

        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='qbo_vision',
                    executable='face_recognition_node',
                    name='qbo_face_recognition',
                    parameters=[
                        os.path.join(
                            config_dir, 'face_recognition.yaml'
                        ),
                        {
                            'input_audit_only': False,
                            'embedding_audit_only': False,
                        }
                    ],
                    output='screen'
                )
            ]
        ),

        # ===== FACE FOLLOWER =====

        TimerAction(
            period=4.0,
            actions=[
                Node(
                    condition=IfCondition(enable_follower),
                    package='qbo_vision',
                    executable='face_follower_node',
                    name='qbo_face_following',
                    parameters=[
                        os.path.join(
                            config_dir,
                            'face_follower_fluidity_candidate.yaml'
                        ),
                        {
                            'head_movement_enabled': False,
                            'base_rotation_enabled': False,
                            'search_enabled': False,
                        }
                    ],
                    output='screen'
                )
            ]
        ),

    ])
