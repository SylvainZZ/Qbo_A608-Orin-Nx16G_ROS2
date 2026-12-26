"""Launch only the passive dashboard; no robot profiles or SBE."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_params = PathJoinSubstitution([
        FindPackageShare('qbo_interface'), 'config', 'interface.yaml'
    ])
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(
            package='qbo_interface',
            executable='qbo_interface_web',
            name='qbo_interface_web',
            output='screen',
            parameters=[LaunchConfiguration('params_file')],
        ),
    ])
