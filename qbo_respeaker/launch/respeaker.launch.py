from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    return LaunchDescription([
        Node(package='qbo_respeaker', executable='respeaker_node',
             name='qbo_respeaker', output='screen',
             parameters=[PathJoinSubstitution([
                 FindPackageShare('qbo_respeaker'), 'config', 'respeaker.yaml'])])
    ])
