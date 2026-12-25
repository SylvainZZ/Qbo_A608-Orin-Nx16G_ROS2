"""Point d'entrée technique Qbo : manager seul, sans profil automatique.

Le SBE, les contrôleurs matériels et l'interface web sont lancés séparément.
Ne pas lancer ce fichier si le manager est déjà actif.
"""

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='qbo_bringup',
            executable='qbo_bringup_manager',
            name='qbo_bringup_manager',
            output='screen',
            emulate_tty=True,
            # Five profiles x (12 + 3 + 2) s plus margin for cleanup.
            sigterm_timeout='100.0',
            sigkill_timeout='10.0',
        ),
    ])
