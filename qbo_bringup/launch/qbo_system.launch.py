#!/usr/bin/env python3
"""Démarrage explicite du SBE, séparé du socle technique.

Prérequis : qbo_startup.launch.py (ou manager lancé manuellement), une
seule instance du manager. Ce launch n'est pas un mode maintenance :
le SBE peut demander le démarrage de profils selon ses règles existantes.
Ne l'utiliser qu'après autorisation des capacités et conditions de sécurité.
L'argument auto_start_profile est conservé pour compatibilité ; il fournit
au SBE son profil initial demandé, et ne lance rien directement.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():

    # Arguments de lancement
    use_dashboard_arg = DeclareLaunchArgument(
        'use_dashboard',
        default_value='false',
        description='Lancer le dashboard debug_behavior_state'
    )

    auto_start_profile_arg = DeclareLaunchArgument(
        'auto_start_profile',
        default_value='MINIMAL',
        description='Profil initial demandé au SBE (ce launch ne démarre pas de profil directement)'
    )

    # Récupération des arguments
    use_dashboard = LaunchConfiguration('use_dashboard')
    auto_start_profile = LaunchConfiguration('auto_start_profile')

    return LaunchDescription([

        # =====================================================================
        # ARGUMENTS
        # =====================================================================
        use_dashboard_arg,
        auto_start_profile_arg,

        # =====================================================================
        # LOG STARTUP
        # =====================================================================
        LogInfo(msg="=" * 70),
        LogInfo(msg="QBO Social launch — requires an already running Bringup Manager"),
        LogInfo(msg="=" * 70),

        # =====================================================================
        # QBO SOCIAL — Architecture comportementale
        # =====================================================================

        # Event Adapter (entrée du système)
        Node(
            package='qbo_social',
            executable='event_adapter',
            name='qbo_social_event_adapter',
            output='screen',  # Affiche les logs sur la console
            emulate_tty=True, # Permet d'avoir des logs colorés et formatés
        ),

        # World Model (état du monde)
        Node(
            package='qbo_social',
            executable='world_model',
            name='qbo_social_world_model',
            output='screen',
            emulate_tty=True,
        ),

        # Time Event Publisher (événements temporels)
        Node(
            package='qbo_social',
            executable='time_event_publisher',
            name='qbo_time_event_publisher',
            output='screen',
            emulate_tty=True,
        ),

        # Network Event Publisher (événements réseau)
        Node(
            package='qbo_social',
            executable='network_event_publisher',
            name='qbo_network_event_publisher',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'known_networks': ['Lune_Ext'],  # Personnalisable
                'test_host': '8.8.8.8',
            }]
        ),

        # Behavior Engine (prise de décision)
        Node(
            package='qbo_social',
            executable='behavior_engine',
            name='qbo_social_behavior_engine',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'greet_cooldown': 10.0,
                'stable_head_stop_delay': 5.0,
                'search_timeout': 30.0,
                'diag_cooldown': 5.0,
            }]
        ),

        # Action Executor (exécution des actions)
        Node(
            package='qbo_social',
            executable='action_executor',
            name='qbo_social_action_executor',
            output='screen',
            emulate_tty=True,
        ),

        LogInfo(msg="QBO Social launch actions scheduled"),

        # =====================================================================
        # 3. SYSTEM MODE MANAGER — Surveillance système
        # =====================================================================
        Node(
            package='qbo_social',
            executable='system_mode_manager',
            name='qbo_system_mode_manager',
            output='screen',
            emulate_tty=True,
            parameters=[{
                'active_profile': auto_start_profile,
            }]
        ),

        LogInfo(msg="System Mode Manager launch action scheduled"),

        # =====================================================================
        # 4. DEBUG DASHBOARD (optionnel)
        # =====================================================================
        Node(
            package='qbo_social',
            executable='debug_behavior_state',
            name='qbo_debug_dashboard',
            output='screen',
            emulate_tty=True,
            condition=IfCondition(use_dashboard),
        ),

        LogInfo(
            msg="Debug dashboard launch action scheduled",
            condition=IfCondition(use_dashboard)
        ),

        # =====================================================================
        # FINAL LOG
        # =====================================================================
        LogInfo(msg="=" * 70),
        LogInfo(msg="QBO Social launch actions scheduled; readiness is not verified here"),
        LogInfo(msg="  Monitor: ros2 run qbo_social debug_behavior_state"),
        LogInfo(msg="  Manage profiles: ros2 service call /qbo_bringup/manage_profile"),
        LogInfo(msg="=" * 70),
    ])
