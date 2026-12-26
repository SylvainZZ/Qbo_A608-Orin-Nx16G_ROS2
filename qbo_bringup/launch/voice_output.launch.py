#!/usr/bin/env python3
"""
QBO Voice Output — Text-to-Speech (TTS)

Lance le node de synthèse vocale PICO pour QBO.
Convertit le texte en parole pour les réponses du robot.

Node lancé :
  - qbo_tts_pico (PICO TTS engine)

Configuration :
  - qbo_tts_pico.yaml : paramètres TTS communs
  - qbo_tts_pico_head_v3.yaml : animation de la bouche QBoard2 V3
  - pronunciation_map.json : dictionnaire de prononciation
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    qbo_driver_dir = get_package_share_directory('qbo_driver')

    return LaunchDescription([

        # =====================================================================
        # QBO TTS PICO — Synthèse vocale
        # =====================================================================
        Node(
            package="qbo_driver",
            executable="qbo_tts_pico",
            name="qbo_tts_pico",
            output="screen",
            parameters=[
                PathJoinSubstitution([qbo_driver_dir, "config", "qbo_tts_pico.yaml"]),
                # Qbo est équipé d’une QBoard2 V3 : charger après le YAML commun.
                PathJoinSubstitution([qbo_driver_dir, "config", "qbo_tts_pico_head_v3.yaml"]),
                {
                    "pronunciation_file": PathJoinSubstitution([
                        qbo_driver_dir, "config", "others", "pronunciation_map.json"
                    ]),
                },
            ]
        ),

    ])
