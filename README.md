# Qbo — A608 / Orin NX 16 Go / ROS 2

Projet de robot compagnon autonome, sur Seeed Studio A608, Jetson Orin NX
16 Go, Ubuntu 22.04, JetPack 6.1 et ROS 2 Humble.

## État de référence

Le socle qualifié au 27 décembre 2026 comprend le Bringup Manager, ses cinq
profils disponibles, et l'interface web HTTPS indépendante. Les deux unités
systemd démarrent automatiquement ; le manager démarre **IDLE**, sans
activation automatique des capacités matérielles. Le SBE est indépendant.
Navigation, suivi en mouvement et modes dégradés matériels ne sont pas
présentés comme qualifiés par ce socle.

Avant toute activation des actionneurs, respecter les procédures de
sécurité du package concerné. Ne jamais démarrer une deuxième instance
d'un contrôleur déjà supervisé par le manager.

## Documentation opérationnelle

| Domaine | Point d'entrée |
| --- | --- |
| Gestionnaire technique des profils | [qbo_bringup/README.md](qbo_bringup/README.md) |
| Services systemd et démarrage | [qbo_bringup/Systemd_setup.md](qbo_bringup/Systemd_setup.md) |
| Interface web indépendante et HTTPS | [qbo_interface/README.md](qbo_interface/README.md) |
| Contrôleurs, QBoards, Dynamixel | [Arduqbo](qbo_arduqbo/arduqbo_setup.md), [Dynamixel](qbo_arduqbo/dynamixel_setup.md), [udev](qbo_arduqbo/udev-setup-qbo.md) |
| Listen, PicoTTS, diagnostics Orin | [qbo_driver/Readme.md](qbo_driver/Readme.md) |
| AIML V2 | [qbo_driver/qbo_aiml.md](qbo_driver/qbo_aiml.md) |
| Vision, reconnaissance faciale, overlay usb_cam | [qbo_vision/FaceVision_setup.md](qbo_vision/FaceVision_setup.md) |
| RealSense D435 (dépendance historique, hors VISION nominal) | [qbo_bringup/D435_setup.md](qbo_bringup/D435_setup.md) |
| ReSpeaker XVF3800 | [qbo_respeaker/README.md](qbo_respeaker/README.md) |
| Domotique indépendante (configuration privée obligatoire) | [Bridge HA](qbo_home_assistant/qbo_homeAssistant.md), [Home Intent](qbo_home_intent/qbo_home_intent.md) |

## Historique et qualification

Les rapports de qualification gardent leurs chemins de référence et
restent consultables. Leurs commandes de banc correspondent à des jalons
et à des conditions de sécurité précises ; ne pas les rejouer sur une
configuration différente sans vérifier le protocole actuel.

- [Audits Arduqbo](qbo_arduqbo/docs/) — cartes et contrôleurs.
- [Audits Driver](qbo_driver/docs/) — audio, AIML, diagnostics, tête.
- [Audits Vision](qbo_vision/docs/) — détection, suivi, identité, données privées.
- [Audit Bringup](qbo_bringup/AUDIT.md) et [archives](qbo_bringup/docs/archive/README.md).
- [Audit Interface](qbo_interface/AUDIT.md).

Le [suivi de consolidation](docs/REPOSITORY_CLEANUP.md) consigne les
décisions de nettoyage, les protections, les résultats et le retour arrière.
Les archives ne sont pas des guides d'exploitation actuels.

## Données privées

Les données faciales, la configuration Home Assistant, les ressources
domotiques personnelles, les identifiants HTTPS et les marqueurs
persistants sont conservés hors Git. Les modèles publics ne doivent pas
être remplis de données réelles dans le checkout. Ne pas supprimer les
venvs, modèles, overlays caméra ou ressources privées lors d'un nettoyage.
Le dépôt ne prétend pas constituer une procédure d'installation complète
depuis zéro ; consulter les guides des packages et les prérequis matériels.
