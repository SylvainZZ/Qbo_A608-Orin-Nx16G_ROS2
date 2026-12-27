# qbo_bringup — gestionnaire technique de Qbo

**Statut au 27 décembre 2026 : exploitation nominale manuelle puis systemd et interface HTTPS qualifiées sur Qbo.** Version logicielle : 0.1.1 ; version documentaire : 1.0.1. Qualification manuelle du 26 décembre : `f5f05a6`. La qualification systemd/HTTPS et le démarrage à froid ont été confirmés le 27 décembre, probe final 22/22 puis fusion `b7a9a47`. Les modes dégradés matériels et l'intégration SBE restent à qualifier.

Voir [AUDIT.md](AUDIT.md) pour l'inventaire d'origine, les décisions, mesures, protocoles et résultats. Ce README remplace les anciennes procédures d'installation et d'intégration.

## 1. Rôle et architecture

Le manager supervise des **profils de processus ROS 2 Launch**, pas des Lifecycle Nodes. Il n'interprète pas les diagnostics des contrôleurs pour décider du comportement et n'active aucun profil à son démarrage.

```mermaid
flowchart TD
    O["Opérateur / interface indépendante"] -->|ManageProfile| B["qbo_bringup_manager"]
    S["SBE (activation distincte)"] -->|ManageProfile via Action Executor| B
    B --> M["MINIMAL : Orin, QBoards, Dynamixel, ReSpeaker"]
    B --> V["VISION"]
    B --> I["VOICE_INPUT"]
    B --> T["VOICE_OUTPUT"]
    B --> A["CONVERSATION_ENGINE"]
    M -. prérequis .-> V
    M -. prérequis .-> I
    M -. prérequis .-> T
    M -. prérequis .-> A
    B --> D["/diagnostics : états techniques"]
    M --> D
    V --> D
    I --> D
    T --> D
    A --> D
    D --> S
    D --> O
```

- **Bringup** : comment lancer/arrêter, vérifier les dépendances, superviser le processus launch et son groupe, publier l'état technique, nettoyer les processus.
- **SBE** : quand et pourquoi utiliser les capacités, interpréter les diagnostics des contrôleurs (y compris absence/fraîcheur), décider d'une reprise ou d'un mode. Intégration SBE à requalifier.
- **Interface web** : `qbo_interface` V0.2.0, maintenance indépendante du SBE, HTTPS et commandes techniques via le service, sans shell arbitraire. Voir [son guide](../qbo_interface/README.md).
- **systemd** : `qbo_bringup.service` et `qbo_interface.service` sont qualifiés nominalement et activés ; manager IDLE au boot, aucune restauration automatique de profil. Voir [Systemd_setup.md](Systemd_setup.md). Ne pas réactiver l'ancien timer.

## 2. Profils

| Profil | Launch installé | Responsabilité | Prérequis |
|---|---|---|---|
| MINIMAL | profile_minimal.launch.py | Orin/A608 diagnostics, ArduQbo, Dynamixel, ReSpeaker V0.2.2 (DoA/VAD, mute, USB) | Aucun |
| VISION | profile_vision.launch.py | Caméra USB /dev/cam_usb, tracker YuNet, SFace ; follower et debug_image désactivés | MINIMAL |
| VOICE_OUTPUT | voice_output.launch.py | PicoTTS, sortie PulseAudio, overlay animation de la bouche QBoard2 V3 | MINIMAL |
| VOICE_INPUT | voice_input.launch.py | Listen/Faster-Whisper via venv whisper | MINIMAL |
| CONVERSATION_ENGINE | conversation_engine.launch.py | AIML V2 via venv aiml, service de génération | MINIMAL |
| NAVIGATION | profile_navigation.launch.py | Réservé, stub désactivé ; START/RESTART refusés | Non disponible |

Pas de profil FULL. Les cinq profils disponibles sont indépendants hormis le prérequis MINIMAL : aucune inclusion récursive de celui-ci. MINIMAL n'active pas Whisper ; AIML seul ne relie pas automatiquement Listen et TTS sans orchestrateur.

## 3. Préparer l'environnement (Qbo existant)

Plateforme qualifiée : A608 / Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1 (L4T R36.4.0), ROS 2 Humble, utilisateur qbo-v2. Workspace `~/qbo_ws`, dépôt `~/qbo_ws/src`. Conserver l'overlay caméra `~/qbo_usb_cam_ws/install`, les venv dédiés `~/venvs/whisper` et `~/venvs/aiml`, modèles/configurations et données privées déjà installés. Ne pas copier ou recréer les interfaces ROS existantes.

Avant une mise à jour fonctionnelle, arrêter proprement les profils concernés selon la procédure qualifiée et vérifier le dépôt. Une mise à jour documentaire seule ne justifie pas un arrêt. Ne jamais faire de nettoyage global des modifications locales.

```bash
cd ~/qbo_ws/src
git status
git branch --show-current
git log -1 --oneline
# Après vérification de la branche et des modifications locales :
git pull --ff-only
```

Quand le code a changé (pas nécessaire pour une modification documentaire seule), compilation ciblée dans un terminal propre :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_usb_cam_ws/install/setup.bash
cd ~/qbo_ws
colcon build --packages-select qbo_bringup qbo_interface
source ~/qbo_ws/install/setup.bash
ros2 pkg executables qbo_bringup
ros2 interface show qbo_msgs/srv/ManageProfile
```

La compilation classique est celle validée sur Qbo. `--symlink-install` a échoué avec `option --editable not recognized` dans l'environnement étudié. Une installation intégrale depuis zéro n'est pas qualifiée ici : vérifier que les dépendances ROS (rclpy, launch, launch_ros, ament_index_python, diagnostic_msgs, qbo_msgs) et les packages qbo_driver, qbo_arduqbo, qbo_respeaker, qbo_vision/usb_cam sont effectivement résolus. qbo_social n'est requis que pour son lancement distinct. Les métadonnées actuelles ne déclarent pas exhaustivement tous les prérequis d'exécution ; ne pas considérer rosdep seul comme une installation complète.

Conditions avant toute activation matérielle : Qbo sur support stable, roues/tête libres et possibilité d'arrêter l'alimentation ; MINIMAL peut recentrer la tête. Vérifier les liens UDEV `/dev/ttyQboard1`, `/dev/ttyQboard2`, `/dev/ttyDmx`, `/dev/cam_usb` (si Vision), droits du compte, alimentation logique en cohérence avec QBoard3, micro non muet et ampli allumé pour l'audio. Ne pas débrancher l'alimentation externe pendant l'essai. Ne pas démarrer un deuxième manager, ni lancer les mêmes contrôleurs à la main.

## 4. Utiliser le Bringup manuellement

En exploitation normale, utiliser le manager déjà démarré par systemd et l'interface HTTPS ou son service ROS. Ne pas lancer un second manager. Le lancement manuel suivant est réservé à un essai dédié, avec le service systemd arrêté proprement et aucune instance du manager présente.

Dans un premier terminal, sourcer ROS et workspace puis :

```bash
source ~/qbo_ws/install/setup.bash
ros2 launch qbo_bringup qbo_startup.launch.py
```

Attendu : **manager seul, IDLE**, aucune capacité activée. Équivalent technique : `ros2 run qbo_bringup qbo_bringup_manager`. Un verrou local Linux sous le même compte/HOME interdit les doublons ; conserver le fichier `~/.local/state/qbo_bringup/manager.lock`. Son existence ne signifie pas que le verrou est détenu.

Second terminal :

```bash
source ~/qbo_ws/install/setup.bash
ros2 node list --no-daemon --spin-time 5
ros2 service list --no-daemon --spin-time 5 | grep /qbo_bringup
timeout 8s ros2 topic echo --no-daemon /diagnostics diagnostic_msgs/msg/DiagnosticArray

profile() {
  ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile \
    "{profile_name: '$1', action: '$2', target_nodes: []}"
}
profile MINIMAL STATUS
```

Seulement après validation des conditions physiques, démarrer MINIMAL et attendre les diagnostics matériels OK, puis demander **uniquement** les autres profils nécessaires, séparément :

```bash
profile MINIMAL START
# Attendre et vérifier les diagnostics des contrôleurs.
# Exemples individualisés, à utiliser selon l'essai :
# profile VOICE_OUTPUT START
# profile VOICE_INPUT START
# profile CONVERSATION_ENGINE START
# profile VISION START
profile MINIMAL STATUS
```

Ordre nominal des cinq profils exercé en 3C.4.3 : MINIMAL → VOICE_OUTPUT → VOICE_INPUT → CONVERSATION_ENGINE → VISION. Le manager ne fait pas une attente de disponibilité matérielle ; attendre les diagnostics et services réels avant d'utiliser une capacité. Temps mesurés dans AUDIT.md, non délais garantis. 11 nodes MINIMAL avec manager ; 17 avec les cinq profils.

### Contrat du service

`/qbo_bringup/manage_profile` — `qbo_msgs/srv/ManageProfile`. Interface préservée :

| Action | Comportement |
|---|---|
| STATUS | Consultation de l'état du profil demandé, non mutation |
| START | Préconditions et fichier launch vérifiés ; refuse une instance déjà suivie, y compris ERROR |
| STOP | Arrêt du groupe du profil ; refuse un prérequis avec dépendants encore suivis |
| RESTART | Explicite ; vérifie les préconditions avant arrêt, ne relance pas les dépendants automatiquement |

`profile_state` : 0 STOPPED, 1 STARTING, 2 RUNNING, 3 STOPPING, 4 ERROR. RUNNING signifie que le processus launch est vivant, pas que tous les enfants sont prêts. `active_nodes` contient des noms de profils suivis (peut inclure ERROR), non une liste du graphe ROS ; `target_nodes` réservé/non traité individuellement, utiliser la liste vide. `failed_nodes` ne constitue pas un inventaire de nodes enfants. Utiliser le diagnostic du manager et STATUS pour le suivi du profil, les diagnostics natifs et le graphe ROS pour les composants.

Si un prérequis technique est perdu, le manager tente une cascade d'arrêt des dépendants et conserve les entrées en défaut si le nettoyage échoue ; pas de redémarrage ni de retry automatique à répétition. Un enfant peut mourir sans que son launch s'arrête : le SBE/outil de supervision doit interpréter absence, fraîcheur et contenu du diagnostic natif, et décider d'une reprise appropriée. Les tests de panne de processus ont été exécutés sur des fixtures, non sur un contrôleur matériel en service.

### Arrêt volontaire

Arrêter séparément les profils dépendants en cours d'utilisation avant MINIMAL, en vérifiant que TTS est au repos. Ou, pour l'arrêt global qualifié, Ctrl+C au terminal du manager : les profils dépendants sont arrêtés avant MINIMAL. SIGINT vers le launch non interactif, escalade bornée si nécessaire, groupe de processus nettoyé. Ne jamais tuer au hasard par motif ou supprimer le lock.

```bash
ros2 node list --no-daemon --spin-time 5
ros2 service list --no-daemon --spin-time 5 | grep /qbo_bringup
pgrep -af 'qbo_bringup_manager|qbo_arduqbo|qbo_dynamixel|OrinA608Diag|qbo_respeaker|face_tracker_node|face_recognition_node|usb_cam_node_exe|qbo_tts_pico|listen_whisper|qbo_aiml'
fuser -v /dev/ttyQboard1 /dev/ttyQboard2 /dev/ttyDmx /dev/cam_usb
```

Après arrêt global, aucune ligne de node/processus/service/détenteur des ports attendue (fuser limité par droits et visibilité). Pendant l'arrêt du manager seul, une absence du service est normale.

## 5. Diagnostics et dépannage

Le manager publie toutes les 2 s sur /diagnostics : `qbo_bringup/manager`, `qbo_bringup/profile/<profil>`. Clés `active_profiles` (RUNNING uniquement), `tracked_profiles` (suivis), `error_profiles`, `available_profiles`, `disabled_profiles` ; l'état IDLE seul n'est pas une preuve de bonne santé de tous les contrôleurs. Les diagnostics natifs conservent leurs responsabilités.

| Observation | Action / interprétation |
|---|---|
| Double manager refusé | Vérifier le processus existant ; ne pas supprimer manager.lock. |
| START dépendance manquante | Démarrer MINIMAL explicitement, si conditions de sécurité réunies, puis vérifier sa disponibilité. |
| ERROR suivi | Examiner la cause et nettoyer ; RESTART explicite quand préconditions et sécurité le permettent. |
| `xmlrpc.client.Fault … !rclpy.ok()` | Vérifier la découverte directe et si nécessaire redémarrer le daemon CLI (`ros2 daemon stop`, `ros2 daemon start`), pas les contrôleurs. |
| `Power PC Off` malgré Jetson actif | Vérifier physiquement QBoard3 et l'alimentation ; incohérence documentée, pas de test de débranchement improvisé. |
| AIML V2 UNAVAILABLE | Contrôler diagnostic / erreur d'intégrité de la banque (`qa_battery_ch.json` observé) ; ne pas contourner le contrôle. |
| TTS success mais aucun son | Vérifier l'ampli, la sortie audio et le volume ; LED/animation ne prouve pas l'audibilité. |
| Timeout Vision au START | Vérifier caméra/calibration et fraîcheur des diagnostics ; quatre ERROR initiaux résolus avant le probe 3C.4.3. |
| Launch absent | Vérifier l'installation via `ros2 pkg prefix qbo_bringup` et compiler si nécessaire. |

## 6. Tests et référence de qualification

Tests ciblés de supervision, sans matériel, manager et profils arrêtés :

```bash
source ~/qbo_ws/install/setup.bash
cd ~/qbo_ws/src/qbo_bringup/test
python3 -m unittest -v test_profile_process test_manager_process_policy \
  test_manager_lock test_dependency_supervision
```

42/42 réussis sur Qbo au jalon 3C.1 bis. `scripts/audit_phase3c1.py` : fixtures de vrais processus ROS Launch sans contrôleur. `scripts/audit_phase3c41.py` : coexistence Talk/Listen ; `scripts/audit_phase3c42.py --on-robot --log-file ...` : dialogue avec AIML, ajouter `--vision` pour 3C.4.3. Ces scripts ne démarrent pas les profils ni n'exercent le SBE. Respecter les protocoles et conditions détaillés dans [AUDIT.md](AUDIT.md) avant de les lancer.

| Jalon | Mesure |
|---|---|
| MINIMAL | 3 cycles nominaux, disponibilité diagnostique ~13,1–13,2 s |
| 3C.4.1 Talk/Listen/ReSpeaker | 25/26 (stimulus non prononcé, contrôle reporté et exercé ensuite) |
| 3C.4.2 + AIML | 40/40 ; 3 échanges, 548 trames inhibées, DoA 10 Hz |
| 3C.4.3 + VISION | 70/70 ; 17 nodes, 79 inférences visuelles dans les tours, 516 trames inhibées ; 972 statuts OK pendant le dialogue |
| Arrêt global cinq profils | 3,124 s interne, sortie propre, aucun résidu détecté |

La coexistence technique est qualifiée, indépendamment de la précision ASR/AIML et biométrique. L'audit manuel est clôturé. La qualification nominale systemd et interface web, y compris le démarrage à froid, est également clôturée le 27 décembre : voir [Systemd_setup.md](Systemd_setup.md) et [l'audit de l'interface](../qbo_interface/AUDIT.md). Les périphériques absents, pannes matérielles, bascule QBoard3, audio hors session et intégration SBE restent hors qualification nominale. Navigation/mouvement hors périmètre, pas de qualification complète.

## 7. Documentation complémentaire

- [AUDIT.md](AUDIT.md) : historique et bilan de qualification, mesures et limites.
- [Systemd_setup.md](Systemd_setup.md) : procédures et résultats de l'intégration systemd qualifiée, retour arrière.
- [D435_setup.md](D435_setup.md) : procédure historique JetPack 6.2, distincte de la caméra USB qualifiée.
- [Doc_qbo_fr.md](Doc_qbo_fr.md) et [Doc_qbo_en.md](Doc_qbo_en.md) : documentation matérielle historique, pas le reflet exact du câblage/firmware actuel.
- [docs/archive/README.md](docs/archive/README.md) : anciennes procédures et outils historiques préservés, non applicables en l'état.
