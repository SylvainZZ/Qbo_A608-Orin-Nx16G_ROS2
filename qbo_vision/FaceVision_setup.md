# FaceVision Setup — Qbo Robot

Guide d'installation, de lancement et de maintenance de la vision sur Qbo.
Mise à jour : 24 décembre 2026 — point d'arrêt de la phase 4.
Auteur du projet : Zwolinski Sylvain.

**État : chaîne nominale et identification statique validées sur Qbo ;
reconnaissance en mouvement et intégration SBE non finalisées.**
Voir [le compte rendu de phase 4](docs/audit_vision_phase4.md) et les
audits antérieurs dans `docs/`. La fusion est un checkpoint de développement,
pas une qualification pour le fonctionnement autonome.

## 1. Environnement et compilation

- Seeed A608, Jetson Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
- Workspace : `~/qbo_ws` ; dépôt : `~/qbo_ws/src`.
- Caméra USB 5 Mpx, acquisition actuelle 640 × 480, 30 FPS, MJPEG,
  conversion `mjpeg2rgb`, `mmap`, périphérique persistant `/dev/cam_usb`.
- Calibration : `config/calibration/left_camera_640x480.yaml`.
- Autofocus continu autonome. Ne pas modifier la résolution ni le firmware
  de la caméra dans le cadre de la phase 4.
- L'overlay `usb_cam` corrigé pour les horodatages doit rester actif.
  Version amont 0.8.1, commit `cb2ae6bc0a312de629f84fef933fb3e07dac1ef8`.
  Le patch [0001-epoch-microseconds.patch](tools/usb_cam/0001-epoch-microseconds.patch),
  le [script de construction](tools/usb_cam/build_overlay.sh) et le
  [test de non-régression](tools/usb_cam/test_epoch_shift.cpp) sont versionnés
  dans Qbo ; le checkout et les binaires restent dans `~/qbo_usb_cam_ws`.
  Le correctif amont PR #338 rétablit l'unité microseconde de `tv_usec`.
  Ne pas remplacer l'overlay par le package système non corrigé.
- RealSense D435, AIML, Whisper et leurs environnements ne font pas partie
  de cette chaîne.

Pour vérifier le correctif déjà installé, sans modification ni compilation :

```bash
git -C ~/qbo_usb_cam_ws/src/usb_cam rev-parse HEAD
git -C ~/qbo_usb_cam_ws/src/usb_cam status --short
git -C ~/qbo_usb_cam_ws/src/usb_cam apply --reverse --check \
  "$HOME/qbo_ws/src/qbo_vision/tools/usb_cam/0001-epoch-microseconds.patch"
```

Le contrôle inverse doit réussir ; le seul fichier source modifié attendu
est `include/usb_cam/utils.hpp`. Le script de construction rejette les
révisions ou modifications inattendues et exécute son test déterministe
avant de compiler. Ne le relancer que si une reconstruction est nécessaire,
avec un protocole établi et les profils concernés arrêtés. Le lot 5 ne
modifie ni les trois outils versionnés, ni le workspace USB Cam, ni les services.

Dans un terminal ROS 2 habituel, sans environnement Python AIML/Whisper
activé, et avec les nodes Vision arrêtés :

```bash
source /opt/ros/humble/setup.bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source ~/qbo_ws/install/setup.bash
source ~/qbo_usb_cam_ws/install/local_setup.bash

ros2 pkg prefix qbo_vision
ros2 pkg prefix qbo_msgs
ros2 pkg prefix usb_cam
```

Les deux premiers packages proviennent de `~/qbo_ws/install`, le dernier
de `~/qbo_usb_cam_ws/install/usb_cam`. Vérifier les YAML installés avant
les essais : le launch charge les fichiers depuis le package share, pas
directement depuis le dossier src. Avec `--symlink-install`, vérifier
le contenu plutôt que supposer qu'il est synchronisé.

## 2. Lancement nominal (sans mouvement)

```bash
ros2 launch qbo_vision qbo_face_vision.launch.py
```

Le lancement inclut `camera_with_calibration.launch.py`, démarre le Tracker
actif (après 2 s) et le Recognition nominal (après 3 s).
Il désactive les deux modes d'audit et la publication debug par défaut.
Le Face Follower n'est pas lancé par défaut. Aucun SBE n'est démarré par
ce fichier.

| Argument de launch | Défaut | Fonction |
| --- | --- | --- |
| `debug_image` | `false` | Publier l'image du Tracker pour vérifier le cadrage |
| `enable_follower` | `false` | Démarrer le Follower avec le profil tête qualifié, mouvements et scan désactivés |

Exemple de visualisation (arrêter le lancement en cours avant de le
relancer, ne pas lancer deux chaînes Vision) :

```bash
ros2 launch qbo_vision qbo_face_vision.launch.py debug_image:=true
# Dans un autre terminal graphique :
ros2 run rqt_image_view rqt_image_view /qbo_face_tracking/debug_image
```

Pour la maintenance caméra seule :
`ros2 launch qbo_vision camera_with_calibration.launch.py`.
Ne pas lancer ce dernier en parallèle du launch nominal.

**Profil VISION qualifié au Bringup :** `qbo_bringup/launch/profile_vision.launch.py`
réutilise le launch autonome `qbo_face_vision.launch.py` avec
`enable_follower=false` et `debug_image=false`. MINIMAL est un prérequis
géré par le manager. La chaîne nominale VISION ne démarre donc pas le Follower
ni de mouvement. Pour les essais isolés, ne pas lancer la même chaîne
simultanément avec un profil VISION actif. Les réserves sur la reconnaissance
en mouvement et le SBE restent inchangées.

Les temporisations du launch ne garantissent pas la disponibilité
effective des flux. Avant tout essai, Qbo immobile et actionneurs
désactivés, vérifier :

```bash
ros2 node list
ros2 topic info /camera_left/image_raw -v
ros2 topic info /camera_left/camera_info -v
ros2 topic info /qbo_face_tracking/face_observation -v
ros2 topic info /qbo_face_recognition/result -v
ros2 param get /qbo_face_recognition min_face_size_px
```

Trois nodes Vision attendus : `/usb_cam`, `/qbo_face_tracker`,
`/qbo_face_recognition`. Le résultat peut n'avoir aucun souscripteur
tant que le SBE et les outils de suivi sont arrêtés. Un avertissement
initial de calibration peut survenir avant réception de CameraInfo ;
s'il persiste ou si aucune observation valide n'arrive, vérifier
la calibration, les dimensions et le topic, sans lancer un essai.
Le graphe seul ne prouve pas qu'un flux exploitable existe.

## 3. Architecture et interfaces ROS 2

```text
USB Camera ── Image + CameraInfo ──> Face Tracker (YuNet/KCF)
     │                                  │ FaceObservation
     └── Image ──> Face Recognition <───┤
                        │               └──> Face Follower (optionnel)
                        │                             │
                FaceRecognitionResult             FollowerStatus
                        └────────────> Face Adapter / SBE <───┘
```

| Topic | Type / fonction |
| --- | --- |
| `/camera_left/image_raw` | sensor_msgs/msg/Image ; caméra vers Tracker et Recognition |
| `/camera_left/camera_info` | sensor_msgs/msg/CameraInfo ; Tracker et Follower |
| `/qbo_face_tracking/face_observation` | qbo_msgs/msg/FaceObservation |
| `/qbo_face_tracking/debug_image` | Image annotée si activée |
| `/qbo_face_recognition/result` | qbo_msgs/msg/FaceRecognitionResult |
| `/qbo_face_recognition/enrollment_progress` | qbo_msgs/msg/EnrollmentProgress |
| `/qbo_face_following/status` | qbo_msgs/msg/FollowerStatus |
| `/joint_states`, `/cmd_joints` | Retour articulaire et commandes tête (Follower) |
| `/qbo_arduqbo/base_ctrl/cmd_vel` | Commandes de rotation base (Follower) |
| `/diagnostics` | Diagnostics agrégés |

**FaceObservation** : état 0 DISABLED, 1 SEARCH, 2 CANDIDATE, 3 TRACKING ;
identifiants de session `face_id`, `track_id` ; boîte x/y/width/height,
centre, taille (maximum largeur/hauteur), cinq landmarks YuNet, score
détecteur, qualité, distance estimée et dimensions de l'image. Le score
et les landmarks des observations KCF seules sont nuls : elles
ne constituent pas une preuve biométrique.

**FaceRecognitionResult** : header, face_id, known, name, similarity,
distance, quality. Un résultat inconnu porte `known: false`, `unknown`
et similarité nulle. Une révocation asynchrone conserve l'ancien face_id
avec header nul, distance et qualité nulles. Ne pas interpréter ce
signal de contrôle comme une nouvelle mesure vidéo. Pas de publication
périodique d'un résultat si aucune paire éligible n'est traitée.

**FollowerStatus** : 0 IDLE, 1 SEARCHING, 2 TRACKING, 3 BLOCKED ;
autorisations tête/base, motif de blocage, position et distance estimées
du visage, position de la tête, nombre de visages. Le repère annoncé est
base_link. La position reste approximative. La translation est en dehors
du Follower.

### Services

| Service | Type |
| --- | --- |
| `/qbo_face_tracker/enable` | std_srvs/srv/SetBool |
| `/qbo_face_following/set_follower_status` | qbo_msgs/srv/SetFollowerStatus |
| `/face_recognition/list_persons` | qbo_msgs/srv/ListPersons |
| `/face_recognition/start_enroll` | qbo_msgs/srv/StartEnrollPerson |
| `/face_recognition/remove_person` | qbo_msgs/srv/RemovePerson |

Le Tracker peut être activé/désactivé via SetBool. Le lancement nominal
l'active déjà. Exemples :

```bash
ros2 service call /qbo_face_tracker/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /qbo_face_tracker/enable std_srvs/srv/SetBool "{data: false}"
```

## 4. Face Recognition — réglages et sécurité d'identité

Le fichier `config/face_recognition.yaml` contient les valeurs de
référence suivantes (appliquées au démarrage) :

| Paramètre | Valeur |
| --- | --- |
| `input_audit_only` | false |
| `embedding_audit_only` | false |
| `min_face_size_px` | 80 (référence conservée) |
| `min_quality_threshold` | 0.4 |
| `min_similarity_threshold` | 0.45 (strictement supérieur) |
| `min_identity_margin` | 0.10 (entre personnes distinctes si disponible) |
| `min_samples_for_publication` | 3 |
| `identity_max_gap_s` | 1.2 |
| `enroll_samples` | 10 |
| `enrollment_sample_interval` | 5.0 s |

Les images et observations doivent être associées au même timestamp,
repère et dimensions. Max 5 tentatives SFace/s ; la cadence effective
dépend des confirmations du détecteur.

États temporels : NO_FACE → UNKNOWN → CANDIDATE → RECOGNIZED après
trois comparaisons concordantes et fraîches. Une perte ou preuve
contradictoire révoque l'identité ; la reprise impose une nouvelle
confirmation. L'identité ne doit jamais être transférée à une autre
session de suivi sans preuve biométrique.

`min_face_size_px` est un entier compris entre 40 et 640, en lecture
seule à l'exécution. Pour expérimenter, arrêter le launch, modifier
le YAML, vérifier son contenu installé et redémarrer. Pas de
`ros2 param set` pour ce paramètre. Le seuil 60 a été expérimenté mais
n'est pas validé ; le seuil 50 n'a pas été testé. Ne pas abaisser le
seuil de similarité pour compenser une taille insuffisante.

### Distance estimée et position réelle

La distance du Tracker utilise le modèle monoculaire
`distance = fx * 0.21 / hauteur_px`, avec fx ≈ 462,30622 pour la
calibration 640 × 480. Il s'agit d'une estimation fondée sur une hauteur
faciale de référence, **pas d'une triangulation, d'une mesure directe de
distance au sol ou d'une portée de reconnaissance garantie**.
Qbo est au sol : la hauteur du visage, l'inclinaison de la tête/caméra,
l'orientation et le cadrage influencent l'estimation. À 1 m au sol,
la taille peut être proche de 60 pixels. Une calibration extrinsèque
et une validation de la géométrie seront nécessaires avant toute
utilisation pour la navigation.

### Base privée

Par défaut `faces_path: ""` résout le dossier
`~/qbo_private/vision/faces` de l'utilisateur effectif. Le modèle SFace
par défaut est chargé depuis le package share. Pas de fallback vers
le dépôt. Les dossiers privés requis doivent être détenus par
l'utilisateur avec permissions 0700, les fichiers avec 0600 conformément
aux vérifications du code. Les empreintes, images, noms et fichiers de
données ne doivent jamais être publiés sur GitHub ni transmis dans les
traces partagées.

L'enrôlement est explicite et nécessite le consentement de la personne.
Ne pas réenrôler ni supprimer la base existante pour masquer une anomalie.
Les fonctions suivantes existent, mais leur validation en conditions
réelles sur la version actuelle reste à faire :

```bash
# Consulter localement uniquement (ne pas publier la liste des noms).
ros2 service call /face_recognition/list_persons qbo_msgs/srv/ListPersons "{}"
# Exemples de syntaxe, réservés à une opération volontaire :
ros2 service call /face_recognition/start_enroll qbo_msgs/srv/StartEnrollPerson "{name: 'IDENTITE_TEST'}"
ros2 service call /face_recognition/remove_person qbo_msgs/srv/RemovePerson "{name: 'IDENTITE_TEST'}"
```

## 5. Contrôles de fonctionnement / reprise des essais

Avant toute manipulation physique, vérifier le flux et l'état nominal
avec les diagnostics existants. La commande suivante est en lecture
seule ; les compteurs sont cumulatifs, comparer leurs variations.
`LC_ALL=C` évite les erreurs de conversion liées à la locale française.

```bash
LC_ALL=C PYTHONUNBUFFERED=1 timeout 10s ros2 topic echo /diagnostics | \
grep -A1 -E 'key: (tracking_state|SFace model loaded|Private storage ready|Pairs accepted|Small face rejections|Low quality rejections|Extraction eligible|Usable embeddings|Inference errors|Total recognitions|Identity state)$'
```

En nominal les modes d'audit doivent être désactivés, le modèle et la
base prêts. Si les paires ne progressent pas, examiner la connexion,
la fraîcheur, le tracker et la synchronisation. Si elles progressent
mais pas les extractions, examiner les deux compteurs de refus.
Si les extractions progressent sans confirmation, examiner la comparaison
et l'état temporel. Un résultat unknown à score nul ne permet pas
de connaître le score biométrique brut.

```bash
time timeout 30s ros2 topic echo /qbo_face_recognition/result
```

Trente secondes d'exécution ne garantissent pas trente secondes de
résultats. Ne pas lancer un essai en mouvement sans avoir observé
une identité confirmée et des publications réelles à la position de
départ. Ne pas transmettre de noms ou signatures privés.

Pour un problème de taille, vérifier directement une observation
YuNet et son cadrage (debug image si nécessaire). KCF seul est
normalement intercalé entre les confirmations.

## 6. Face Follower — reprise ultérieure

La phase 2B.4C a qualifié le suivi tête seul avec réserves, avec le profil
`face_follower_fluidity_candidate.yaml`, vitesse max tête 0,30 rad/s,
limites Pan ±0,70 rad, Tilt -0,48/+0,25 rad, base et scan désactivés.
Ce profil est distinct de `face_follower.yaml` historique. Ne pas
augmenter les limites mécaniques à partir de ces mesures.

Une fois la reconnaissance en mouvement validée, le lancement
`ros2 launch qbo_vision qbo_face_vision.launch.py enable_follower:=true`
permettra de démarrer le Follower en attente, sans autorisation
de mouvement. Cela nécessite alors de vérifier le matériel, le retour
articulaire, la fraîcheur des données, les limites driver correspondantes
et l'immobilisation physique de la base. N'activer les mouvements que
dans un essai dédié, avec possibilité d'arrêt manuel.

Service de désactivation (si Follower lancé) :

```bash
ros2 service call /qbo_face_following/set_follower_status qbo_msgs/srv/SetFollowerStatus "{enable_head_movement: false, enable_base_rotation: false}"
```

Le suivi Pan & Tilt puis la rotation base en présence de reconnaissance
n'ont pas été qualifiés en phase 4. Ne pas activer automatiquement la
base, le scan ou le SBE pendant ces essais.

## 7. Intégration SBE et maintenance à venir

Le SBE conserve la responsabilité des décisions sociales. Son FaceAdapter
applique encore un seuil indépendant de 0,60, ignore les messages
unknown et conserve un cache d'identité ; WorldModel et BehaviorEngine
peuvent conserver un contexte connu après révocation. Le traitement
des révocations et la séparation identité biométrique/session sociale
restent à adapter, après validation Vision. Aucun changement de SBE
durant cette phase.

Le [chantier de consolidation](../docs/REPOSITORY_CLEANUP.md) préserve
le code nominal, les tests de non-régression, les outils d'audit et les profils
de banc. Les 16 rapports de qualification Vision conservent leurs chemins
dans `docs/`. Le guide de calibration historique reste consultable
dans l'historique Git ; ne pas refaire une calibration sans nécessité.
