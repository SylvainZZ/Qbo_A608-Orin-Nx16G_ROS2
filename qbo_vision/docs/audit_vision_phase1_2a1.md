# Qbo Vision — audit initial et phase 2A.1

Date : 23 décembre 2026. Référence : main 334ae1e (PR #35).
Périmètre : qbo_vision seulement. SBE, environnements, modèles ONNX, qbo_msgs,
firmwares et contrôleurs de mouvement inchangés.

## Mesures de référence sur Qbo

Jetson Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
OpenCV C++ 4.5.4 (ldd : bibliothèques système 4.5d), Python 4.12.0.
YuNet 2022mar, caméra /dev/cam_usb, 640x480 MJPEG, 30 Hz configurés,
calibration left_camera_640x480.yaml, frame_id default_cam.
La caméra publie environ 21,03 Hz (intervalle max 204 ms, écart type 22,75 ms).
Tracker sans debug : 22,55 Hz (intervalle max 167 ms, écart type 18,48 ms).
Essais séparés : ces mesures ros2 topic hz ne mesurent ni la latence bout en
bout ni une perte matérielle certaine. Le protocole des cinq manipulations
n'a pas été suivi strictement : aucune statistique de pertes par scénario.
Distance réelle approximative : 1 m (estimation observée 1,16–1,21 m).
Ne pas utiliser cette estimation pour la navigation.

Sur 40 échantillons tegrastats, états mélangés : RAM 1576–1689 Mo sur
15656, CPU moyen (8 cœurs) 15,27 %, maximum individuel 71 %, GPU GR3D 0 %,
SWAP 0, CPU 50–52,06 °C, alimentation moyenne 7,52 W / max 9,22 W.
Pas de besoin démontré de changer les dépendances ou d'accélérer YuNet.

Observation : face_id 3 conservé lors du track_id 54 -> 55, centre X
304,5 -> 300,5 px en 12,6 ms; métadonnées YuNet répétées sur images KCF.
Cette coïncidence ne démontre pas à elle seule une oscillation mécanique.
Le lissage, l'association des cibles et les générations KCF restent à revoir.

## Contrat 2A.1

- FaceObservation et debug portent le header de l'image source, sans
  remplacer son timestamp par la date de traitement.
- Validation du header (stamp non nul, frame_id), âge maximal 350 ms,
  futur toléré 50 ms, timestamps strictement croissants entre deux epochs.
- Validation de la taille/stride/données, conversion BGR, correspondance
  frame_id et dimensions à CameraInfo, focale positive et finie.
- Vérification d'âge à nouveau avant publication; exceptions de traitement
  ne doivent pas conserver un état valide.
- Les scores/landmarks sont uniquement ceux d'une détection YuNet validée
  sur l'image courante. Sur KCF seul ou Haar : score/quality et landmarks
  à zéro (indisponibles, pas une mesure de confiance KCF). Cette évolution
  réduit les opportunités pour l'ancien reconnaisseur; reconnaissance
  désactivée pendant l'audit, contrat à reprendre en phase 3A.
- Sans TRACKING, géométrie et identifiants à zéro. faces_detected est une
  indication locale (au moins une cible en suivi), pas un inventaire global.
- File d'émission des observations fiable, profondeur 1; pas de latched
  observation périmée. Les abonnés restent responsables de leur file et
  de leur surveillance temporelle (phase 2B).

Liveness : horloge monotone, timeout 500 ms, timer wall de 50 ms.
Les callbacks sont séquentiels, le timer ne peut pas interrompre un
traitement OpenCV bloquant. Un événement sans image (state=0, header nul,
IDs/geometry zéro) est publié lors d'une invalidation, une fois par perte;
au service disable, publication immédiate même si déjà désactivé.
L'état 0 signifie observation indisponible ou désactivée; le diagnostic
tracker_active distingue activation administrative et perte vidéo. Après
timeout, reset de session, reprise uniquement sur image valide fraîche,
nouvelle acquisition sans réutiliser l'ancien rectangle. Les ID monotones
de session ne sont pas remis à zéro sauf redémarrage du processus.
Les paramètres de temporisation sont lus au démarrage (redémarrer pour
les changer); ils sont des hypothèses initiales, à valider sur Qbo.

Diagnostics historiques conservés, ajout de frames_received,
frames_accepted, frames_rejected, stream_timeouts, last_frame_error.
Standby OK, démarrage WARN, flux invalide ERROR, récupération OK.
Aucun mouvement n'est commandé par le tracker. ATTENTION : le Follower
historique ne sait pas encore garantir l'arrêt sur perte de flux et peut
balayer en états 0/1/2. Ne pas le lancer avec des moteurs actifs avant 2B.

## Validation

Test autonome C++ : test_face_frame_contract (48 assertions), compilation
sans ROS/OpenCV. Test ROS : tools/face_frame_ros_probe.py, images noires,
topics remappés. Ne pas démarrer caméra réelle ni follower ni moteur pour
ce test. Le test ROS et la compilation du node restent à valider sur Humble.

```bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_frame_contract$'
```

Terminal A :
```bash
ros2 run qbo_vision face_tracker_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_tracker.yaml \
  -p start_enabled:=false -p publish_debug_image:=false \
  -r camera_left/image_raw:=/vision_audit/image_raw \
  -r camera_left/camera_info:=/vision_audit/camera_info \
  -r /qbo_face_tracking/face_observation:=/vision_audit/face_observation
```

Terminal B :
```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_frame_ros_probe.py
```

Puis arrêter les deux, refaire caméra et tracker seuls non remappés.
Contrôler le header réel, les compteurs, le diagnostic en cas d'arrêt
caméra et son retour OK à la reprise. Aucun visage ni donnée biométrique
ne doit être stocké ou transmis pour ces essais.

## Suite

2A.2 Kalman et cadence/réinitialisations KCF; 2A.3 association des cibles;
2A.4 métrologie; 2B Follower et arrêt autonome; 2C recherche;
3.0 stockage privé (faces_path ET path_faces_learn); 3A reconnaissance;
3B apprentissage. Aucune opération sur données privées ou historique
Git dans cette phase.

## Complément 2A.1 — horodatage du pilote USB (PR upstream #338)

Validation sur Qbo : compilation qbo_vision OK, CTest 1/1,
11/11 contrôles ROS synthétiques OK (après correction de l'API de découverte
Humble). L'essai B réel a rejeté 528/528 images; l'essai C reste à reprendre.

Mesures avant correction, caméra 640x480 MJPEG, horloge NTP synchronisée :

| Configuration | Images | Âge min / médian / max (ms) | Anciennes |
|---|---:|---|---:|
| ROS, 30 Hz, première session | 197 | 952,72 / 958,12 / 962,48 | 197 |
| ROS, 30 Hz, caméra seule après relance | 154 | 507,52 / 509,13 / 513,35 | 154 |
| ROS, 20 Hz, caméra seule | 158 | 488,09 / 492,14 / 496,36 | 158 |

Aucun doublon, retour temporel ni image future pour ces trois mesures.
V4L2 seul à 30 Hz : 150 images en 6,423 s (23,35 Hz moyens, démarrage
inclus, 23,62 Hz affichés en fin de capture). L'utilisateur observe un
décalage visuel sur le viewer; son amplitude réelle n'est pas mesurée.
Ne pas confondre âge apparent en ROS et latence optique bout en bout.

Sur le Jetson, version Debian installée 0.8.1-1jammy.20250614.092458,
candidate 0.8.1-1jammy.20261107.020203. Le header installé confirme la
division erronée de tv_usec par 1000. Le changement de date du paquet
ne garantit pas l'intégration de la correction.

Références : [issue #327](https://github.com/ros-drivers/usb_cam/issues/327),
[PR #338](https://github.com/ros-drivers/usb_cam/pull/338),
merge upstream 501af3d428513b2fd520b7a087ba5774b4d6181d.
Source épinglée : tag 0.8.1, commit cb2ae6bc0a312de629f84fef933fb3e07dac1ef8.
Correction officielle, uniquement dans include/usb_cam/utils.hpp :
tv_usec est déjà en microsecondes; retirer la division par 1000.
Le défaut peut retirer jusqu'à environ 999 ms selon l'instant de
calcul du décalage d'horloge au démarrage.

La profondeur de publication de usb_cam 0.8.1 est 100, quatre buffers
V4L2 sont utilisés. Ce sont des pistes secondaires, non démontrées
comme causes de retard réel. Le paramètre queue_size du launch ne
configure pas cette profondeur. Contrôles V4L2 de Qbo : auto_exposure,
white_balance_automatic, focus_automatic_continuous (noms différents
du pilote). Les warnings sont non bloquants. Pas de modification QoS,
exposition, résolution, calibration, cadence, modèle ou tracker ici.

### Installation réversible (sur Jetson)

Arrêter caméra, tracker, viewer et autres consommateurs. Ne jamais
lancer le follower ni les moteurs durant cette validation.
Le script clone les sources upstream publiques dans ~/qbo_usb_cam_ws,
vérifie la révision, applique le patch exact et refuse les autres
modifications du worktree. Il compile dans un sous-processus propre
avec /opt/ros/humble comme seul underlay. Pas d'apt, sudo, pip ou
modification du workspace Qbo. Connexion GitHub et dépendances de
compilation usuelles (ROS Humble, OpenCV, libavcodec/libavutil/libswscale
de développement) nécessaires; en cas d'erreur, transmettre le message
sans modifier les dépendances. Les relances acceptent le même patch.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
bash qbo_vision/tools/usb_cam/build_overlay.sh
```

Le test C++ utilise le header upstream réel et des horloges POSIX
déterministes (liaison GNU --wrap). Cinq offsets fractionnaires et leurs
conversions sont vérifiés. Localement, échec avec le header original puis
succès avec le header corrigé; le build ROS/ARM64 reste à valider sur Qbo.
Le build USB exclut les tests/lints upstream; ce test de régression est
compilé et exécuté avant colcon. Aucune recompilation de qbo_vision
nécessaire pour ce complément (scripts et documentation seulement).

Dans un terminal Qbo, activer explicitement l'overlay après Qbo :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
source ~/qbo_usb_cam_ws/install/local_setup.bash
ros2 pkg prefix usb_cam
```

Le préfixe doit être ~/qbo_usb_cam_ws/install/usb_cam (version toujours
0.8.1). En complément, vérifier que les bibliothèques liées sont aussi
dans cet overlay :

```bash
PREFIX=$(ros2 pkg prefix usb_cam)
ldd "$PREFIX/lib/usb_cam/usb_cam_node_exe" | grep usb_cam
```

En cas de doute, contrôler aussi ldd "$PREFIX/lib/libusb_cam_node.so".
Ne pas ajouter automatiquement l'overlay à .bashrc ou au SBE.
Retour arrière : arrêter le node et ouvrir un terminal neuf ne sourçant
que Humble et Qbo; vérifier que ros2 pkg prefix usb_cam revient à
/opt/ros/humble. Aucun package système n'a été remplacé.

### Revalidation caméra et essais B/C

Avec l'overlay actif, lancer le launch caméra habituel (30 Hz).
Dans un autre terminal Qbo, exécuter :

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/camera_stamp_probe.py
```

Le probe (QoS best effort, profondeur 1) ne consulte que les headers,
mesure âge et intervalles de réception sur 10 s après la première image;
aucune image stockée/publiée. Il échoue en cas d'image ancienne (>350 ms),
future (<-50 ms), invalide, non monotone, de silence >=500 ms ou absence
de données. L'objectif de confort est une médiane <=100 ms; le contrôle
ne prétend pas mesurer la latence optique complète. Refaire après un
redémarrage caméra, sans tracker/viewer, puis avec viewer local pour
observer le décalage réel. Si besoin comparer à 20 Hz (configuration
temporaire ros2 run, même résolution/calibration/format). Ne pas desserrer
les seuils du tracker pour masquer un problème de capture.

B : à 30 Hz, lancer le tracker sans remappings, start_enabled=true,
publish_debug_image=false (follower et moteurs arrêtés). Contrôler
/diagnostics et /qbo_face_tracking/face_observation : flux OK, compteurs
acceptés croissants, source stamp/frame_id préservés, geometry SEARCH
vide sans visage et TRACKING avec une cible visible. Laisser quelques
secondes sans visage, puis visage immobile et déplacement modéré.
Ne conserver aucune donnée biométrique.

C : laisser le tracker et un echo de face_observation actifs; arrêter
le node caméra (Ctrl-C), attendre 2 s, puis relancer avec le même overlay.
Attendre diagnostic ERROR, événement observation invalide (state 0,
header nul, géométrie vide), puis récupération et nouvelle acquisition
sur images fraîches. Répéter une fois. Vérifier absence de mouvement
(follower non lancé). Documenter l'âge et les rejets réels avant 2A.2.

### Validation matérielle finale — 23 décembre 2026

Overlay usb_cam compilé sur Jetson, préfixe confirmé dans
~/qbo_usb_cam_ws/install/usb_cam. Pager Git rendu non interactif (cf02219).
Après deux démarrages, 230 et 225 images reçues, aucun rejet :

| Mesure | Session 1 | Session 2 |
|---|---:|---:|
| Âge min/médian/max (ms) | 44,769 / 49,191 / 53,620 | 45,749 / 49,777 / 54,053 |
| FPS observés | 22,83 | 22,33 |
| Intervalle médian/max réception (ms) | 40,026 / 284,433 | 40,016 / 286,345 |

PASS camera freshness pour les deux sessions. Le propriétaire confirme
amélioration visuelle de fluidité/réactivité (non chronométrée).
Essai B : diagnostic OK, TRACKING, header default_cam préservé; 23,94 Hz
sur 247 intervalles, pic 130 ms. De 934 à 10064 images reçues, 9130
acceptées supplémentaires, 93 rejets initiaux inchangés (cause non établie).
Essai C : arrêt caméra, ERROR/SEARCH et compteur timeout 1->2;
à la reprise OK/SEARCH puis TRACKING sans relancer le tracker.
Un rejet supplémentaire à la transition; bilan 10294 reçues, 10200
acceptées, 94 rejetées (99,09 %). Le log transmis ne mesure pas
la latence exacte du timeout ni l'événement vide à cette transition réelle;
ces comportements ont été couverts par les 11 vérifications synthétiques.
Phase 2A.1 validée pour le banc isolé, sans follower ni moteurs.
La correction d'horodatage est obligatoire pour reproduire ce banc.
Ne pas intégrer automatiquement l'overlay au SBE.
