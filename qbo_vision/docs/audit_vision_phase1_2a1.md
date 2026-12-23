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
