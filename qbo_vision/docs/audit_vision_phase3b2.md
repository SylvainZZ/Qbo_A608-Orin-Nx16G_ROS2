# Vision — phase 3B.2 : extraction SFace et performances

## Objectif et périmètre

À la suite de 3B.1 (70/70 vérifications sur Qbo), vérifier la conversion,
l'alignement et le vecteur produit par le SFace existant. Ne pas modifier
le modèle, les seuils de décision, la base privée, le SBE, les environnements,
le tracker ou le follower. Aucun réglage définitif de cadence à ce stade.

- Extraction commune au moteur normal et au nouveau mode
  `embedding_audit_only` (exclusif de `input_audit_only`).
- Mode audit : modèle chargé, aucune ouverture de la base privée, aucune
  comparaison, aucun enrôlement/suppression, aucun résultat d'identité émis.
  Les vecteurs temporaires ne sont ni enregistrés, ni publiés, ni journalisés.
- Sortie alignCrop 112x112 BGR 8 bits 3 canaux; feature 1x128 float32
  contigu, toutes valeurs finies, norme L2 > 1e-6. Pas de normalisation
  ni de conversion silencieuse. Les vecteurs valides sont clonés pour
  éviter la réutilisation éventuelle de mémoire interne OpenCV.
- Contrôle de fraîcheur après extraction : une sortie trop ancienne est
  comptée mais jamais utilisée. Les erreurs et rejets sont distingués.
- Cadence audit uniquement : maximum 5 tentatives/s sur horloge monotone,
  pas de cache d'identité. Le moteur normal conserve sa politique existante.
- Statistiques successives de durées monotones : préparation/conversion
  (incluant format de boîte), alignement, feature (incluant validation du
  crop), total (incluant contrôle/clonage), et âge source à la fin (ROS).
  Mesures sur sorties numériquement valides, y compris sorties devenues
  trop anciennes. Première extraction valide séparée, trois premières
  sorties valides exclues des statistiques chaudes, fenêtre des 512
  dernières mesures, moyenne, médiane, p95 rang supérieur, maximum.
  Le temps de chargement du modèle est séparé; aucun chargement réseau.
  Le modèle existant est testé au chargement et par la forme de sa sortie,
  pas certifié par une nouvelle empreinte SHA.
- Le diagnostic n'expose que les compteurs et durées, pas de nom,
  image, vecteur ou score individuel. Le script passif ne s'abonne
  pas aux images et ne conserve aucun message d'identité.

## Validation

Tests nouveaux : `test_face_embedding_contract` (C++ pur, valeurs et
statistiques bornées) et `test_face_sface_contract` (OpenCV, matrices).
Localement : test C++ pur réussi ; OpenCV C++ et ROS restent à valider
sur Jetson. Régression attendue 12 C++ et 50 Python.

### Compilation

```bash
cd ~/qbo_ws/src
git switch feat/vision-recognition-reliability
git pull --ff-only
source /opt/ros/humble/setup.bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd ~/qbo_ws/build/qbo_vision
ctest --output-on-failure -R '^test_face_'
cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p 'test_face_*.py' -v
```

### A — Sans caméra, sans mouvement

Tous les nœuds précédents arrêtés. Terminal 1 :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -p embedding_audit_only:=true \
  -r camera_left/image_raw:=/recognition_audit/image_raw \
  -r /qbo_face_tracking/face_observation:=/recognition_audit/face_observation \
  -r /qbo_face_recognition/result:=/recognition_audit/result \
  -r /qbo_face_recognition/enrollment_progress:=/recognition_audit/enrollment_progress \
  -r /diagnostics:=/recognition_audit/diagnostics
```

Terminal 2 :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
python3 ~/qbo_ws/src/qbo_vision/tools/face_sface_ros_probe.py
ros2 topic echo /recognition_audit/diagnostics --once
```

Attendu : 9/9 checks ; au moins 20 extractions fraîches pour les 30 paires
artificielles, zéro erreur, aucun résultat d'identité. Une extraction à
froid devenue trop ancienne peut être rejetée et comptée. Le motif RGB
artificiel n'est pas un visage, ce test vérifie l'exécution et le contrat,
pas la qualité biométrique. Arrêter le nœud du terminal 1 (Ctrl+C).

### B — Flux réel passif, tête du robot immobile

Ne lancer ni follower, ni Dynamixel, ni SBE. Dans CHAQUE terminal :
```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
source ~/qbo_usb_cam_ws/install/local_setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
```

Terminal 1 : `ros2 launch qbo_vision camera_with_calibration.launch.py`

Terminal 2 :
```bash
ros2 run qbo_vision face_tracker_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_tracker.yaml \
  -p start_enabled:=true -p publish_debug_image:=false
```

Terminal 3 :
```bash
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -p embedding_audit_only:=true \
  -r /qbo_face_recognition/result:=/recognition_audit/result \
  -r /qbo_face_recognition/enrollment_progress:=/recognition_audit/enrollment_progress \
  -r /diagnostics:=/recognition_audit/diagnostics
```

Terminal 4 :
```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_sface_ros_probe.py --live --seconds 30
ros2 topic echo /recognition_audit/diagnostics --once
```

Se placer face à la caméra, environ 0,7–0,9 m, visage suffisamment grand
(80 pixels minimum), hauteur de la caméra, éclairage normal, rester immobile
30 secondes. Le robot reste immobile. Aucun nom ni photographie nécessaire.
Attendu : au moins 20 extractions utilisables, zéro erreur, 9 vérifications
si le débit est suffisant; aucun objectif de latence imposé avant mesure.
Les compteurs sont des deltas entre diagnostics (incluant jusqu'à 2 s
de queue de mesure), les statistiques sont la fenêtre chaude de la durée
de vie du nœud, d'où le redémarrage entre A et B. Arrêter les 3 nodes.

## Suite

3B.3 : étudier comparaisons, seuils et abstention ; 3B.4 : stabilité
temporelle. Les résultats d'extraction ne prouvent pas la justesse
de reconnaissance. La cadence de production reste à évaluer à partir
des mesures de ce banc.
