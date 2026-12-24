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
Compilation Humble/Jetson confirmée : 12/12 C++ et 50/50 Python réussis
sur Qbo avant correction du banc. Six tests Python autonomes supplémentaires
valident le cadencement synthétique et ses contrôles (56/56 locaux).
Le moteur C++ est inchangé par cette correction.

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

Attendu après correction : 12/12 checks, 30 images et observations reçues,
30 paires exactes traitées, aucun rejet d'entrée ni saut de cadence,
27 mesures à chaud et un seul timeout après l'arrêt des publications,
tampons vides. Au moins 20 extractions fraîches, zéro erreur, aucun résultat
d'identité. Une extraction à froid devenue trop ancienne peut être rejetée
après extraction et comptée sans masquer une perte de transport.
Les 30 paires sont envoyées à intervalle de 300 ms (calculé à partir du
début de l'émission précédente sur horloge monotone, sans rattrapage en rafale).
Les messages sont construits avant leur horodatage et réutilisés pour éviter
la construction coûteuse de l'image à chaque période. Le script affiche
l'intervalle réel min/max des débuts de publication. Les six tests Python
du correctif s'exécutent sans ROS. Le motif RGB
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

## Résultats Qbo — 23 décembre 2026

### A initial — partiel (7/9, à reprendre)

30 images et 30 observations reçues, 13 de chaque rejetées, 17 paires
acceptées, 17 extractions toutes utilisables, 0 erreur, 0 crop/embedding
invalide, 0 extraction périmée, 17 réinitialisations et timeouts, tampons
vides. Les deux échecs sont le minimum de 20 sorties utilisables et
la fenêtre chaude de 14 au lieu de 17 minimum. L'ancien banc attendait
500 ms *après* chaque envoi, au seuil du timeout du moteur (500 ms),
sans tenir compte du coût de construction et de publication du message.
Cela explique vraisemblablement la succession de pertes de session et
rejets; à confirmer sur le banc corrigé. Ne pas modifier le timeout
du moteur. Le nouvel essai réduit la période à 300 ms et contrôle
explicitement la livraison des 30 paires et l'unique timeout final.

### B réel — 9/9, validation de l'extraction

77 paires éligibles, 77 extractions utilisables, 0 erreur, 0 crop/embedding
invalide, 0 extraction périmée, 0 saut de cadence pendant la mesure,
626 observations KCF seules. Diagnostic ultérieur cumulatif : 167 extractions
utilisables sur 167 tentatives; 5 sauts de cadence sur 172 éligibles,
0 rejet de paire, 0 timeout, 21 observations rejetées, 23 resets
(durée de vie du nœud; causes exactes non établies). Pas de résultat
d'identité ni de message d'enrôlement pendant la mesure.
L'essai B est accepté dans ces conditions; ne pas le recommencer pour
la correction de cadence du script synthétique.

| Mesure (ms) | A initial | B réel |
| --- | ---: | ---: |
| Chargement modèle | 76,941 | 77,759 |
| Première extraction valide | 64,835 | 52,257 |
| Conversion moyenne | 0,081 | 0,227 |
| Alignement moyen | 1,084 | 1,034 |
| Feature moyenne | 29,691 | 29,655 |
| Total moyen | 30,885 | 30,941 |
| Total médian | 30,468 | 30,731 |
| Total P95 | 34,729 | 36,872 |
| Total maximum | 34,729 | 39,530 |
| Âge source médian | 107,934 | 132,361 |
| Âge source P95 | 111,281 | 142,054 |
| Âge source maximum | 111,281 | 156,028 |
| Mesures chaudes (fenêtre du nœud) | 14 | 145 |

Le moteur CPU existant est satisfaisant dans ce scénario. La cadence
mesurée (environ 2,4–2,6 extractions/s sur la fenêtre de 30–32 s)
ne justifie pas une optimisation prématurée. Ces résultats ne
qualifient pas encore les distances biométriques, la précision des
identités ou les performances avec le SBE actif.

### A corrigé — 12/12, validation finale

30 paires à 300 ms, intervalles de publication 300,449 à 306,144 ms.
30 images et observations reçues et acceptées, 30 extractions utilisables,
aucun rejet, saut de cadence, erreur, crop ou embedding invalide, ni extraction
périmée. Un seul timeout et reset à la fin de la séquence, tampons vides.
27 mesures chaudes après 3 extractions de warmup.

| Mesure (ms) | A corrigé |
| --- | ---: |
| Chargement modèle | 80,771 |
| Première extraction valide | 46,962 |
| Total moyen | 31,260 |
| Total médian | 31,094 |
| Total P95 | 32,851 |
| Total maximum | 33,510 |
| Âge source médian | 32,201 |
| Âge source P95 | 34,178 |
| Âge source maximum | 34,936 |

Le correctif du banc seul confirme le diagnostic de cadence synthétique.
Le timeout de production n'a pas été modifié. Les tests validés sur Qbo
sont 12 C++, 56 Python, A 12/12 et B 9/9 (89 vérifications au total).

**État : phase 3B.2 validée, passage à 3B.3 autorisé.**

## Suite

3B.3 : étudier comparaisons, seuils et abstention ; 3B.4 : stabilité
temporelle. Les résultats d'extraction ne prouvent pas la justesse
de reconnaissance. La cadence de production reste à évaluer à partir
des mesures de ce banc.
