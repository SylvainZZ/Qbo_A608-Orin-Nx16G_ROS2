# Vision — phase 3B.1 : contrat d'entrée SFace

## Périmètre

Après validation de la séparation des fichiers personnels (3A), sécuriser la
relation image/observation du tracker avant de qualifier les embeddings et les
décisions d'identité. Aucun changement SBE, AIML, environnement, modèle ONNX,
tracker ou follower. La reconnaissance réelle reste à qualifier en 3B.2.
Le nettoyage de l'arbre Git courant n'efface pas l'historique.

## Contrat et décisions

- Remplacer ApproximateTime (file 50) par un appariement exact du stamp source,
  frame_id et dimensions. Huit images au maximum, une seule observation
  détecteur en attente. Consommation unique et stamps croissants.
- Fraîcheur source : âge maximum 350 ms, tolérance future 50 ms. Layout
  mono8/rgb8/bgr8 valide, dimensions <= 4096 et taille <= 32 MiB.
- TRACKING avec IDs valides, boîte et centre cohérents, distance positive,
  score et qualité finis, cinq landmarks distincts et plausibles. Marge de
  25 % autour de la boîte filtrée, séparation minimale des yeux et de la
  bouche de 5 % de la largeur. Ces choix sont des garde-fous initiaux, pas
  des seuils biométriques calibrés.
- Les observations KCF sans landmarks ni score sont valides pour le suivi
  mais ne déclenchent jamais SFace. Une nouvelle observation remplace
  l'ancienne en attente. L'invalidation, un changement de session ou de
  géométrie efface le cache et le vote d'identité; l'enrôlement d'une session
  perdue est annulé. Absence d'observation valide pendant 500 ms : remise
  à zéro sur horloge monotone. Une régression de l'horloge source exige
  un redémarrage du nœud; ne pas relâcher le contrat pour masquer cela.
- Initialisation des 15 valeurs de la boîte SFace, y compris le score. Erreurs
  de conversion/inférence comptées. Contrôle de fraîcheur après extraction.
- Mode input_audit_only : ni modèle SFace, ni lecture de la base privée,
  ni inférence, ni publication d'identité, ni modification de données.
  Les compteurs de diagnostic ne contiennent ni visage ni nom.

## Validation

Test pur C++ : exactitude, ordre des messages, capacité, fraîcheur,
géométrie, landmarks, KCF. Son exécution locale est réussie; la compilation
ROS complète et les tests physiques restent à faire sur Humble/Jetson.

Sur Qbo, arrêter les nœuds précédents, ne pas lancer caméra, follower,
Dynamixel ou SBE. Depuis le dépôt :

```bash
cd ~/qbo_ws/src
git fetch origin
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

Attendu : 10 tests C++ et 50 tests Python. Ne pas forcer un changement de
branche si Git signale un conflit local. Les fichiers de la base privée
sont hors workspace et ne sont pas modifiés.

Terminal 1 (nœud isolé):

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -p input_audit_only:=true \
  -r camera_left/image_raw:=/recognition_audit/image_raw \
  -r /qbo_face_tracking/face_observation:=/recognition_audit/face_observation \
  -r /qbo_face_recognition/result:=/recognition_audit/result \
  -r /diagnostics:=/recognition_audit/diagnostics
```

Terminal 2 :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
python3 ~/qbo_ws/src/qbo_vision/tools/face_recognition_input_probe.py
ros2 topic echo /recognition_audit/diagnostics --once
```

Attendu : 10/10 vérifications, 4 paires acceptées, aucune inférence,
aucune identité publiée, aucun fichier privé modifié. Arrêter le nœud
avec Ctrl+C au terminal 1. Pas d'essai avec un vrai visage en 3B.1.

## Suite

3B.2 : vérifier le contrat des embeddings SFace, le rejet des valeurs non
finies, les distances/similarités et les temps réels d'extraction. Ne pas
modifier les seuils de décision d'identité sans mesure dédiée. La validation
d'identité, des inconnus, de la stabilité temporelle et de l'enrôlement
reste distincte de celle du transport.

## Clôture sur Qbo — 23 décembre 2026

Compilation Humble/Jetson confirmée. 10/10 tests C++ (0,10 s), 50/50 Python
(0,688 s) et 10/10 vérifications ROS (70 vérifications, toutes réussies).
Sur le graphe isolé : 9 images reçues, 1 rejetée ; 10 observations reçues,
2 rejetées ; 1 KCF seul, 1 observation inactive ; 4 paires acceptées,
1 paire rejetée, 1 attente remplacée, 4 réinitialisations et 1 timeout.
Aucun essai ni erreur d'inférence, zéro image en mémoire, aucune observation
en attente. Diagnostic OK « Input audit only; inference disabled ».
Validation du transport et de la remise à zéro, pas encore de mesure
de SFace ni d'identification réelle. Phase 3B.1 clôturée.
