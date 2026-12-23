# Qbo Vision — phase 2B.1 : contrat du Face Follower

23 décembre 2026 — branche feat/vision-tracking-reliability.
Clôture tracker : audit_vision_phase2a3b.md. Périmètre qbo_vision.
Pas de modification SBE, qbo_msgs, Dynamixel, base, pilote caméra,
environnements, reconnaissance ou données personnelles.

## Défauts constatés dans l'ancien code

- state 0 (invalidation/disable) pouvait tomber dans le balayage; délai
  10 s dépendant d'un nouveau callback, donc inopérant lors de silence.
- Aucun watchdog autonome sur observations ou retour de positions, aucune
  vérification de stamp/ordre/association/calibration/geometry.
- Un JointState partiel ou sans les deux axes activait le suivi avec une
  valeur partiellement ancienne; caméra initialisée seulement une fois.
- Gains PID écrasés par les valeurs constantes après lecture YAML.
- Changement de cible conservant les historiques PID, statut de pose
  ancien après certaines sorties.
- Base recevait des zéros même désactivée; send_stop=false pouvait
  laisser une commande antérieure sur perte de visage.
- SIGINT réinitialisait mécaniquement la tête et appelait spin_some dans
  un handler de signal. Ce comportement est supprimé.
- Le driver inscrit une vitesse nulle comme "ne pas modifier cet axe",
  et non comme frein. Voir qbo_arduqbo DynamixelController::jointCmdCallback.

## Nouveau contrat

- Souscriptions créées au démarrage; entrées calibration/JointState
  SensorDataQoS depth 1, observation reliable depth 1 (contrat tracker).
- Calibration P finie, focales positives, centre dans image, taille et
  frame_id concordants. Changement/invalidation de calibration : perte
  des commandes, attente d'une nouvelle observation; le stamp de
  CameraInfo n'est pas un heartbeat (calibration statique autorisée).
- Pour l'observation : âge source max 350 ms, futur toléré 50 ms, stamp
  non nul et croissant, frame/taille corrects. TRACKING exige IDs
  non nuls, boîte finie contenue dans image, centre cohérent, distance
  positive finie. KCF sans score/landmarks valides reste autorisé.
  SEARCH/CANDIDATE doivent avoir IDs et géométrie nuls. State 0
  toujours inhibiteur, sans exigence d'horodatage (événement de contrôle).
  Tout autre état invalide. Toute entrée rejetée inhibe; elle ne renouvelle
  pas le bail. Le dernier stamp reste mémorisé jusque reprise sur une
  image fraîche différente après timeout; doublon exact jamais admis.
- Retour Dynamixel : pan et tilt dans un même JointState, noms uniques,
  positions finies dans plage plausible ±pi, stamp récent et monotone.
  Pas d'intégration de vitesse ni de mélange d'axes provenant de deux
  messages. Age 250 ms, silence 250 ms (driver configuré 15 Hz).
  La vitesse du retour n'est pas requise pour la position en 2B.1.
- Timer wall 50 ms : contrôle âge source ET absence de réception
  monotone, indépendant du callback image. Silence observation 500 ms
  max, mais âge source 350 ms peut inhiber avant. Les délais ne sont
  pas des garanties temps réel si l'executor est bloqué.
- Pose et ID invalidés au moindre défaut; statut historique IDLE,
  géométrie zéro, état SEARCHING uniquement sur SEARCH/CANDIDATE valides.
  Diagnostic fournit la cause et la fraîcheur des deux entrées;
  head_pan/tilt zéro si feedback invalide (pas une mesure valide).
- Un changement direct de face_id/track_id impose le maintien/arrêt,
  effacement PID et un nouvel échantillon avant reprise. Après SEARCH ou
  perte de flux, la prochaine acquisition saine démarre une nouvelle
  session. Calculs historiques en pixels/projection P et approximation
  3D conservés : ni distance absolue ni pose TF de navigation validées.
  Les dérivées sont initialisées sans saut sur nouvelle session;
  pas de retuning ni d'intégrale/dérivée en fonction du dt avant 2B.2.
- Paramètres de démarrage validés, read-only (redémarrage nécessaire).
  Le service existant contrôle les capacités; toute modification arrête
  les commandes détenues et exige une observation fraîche. Les gains
  YAML ne sont plus écrasés. Les paramètres historiques send_stop,
  auto_disable_timeout, invert_linear_vel, search_pan_step,
  search_tilt_levels, search_pause_duration restent déclarés pour
  compatibilité; ils ne reconfigurent pas le comportement de sûreté.
- Balayage historique opt-in search_enabled=false par défaut; activé
  seulement sur SEARCH valide avec feedback frais, jamais sur
  CANDIDATE, state 0, silence ou calibration invalide. Base désactivée
  par défaut; rotation seulement, aucune translation.
- Publication de commandes tête uniquement pour les axes à vitesse
  strictement positive; plafond 2 rad/s configurable vers le bas,
  limites physiques finales toujours dans Dynamixel. Pas de vitesse
  zéro présentée comme un stop. Sur perte ou disable, un maintien
  ponctuel des axes commandés par ce follower, vers position mesurée
  encore fraîche, avec vitesse positive plafonnée (0.2 rad/s).
  Si feedback invalide/périmé, **aucune commande de maintien inventée**,
  compteur Head holds unavailable. Le firmware peut finir une consigne
  déjà envoyée; cette phase ne garantit donc pas un freinage physique
  en cas de perte du bus, arrêt brutal ou mort du processus. Nécessite
  protections et arbitrage aval avant activation simultanée d'autres
  émetteurs. Ownership local signifie uniquement "ce follower a émis
  une commande non libérée", pas un verrou distribué.
- Base : zéro unique lors de perte d'une commande de rotation détenue;
  pas de zéro périodique lorsqu'elle est désactivée et n'a rien commandé.
  Les watchdogs/limites du driver restent inchangés.
- SIGINT/SIGTERM : handler pose un drapeau uniquement, sortie de boucle
  puis demande de maintien/stop avant shutdown, sans homing ni spin
  réentrant. Publication best effort; pas d'accusé de réception matériel.

Diagnostics /diagnostics, name face_follower, validité des entrées,
State, Reason, capacités, commandes/holds/timeouts, gains Kp effectifs.
Statut ancien topic/service et structure conservés; pas de modification SBE.
Aucune activation physique n'est autorisée à ce stade. Le follower
n'est pas un dispositif de sécurité certifié; tests sur robot ultérieurs.

## Validation

Tests autonomes C++ : tracker 190 + follower 72 = 262 contrôles, UBSan.
Syntaxe du probe Python vérifiée; pas d'environnement ROS/OpenCV local
pour tester le node complet. Compilation et probe à exécuter sur Humble.
Ne pas démarrer caméra réelle, tracker, qbo_dynamixel, qbo_arduqbo, SBE
pendant ce banc. Aucun port série n'est nécessaire.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association|timing|follower_contract)$'
```

Terminal A (toutes les entrées/sorties, service et diagnostics isolés) :
```bash
ros2 run qbo_vision face_follower_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_follower.yaml \
  -p head_movement_enabled:=true -p base_rotation_enabled:=false \
  -p search_enabled:=false -p head_pan_kp:=0.004 \
  -r camera_left/camera_info:=/follower_audit/camera_info \
  -r /joint_states:=/follower_audit/joint_states \
  -r /qbo_face_tracking/face_observation:=/follower_audit/face_observation \
  -r /cmd_joints:=/follower_audit/cmd_joints \
  -r /qbo_arduqbo/base_ctrl/cmd_vel:=/follower_audit/cmd_vel \
  -r /qbo_face_following/status:=/follower_audit/status \
  -r /qbo_face_following/set_follower_status:=/follower_audit/set_follower_status \
  -r /diagnostics:=/follower_audit/diagnostics
```

Terminal B :
```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_follower_ros_probe.py
ros2 topic echo /follower_audit/diagnostics --once
```

Le probe vérifie l'isolement des commandes, absence de mouvement commandé
sans entrées, gains non écrasés (Kp pan 0.004 seulement dans ce banc),
state 0, SEARCH/CANDIDATE, fraîcheur, invalidité géométrique, changement
de cible, silence, perte de feedback, changement de calibration, services,
rotation de base simulée et arrêt unique. Le test commande uniquement
des topics de simulation et ne vérifie ni réponse physique ni freinage.
Aucune commande réelle avant validation 2B.1 et préparation de 2B.2.

## Validation Jetson — 23 décembre 2026

Référence testée : e87e28fe9c329295af0172392adfcc7311eefd19.
Le correctif Humble retire const des méthodes jointsReady/faceReady
(clock::now non const). Compilation ROS2 réussie; 5/5 CTest (262 contrôles
autonomes), 48/48 vérifications ROS dans le domaine 79 et topics isolés.

Diagnostic final :
- State=0, Reason=observation_timeout, calibration valide, observation
  et feedback non frais après fin des publications; Head/Base/Search
  enabled=false, Head/Base owned=false. OK signifie ici inhibition
  attendue, pas disponibilité physique.
- 115 observations acceptées, 18 rejetées, 2 invalidations, 2 retours
  articulaires rejetés, 2 timeouts observation, 1 timeout articulation,
  1 changement direct de cible.
- 100 commandes tête, 15 rotation, 16 demandes de maintien, 3 maintiens
  indisponibles, 2 arrêts base. Tous synthétiques; aucun test moteur.
- Kp pan 0.004 (override de test), tilt 0.005 et base 0.35 : confirmation
  du chargement YAML et du gain effectif par test de vitesse.

Phase 2B.1 validée dans le périmètre synthétique. Limitation inchangée :
perte de feedback / arrêt brutal ne garantit pas l'arrêt mécanique
d'une consigne antérieure. La phase 2B.2 modifie les unités des gains
tête et étend le même probe; utiliser le nouveau protocole 2B.2, pas
l'ancien override 0.004.
