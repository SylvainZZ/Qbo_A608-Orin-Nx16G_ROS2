# Qbo Vision — phase 2B.3 : validation physique Pan & Tilt

23 décembre 2026 — feat/vision-tracking-reliability. Prérequis 2B.2
validé sur Jetson (6 CTest, 59 ROS). Aucun changement du code de
production, des paramètres habituels, du SBE ou du driver Dynamixel.
Cette phase ajoute un profil de banc indépendant et un observateur
passif. Validation mécanique à réaliser sur Qbo, pas encore acquise.

## Préparation et limites

Robot stable sur socle, roues dégagées, zone de débattement de tête
libre (câbles compris), opérateur présent et moyen physique de couper
l'alimentation des actionneurs; tenir compte du risque de retombée de
la tête lorsque le couple est coupé. Aucun autre contrôleur actif,
en particulier SBE, qbo_arduqbo (base), Nav2 ou ancien follower.
Contrôler le port série sur tous les domaines, pas seulement la liste
ROS. Le domaine temporaire 80 et les remaps réduisent le risque
d'interférence mais ne sont pas un dispositif de sécurité certifié.
Ne pas lancer les probes synthétiques sur ce domaine.

Le driver actuel peut recentrer au démarrage si le couple était déjà
actif; il peut aussi réactiver le couple après son timeout d'inactivité
sur une commande valide. Ne jamais supposer que le démarrage du
driver ou la désactivation du follower coupe le couple. Limiter
temporairement les deux vitesses max côté driver à 0.30 rad/s.
Le profil de banc démarre tête/base/scan désactivés et limite le
suivi à 0.30 rad/s, maintien 0.15, rampe 0.6/1.0 rad/s²,
Kp 1.2 s^-1, Ki 0, Kd 0.08, pan ±0.70, tilt [-0.35,0.25] rad.
Bornes de suivi, pas des butées matérielles; maintien sur la mesure
peut sortir de cette fenêtre, le rapport le signale. Vérifier la
position de départ dans cette fenêtre. Ne pas modifier le couple,
les neutres, les limites firmware ou désactiver les watchdogs.
Arrêter si direction incorrecte, oscillations, bruit, câble tendu,
position hors fenêtre ou erreur driver. Ne pas tester une panne
du bus Dynamixel en mouvement : absence de feedback empêche un
maintien fiable. Une perte de caméra avec feedback valide doit
produire un maintien, pas une coupure de couple garantie.

## Installation

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
git log -1 --oneline
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association|timing|follower_contract|head_motion)$'
cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p test_face_head_physical_probe.py -v
```

Tous les terminaux du banc (nouveaux shells, hors venv) :
```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
source ~/qbo_usb_cam_ws/install/local_setup.bash
export ROS_DOMAIN_ID=80
```
Avant lancement : aucun node dans le domaine, aucun autre usage du
port sur le système. Contrôler aussi les processus lancés ailleurs.
```bash
ros2 node list
fuser /dev/ttyDmx
ros2 pkg prefix usb_cam
```
Le préfixe usb_cam doit être celui de l'overlay corrigé. Si non,
ne pas poursuivre. Si le port est occupé, identifier et arrêter
proprement le processus concerné, ne pas tuer à l'aveugle.

Terminal 1 (caméra) :
```bash
ros2 launch qbo_vision camera_with_calibration.launch.py
```
Terminal 2 (tracker) :
```bash
ros2 run qbo_vision face_tracker_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_tracker.yaml \
  -p start_enabled:=true -p publish_debug_image:=false
```
Terminal 3 (driver physique; vérifier dégagement AVANT démarrage) :
```bash
ros2 run qbo_arduqbo qbo_dynamixel --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/dynamixel_config.yaml \
  -p dynamixel.motors.motor_1.max_speed:=0.30 \
  -p dynamixel.motors.motor_2.max_speed:=0.30 \
  -r /cmd_joints:=/vision_bench/cmd_joints \
  -r /joint_states:=/vision_bench/joint_states
```
Attendre la fin du démarrage, vérifier diagnostics servos et position.
Terminal 4 :
```bash
ros2 run qbo_vision face_follower_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_follower_physical_bench.yaml \
  -r /cmd_joints:=/vision_bench/cmd_joints \
  -r /joint_states:=/vision_bench/joint_states \
  -r /qbo_arduqbo/base_ctrl/cmd_vel:=/vision_bench/cmd_vel
```
Terminal 5 (mesures et service) :
```bash
ros2 topic info /vision_bench/cmd_joints -v
ros2 topic info /vision_bench/joint_states -v
ros2 topic info /vision_bench/cmd_vel -v
ros2 topic echo /vision_bench/joint_states --once
ros2 topic echo /diagnostics
```
Le cmd_joints a uniquement follower publiant et driver recevant,
joint_states uniquement driver publiant, cmd_vel aucune souscription
actuateur. Vérifier les deux positions, feedback complet et diag
Dynamixel sans erreur. Quitter echo avec Ctrl+C.

## Mesures

Le probe ne publie ni commande ni service, ne collecte ni image ni
identité. Il vérifie graph au début et à la fin, les caps observés,
l'âge du feedback, la présence de commandes base et la fenêtre
de consignes et de position mesurée (tolérance 0.01 rad). Statistiques agrégées angles/vitesses réellement
rapportées par le driver, vitesses demandées, écarts entre goal
et dernier feedback reçu (pas erreur de convergence synchrone),
états tracker et diagnostics avant/après. Une mesure de vitesse
matérielle indisponible reste absente, pas remplacée par zéro.
Les intervalles peuvent inclure des maintiens hors cadence.
Les frontières de mesure, pertes DDS et latences de l'observateur
peuvent expliquer un écart : rapport d'observation et non garantie
de sûreté. Pas de test automatique de centrage / fluidité physique.
Les diagnostics sont des snapshots et ne prouvent pas l'absence
de défaut transitoire.

```bash
PROBE=~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py
python3 "$PROBE" --mode idle --seconds 10 > ~/qbo_head_2b3_A.json
cat ~/qbo_head_2b3_A.json
```
A : tête/base/scan désactivés, aucune commande, retour complet et
stable. Vérifier visuellement après démarrage; aucune dérive gênante.
Ne poursuivre que si A est concluant. Activation explicite :
```bash
ros2 service call /qbo_face_following/set_follower_status qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: true, enable_base_rotation: false}"
```
Se placer à ~1 m, visage centré, puis déplacements lents et de faible
amplitude. Ne pas chercher les butées. Chaque essai séparé; arrêter
immédiatement si le robot part dans le mauvais sens. Modes du probe :
tracking exige une commande et une observation TRACKING; observe
accepte l'absence de mouvement; idle exige tête désactivée.
```bash
python3 "$PROBE" --mode tracking --seconds 20 > ~/qbo_head_2b3_B.json
python3 "$PROBE" --mode tracking --seconds 20 > ~/qbo_head_2b3_C.json
python3 "$PROBE" --mode tracking --seconds 20 > ~/qbo_head_2b3_D.json
python3 "$PROBE" --mode observe --seconds 20 > ~/qbo_head_2b3_E.json
```
B seulement horizontal, C vertical, D les deux axes, E immobile après
centrage. Attendre la stabilisation avant E. Ne pas enchaîner
automatiquement; consulter le rapport et le comportement entre essais.
F inversion douce, G sortie du champ et retour, H arrêt caméra
pendant un lent suivi (feedback Dynamixel maintenu), I service
désactivation pendant suivi. À faire seulement après validation
visuelle A–E; observer arrêt effectif et compteurs, ne pas injecter
de fausse donnée sur le banc physique. H : redémarrage caméra peut
déclencher reprise automatique si tête encore activée; désactiver
avant de redémarrer. Pour F–I, utiliser mode observe et un fichier par
essai; filmer seulement si souhaité et conserver localement.
Fin et arrêt volontaire :
```bash
ros2 service call /qbo_face_following/set_follower_status qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: false, enable_base_rotation: false}"
python3 "$PROBE" --mode idle --seconds 10 > ~/qbo_head_2b3_final.json
```
Vérifier arrêt réel, puis Ctrl+C follower, tracker, caméra, driver
sous surveillance. Ne pas supposer que l'arrêt d'un processus
coupe les servos; sécuriser mécaniquement et électriquement.
Remettre le domaine habituel dans les shells avant usage normal.
Ne pas utiliser ce profil comme configuration de production.

## Validation locale

11 tests Python sans ROS de l'analyseur; les six tests autonomes C++
restent inchangés. Validation ROS du nouveau probe et mesures
physiques restent à effectuer sur Jetson.

## Premier retour physique et correctif observateur

Le 23 décembre : Pan effectivement mobile mais suivi visuellement
saccadé. Graph remappé correct, feedback moyen 15.15 Hz. Le premier
feedback Tilt -0.680 rad était hors fenêtre et même hors limite
logicielle du driver; le dernier -0.353 rad est stable sur deux
échantillons espacés de six secondes, dans la tolérance de mesure du
banc (0.01 rad) et dans la plage driver. L'opérateur confirme que la
tête est équilibrée et ne retombe pas au débrayage. Ne pas élargir les
limites ni forcer une correction tant que la pose initiale n'est pas
expliquée; confirmer pose réellement disponible avant essais.

Diagnostic à l'arrêt : les deux AX-18A sont au repos, couple désactivé
par inactivité, feedback valide, pas de défaut de commande latched.
Tensions lues 9.1/9.2 V proches du seuil warning configuré de 9 V :
observer sous charge sans modifier le seuil. Tracker : 171 pertes
cumulées sur 172 sessions, dont 139 rechecks (136 globaux filtrés,
5 vides, compteurs de nature différente); 0 frame rejetée. Les
compteurs ne sont pas bornés à l'essai horizontal. Le follower
du snapshot est désactivé, compteurs de commande à zéro; impossible
de corréler directement ces snapshots aux mouvements précédents.
Reprendre des mesures simultanées, ne pas relâcher les filtres de
détection ou la sécurité avant de connaître la cause.

Correctif du probe : diagnostic_msgs level peut être un octet
Python sous Humble, int(b'\\x00') lève ValueError. Normaliser octet
unique ou entier 0..3; les valeurs invalides sont comptées sans
planter. Ajouter snapshots face_tracker au même rapport pour
corréler les deltas de pertes à ceux du follower. 14 tests Python
autonomes. Validation Humble à reprendre; aucun changement au
contrôle moteur, tracker ou SBE.
