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
Bornes de suivi, pas des butées matérielles. Depuis le correctif
f2f0a60, les consignes de maintien sont bornées; la mesure réelle
peut toutefois sortir de cette fenêtre et le rapport le signale.
Vérifier la position de départ dans cette fenêtre. Ne pas modifier le couple,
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

## Mesures A1/A2 et B1/B2 — reprise corrective

Probe Humble corrigé : 14/14 tests Jetson. Mesures de 30 s,
455 retours articulaires chacune, âge médian 4.86–4.91 ms,
aucun timeout joint. A1 fixe : 816 TRACKING sur 816, 74/74
rechecks, 0 perte, 2 timeouts observation du follower sans
timeout tracker. A2 mobile, caméra immobile : 851/857 TRACKING,
72/74 rechecks, 2 pertes filtrées, 2 réacquisitions réservées.
B1 caméra mobile : 636/869 TRACKING (73.2 %), 50/56 rechecks,
6 pertes, 6 global_recheck_filtered, 3 réacquisitions réservées,
3 expirations, 9 maintiens follower, 0 timeout et 0 gap de contrôle
dans la fenêtre diagnostique; 228 messages Pan, aucun Tilt ni base.
Pan -0.276..+0.271 rad, max demandé 0.202 rad/s, mesuré 0.232 rad/s.
PASS contrat. B2 fixe après centrage : 847/847 TRACKING, 74/74,
0 perte, 27 messages (23 Pan, 4 Tilt), erreur Pan finale -0.005605
rad; opérateur confirme regard stable sans tremblement. FAIL contrat
avec 1 goal hors fenêtre, axe/valeur non conservés par ancien probe.
Tilt fin joint_limit et mesure -0.353 rad médiane, -0.358 min.
La commande de maintien sur mesure hors limite est une cause probable,
non prouvée par l'ancien rapport. Les valeurs de commandes observées et
les deltas diag peuvent différer car fenêtres non parfaitement alignées.

### Correction 1 : instrumentation YuNet uniquement

Un compteur par premier motif de rejet, séparé pour chaque appel
de recherche globale (yunet_search), confirmation globale de suivi
(yunet_recheck) et local (yunet_local, récupération + confirmation).
Clés *_calls, *_rows, *_accepted, *_rejected et *_reject_{layout,
dimensions,bounds,confidence,aspect_ratio,edge_margin,distance,
landmarks,other_geometry}. Une matrice vide compte un appel sans
ligne, une matrice invalide compte ses lignes rejetées layout.
Les appels qui lèvent une exception avant le retour du détecteur
ne sont pas comptés. Les compteurs de lignes ne sont pas ceux des
pertes de session : plusieurs rectangles peuvent être retournés.
Les motifs correspondent au premier prédicat échoué, pas à tous les
prédicats potentiellement faux. Aucun seuil, modèle, Haar, stratégie
de confirmation, association ou réservation modifié.

### Correction 2 : cohérence des consignes

Tous les maintiens (centrage, inversion, gap, perte, disable,
shutdown) sur axe possédé et feedback valide sont bornés aux mêmes
limites que les consignes de suivi. Position à l'intérieur inchangée,
sinon borne la plus proche, vitesse de maintien existante plafonnée
par head_max_speed. Pas de retour au neutre. Un maintien borné peut
néanmoins déplacer le servo vers cette borne : ce n'est pas un arrêt
matériel ni une garantie de précision après quantification du driver.
En cas de mesure à plus de 0.01 rad hors fenêtre, aucune nouvelle
commande autonome de suivi sur cet axe. Si l'axe était possédé, un
unique maintien à la borne est envoyé si feedback frais, puis
propriété libérée. Nécessite intervention surveillée si pose très
hors fenêtre; ne pas provoquer cette situation physiquement.
Balayage (désactivé sur le banc) borné également et n'envoie pas de
nouvelle commande sur un axe matériellement hors fenêtre.
Head holds clamped, Head hold max adjustment rad, Head feedback
outside tolerance ajoutés au diagnostic; WARN si suivi tête actif
et feedback hors tolérance. Pas de modification des limites YAML.
L'observateur conserve les anomalies outside_goals (axe, position,
vitesse, stamp et dernier feedback observé); le contrat reste strict
pour les commandes. La tolérance de mesure 0.01 rad n'étend pas le
domaine des consignes.

Validation locale : 7 exécutables C++ autonomes, 335 contrôles
(314 précédents + 11 limites + 10 compteurs YuNet), UBSan; 15 tests
Python. Le test ROS isolé étendu ajoute 6 contrôles (65 attendus).
Le code ROS/OpenCV n'est pas compilé ici : vérifier sur Jetson.
Reprendre d'abord le banc synthétique 2B.2 domaine 79 avec
configuration normale et gains de test décrits en 2B.2 (aucun driver
ni caméra actifs). Ensuite uniquement si concluant, redémarrer les
nodes physiques domaine 80 selon cette procédure, même profil.
Refaire B1 et B2; conserver les rapports JSON pour évaluer les
deltas yunet_recheck_reject_* et les maintiens bornés. Ne passer
aux essais verticaux qu'après analyse; aucun changement du SBE.

## Validation des correctifs B1/B2 sur Jetson — 23 décembre 2026

Référence testée f2f0a60 : 7/7 CTest, 15/15 tests Python et 65/65
vérifications ROS isolées (dont les 6 nouvelles limites). Aucun
changement d'environnement. Rapports physiques sur 30 s, domaine 80,
profil de banc inchangé :

| Mesure | B1 horizontal | B2 fixe |
|---|---:|---:|
| Observations TRACKING / total | 868/868 | 852/852 |
| Pertes (delta diagnostics) | 0 | 0 |
| Rechecks globaux réussis / appels | 74/74 | 75/75 |
| Lignes YuNet recheck rejetées / total | 3/77 | 0/77 |
| Messages tête observés | 285 | 5 |
| Commandes Pan / Tilt | 285 / 6 | 5 / 0 |
| Messages base | 0 | 0 |
| Feedback médian / max (ms) | 4.948 / 6.549 | 4.900 / 6.936 |
| Amplitude Pan mesurée (rad) | 0.352816 | 0.005113 |
| Amplitude Tilt mesurée (rad) | 0.020453 | 0.015340 |
| Consignes hors limites | 0 | 0 |
| Feedback hors fenêtre tolérée | 0 | 5 |
| Contrat observé | PASS | FAIL (feedback Tilt) |

En B1, les trois lignes rejetées sont classées dimensions; les 74
confirmations ont réussi malgré ces lignes supplémentaires. Aucun
seuil à modifier. Les pertes sont passées de 6 à 0, mais les
trajectoires et amplitudes diffèrent des essais précédents; ce gain
ne peut pas être attribué à l'instrumentation qui ne change pas la
détection. Un maintien borné est observé dans le delta diagnostique
B1 (ajustement 0.002816 rad); aucune consigne hors limites dans les
deux rapports. B2 : 5 messages au lieu de 27, Pan 0.29° d'amplitude
au lieu de 3.81° (un pas angulaire environ). Regard précédemment
confirmé stable sans tremblement par l'opérateur. Tremblements
légers lors des déplacements horizontaux encore signalés.
B1 vitesse Pan demandée médiane/max 0.08235/0.16727 rad/s,
mesurée médiane/max 0.04650/0.13949; intervalle commande médian
85.99 ms. Deux gaps de contrôle dans chacun des deux snapshots
de fenêtre, sans perte de session. Les agrégats ne permettent pas
d'établir la cause de la saccade ni sa chronologie précise.

B2 : Tilt min -0.363042, médiane -0.357929, max -0.347702 rad;
5 échantillons dépassent la limite tolérée -0.36 rad (-0.35 - 0.01).
Le dépassement extrême de cette tolérance est 0.00304 rad (0.17°),
dans la plage normale du driver (-30°..+20°). Il ne s'agit pas d'une
consigne hors limites; aucune commande Tilt observée dans B2.
Les deux servos terminent couple désactivé par inactivité.
Une dérive mécanique au débrayage est une hypothèse non démontrée.
Conserver les bornes et la tolérance. Pas de PASS global forcé.
Validation horizontale fonctionnelle acquise, réserve physique
Tilt et fluidité en mouvement à traiter; pas de reprise B1/B2
nécessaire avant l'essai vertical supervisé.

Montage signalé : caméra décalée de 34 mm latéralement (à droite
face au robot). Pour axes parallèles et cible dans l'axe de la tête,
écart angulaire théorique atan(0.034/d), 1.95° à 1 m et 1.62°
à 1.20 m; comparable à l'hystérésis 1.43–2.58°. Le centrage
optique ne garantit pas le centrage du regard mécanique. Un
décalage fixe ne prouve pas une cause de tremblements. Prévoir
ultérieurement une compensation géométrique configurable, après
mesure de la pose complète de la caméra dans le repère tête et
validation des deux axes. Ne pas modifier le centre optique
intrinsèque de la calibration pour compenser une translation.
Les faibles vitesses, quantification, frottements, variations
de cible et maintiens/freinages sont des hypothèses à examiner
après les essais verticaux et combinés; aucun retuning ici.

## Repositionnement supervisé et essai vertical unique C

Documentation uniquement; pas de recompilation ni de reprise des
tests logiciels ou B1/B2 pour ce protocole. Domaine 80, cinq shells
préparés comme ci-dessus. Arrêter tout ancien follower et tout autre
contrôleur physique. Vérifier le port, le graphe et le préfixe
usb_cam avant démarrage. Respecter les précautions du banc (socle,
débattement libre, surveillance, coupure physique possible).

1. Démarrer uniquement le driver Dynamixel (terminal 3, mêmes
   arguments et remaps ci-dessus). Le follower reste arrêté.
   Vérifier diagnostics OK (idle accepté), feedback des deux
   joints, Pan dans ±0.70, Tilt dans la plage normale du driver
   [-30°,20°]. Si erreur, feedback absent, position incohérente,
   blocage mécanique ou tension warning, arrêter et analyser.
2. Terminal 5 : vérifier `ros2 topic info /vision_bench/cmd_joints -v`
   (aucun publisher, seul qbo_dynamixel abonné), puis lire
   `ros2 topic echo /vision_bench/joint_states --once`.
   Consigne manuelle unique sur Tilt uniquement, à -0.05 rad
   (milieu de [-0.35,0.25]), vitesse 0.12 rad/s, dans les limites
   existantes. Si déjà proche du milieu, pas de commande nécessaire.
   Le driver accepte un JointState partiel avec nom, angle et
   vitesse positive; il ne nécessite pas de stamp pour cette
   commande manuelle. Le retour position est indispensable car
   la publication n'est pas un acquittement matériel.

```bash
ros2 topic pub --once /vision_bench/cmd_joints sensor_msgs/msg/JointState \
  "{name: ['head_tilt_joint'], position: [-0.05], velocity: [0.12]}"
sleep 4
ros2 topic echo /vision_bench/joint_states --once
```

   Le couple peut se réactiver sur cette commande. Ne pas maintenir
   la tête à la main en mouvement. Attendre la convergence autour de
   -0.05 rad (+/-0.03), vérifier position stable et diagnostics,
   sans répétition automatique si échec; Pan doit rester dans sa
   fenêtre. Les limites de banc ne sont pas modifiées. Cette
   commande est un repositionnement manuel distinct du follower,
   hors fenêtre de collecte du probe.
3. Démarrer caméra (terminal 1), tracker (2), follower (4), avec
   les mêmes commandes que ci-dessus. Le follower démarre désactivé.
   Vérifier le graphe : seul follower publiant cmd_joints, seul
   driver abonné; cmd_vel sans abonné actionneur. Vérifier à
   nouveau feedback frais dans le banc, Tilt proche du milieu
   (si dérive, revenir à l'étape 1 après arrêt du follower,
   ne pas envoyer de consigne manuelle concurrente).
4. Opérateur à 1–1.2 m, visage au niveau et dans l'axe du regard
   initial (ajuster sa propre hauteur, pas la tête à la main).
   Activer tête seule via service, attendre centrage et vérifier
   que le Tilt conserve une marge, idéalement [-0.20,0.10] rad.
   Sinon ajuster hauteur du visage; si position hors fenêtre,
   désactiver et ne pas lancer le probe.

```bash
ros2 service call /qbo_face_following/set_follower_status \
  qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: true, enable_base_rotation: false}"
ros2 topic echo /vision_bench/joint_states --once
python3 ~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py \
  --mode tracking --seconds 30 > ~/qbo_head_2b3_C_vertical.json
```

   0–5 s immobile; 5–10 s monter lentement le visage de 10–15 cm;
   10–20 s descendre lentement en passant par le centre jusqu'à
   10–15 cm sous la hauteur initiale; 20–25 s revenir au centre;
   25–30 s immobile. Distance et position latérale constantes,
   visage entièrement visible; ne pas chercher les butées.
   Observer direction, continuité et stabilité finale. Arrêter
   immédiatement si mouvement anormal ou défaut. Le probe vérifie
   les limites et la présence de suivi, mais pas la direction ni
   la fluidité physique; examiner aussi les statistiques Tilt
   (commandes non nulles, variation réelle) et Pan (secondaire).

```bash
ros2 service call /qbo_face_following/set_follower_status \
  qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: false, enable_base_rotation: false}"
ros2 topic echo /vision_bench/joint_states --once
```

5. Arrêter les nodes proprement. Retour attendu : rapport JSON C,
   positions avant/après repositionnement, ressenti montée/descente,
   stabilité finale. Aucun autre essai requis avant analyse.
   Ce protocole reste à valider physiquement; pas de résultat
   simulé présenté comme matériel. SBE et environnements inchangés.

## Validation du repositionnement et du suivi vertical C sur Jetson

Repositionnement manuel : Pan 0.132945 rad inchangé, Tilt
-0.311909 -> -0.061359 rad pour consigne -0.05 rad, vitesse 0.12.
Écart résiduel 0.011359 rad (0.65°), dans le critère choisi.
Après environ 102 s, Pan inchangé, Tilt -0.066473 rad (un pas
supplémentaire); tête équilibrée. Graphe de repositionnement :
aucun autre publisher, driver seul abonné. Graphe de suivi :
follower seul publisher, driver seul abonné; cmd_vel sans abonné.
Après activation, la position relevée du Tilt est -0.347702 rad,
près de la limite basse du banc. Après désactivation, Pan
0.122718, Tilt -0.357929 rad (dans la tolérance de mesure).
Ne pas confondre ces relevés ponctuels avant/après avec les
échantillons du rapport C.

Rapport qbo_head_2b3_C_vertical.json : second essai de l'opérateur,
30 s, distance 1.50 m, déplacement vertical indiqué 40 cm
(amplitude totale ou par côté non précisée). Premier essai non
enregistré ici, impression de débattement réduit confirmée par
les bornes du banc, sans changement des limites nominales.
C : PASS du contrat, 851/854 observations en TRACKING (99.65%),
1 SEARCH, 2 CANDIDATE. 74/74 confirmations globales; 15 rectangles
supplémentaires rejetés pour dimensions (89 lignes, 74 acceptées).
1 perte KCF et 1 réacquisition réservée; 3 échecs update, 2
récupérations réussies. Aucun nouveau timeout observation/joint,
aucun gap de contrôle, aucun rejet de frame dans le delta de
diagnostics. 454 retours articulaires, âge médian/max 4.822/8.048
ms, gap max 97.30 ms. 122 messages tête, 106 commandes Tilt,
23 Pan (certaines combinées); 0 base, outside_goals vide, errors
vide. Vitesse médiane/max Tilt demandée 0.07560/0.23399 rad/s,
max mesurée 0.23248; intervalle médian de commande 85.75 ms.
Pan min/max -0.071586/+0.040906 rad (6.45° d'amplitude);
Tilt -0.352816/-0.127832 rad (12.89°), dans la fenêtre avec
tolérance de mesure. Diagnostic final Tilt joint_limit, erreur
-0.061802 rad, vitesse demandée 0; confirme inhibition à la borne,
pas une impossibilité mécanique. Le Pan finit en mouvement avec
diagnostic High position error (23 pas, seuil 20), sans défaut
latched ni erreur de commande, feedback valide; Tilt OK. Tensions
9.1/9.2 V. Les snapshots ne constituent pas une trace temporelle
continue ni une preuve de bonne convergence en tout instant.

Opérateur : légers tremblements en mouvement comparables à ceux
du Pan. Le décalage latéral caméra n'explique probablement pas
seul les saccades des deux axes. Pistes : faible vitesse,
quantification, frottement/jeu, variations de la consigne,
freinages et reprises. Ne pas modifier gains ou limites avant
le combiné. Suivi vertical fonctionnel validé dans la plage
observée, débattement total et fluidité non validés. Réserve B2
sur feedback Tilt au-delà de tolérance maintenue; pas de reprise
des essais précédents demandée.

## Essai combiné Pan/Tilt D — 30 secondes, une seule acquisition

Documentation seule après C; mêmes versions et profil physique,
domaine 80, pas de nouveau test unitaire ou compilation. SBE,
base, balayage et debug image restent désactivés. Préparer les
cinq terminaux et vérifier dégagement, port, préfixe et graphe
selon la préparation initiale. En cas de redémarrage, driver
seul d'abord (terminal 3, mêmes arguments). Suivre la procédure
de repositionnement Tilt ci-dessus si celui-ci est près de la
borne ou loin de -0.05 rad (ex. dernier relevé -0.357929).
Position Pan initiale attendue dans +/-0.30 rad; ne pas lancer
de commande manuelle concurrente avec le follower. Si erreur,
feedback absent ou position réelle hors limites nominales,
ne pas poursuivre. Si repositionnement nécessaire, vérifier
l'absence de publisher concurrent et envoyer uniquement Tilt
-0.05 rad à 0.12 rad/s, puis vérifier convergence; pas de
répétition automatique ni de modification des limites.

Démarrer les terminaux 1 (caméra), 2 (tracker), 4 (follower
désactivé initialement), mêmes commandes de cette documentation.
Terminal 5 : vérifier feedback et graphe; cmd_joints a exactement
un publisher follower et un subscriber driver, cmd_vel aucun
subscriber. Ajuster sa propre position assise / hauteur face
au regard, à 1.50 m (sans déplacer la tête à la main). Activer
le suivi tête seule avec service suivant :

```bash
ros2 service call /qbo_face_following/set_follower_status \
  qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: true, enable_base_rotation: false}"
ros2 topic echo /vision_bench/joint_states --once
```

Attendre stabilisation. La position de départ est importante :
Pan entre -0.30 et +0.30 rad, Tilt entre -0.15 et +0.05 rad
(cible proche de -0.05). Le Tilt a ainsi au moins 0.20 rad de
marge vers les bornes, pour un déplacement de visage de 15 cm
à 1.50 m (environ 0.10 rad par axe). Si non, ajuster la hauteur
ou position latérale de l'opérateur sans forcer le robot.
Si impossibilité de centrer ou dérive hors fenêtre, désactiver
et transmettre le retour, ne pas acquérir en butée.

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py \
  --mode tracking --seconds 30 > ~/qbo_head_2b3_D_combined.json
```

Position centrale initiale = référence du visage. Garder la
distance constante, visage vers caméra, mouvements lents :
0–5 s immobile; 5–10 s en diagonale haut/gauche (+15 cm de
hauteur, 15 cm latéralement); 10–20 s traverser lentement le
centre vers bas/droite (-15 cm de hauteur, 15 cm côté opposé);
20–25 s retour au centre initial; 25–30 s immobile. Gauche et
droite du point de vue de l'opérateur face au robot. Ne pas
chercher les butées et interrompre si mouvement incorrect ou
défaut. Observer simultanéité apparente des axes, tremblements,
inversion et arrêt. Le rapport passif valide le contrat, pas
la coordination ou la fluidité en soi. Examiner commandes et
amplitudes des deux axes, messages combinés par différence
des compteurs, pertes tracker et holds, erreurs et diagnostics
driver. Pas de preuve de simultanéité matérielle à partir de
ces agrégats seuls.

```bash
ros2 service call /qbo_face_following/set_follower_status \
  qbo_msgs/srv/SetFollowerStatus \
  "{enable_head_movement: false, enable_base_rotation: false}"
```

Arrêter proprement les nodes. Retour attendu : position de
départ après centrage, rapport JSON D, ressenti montée/descente,
droite/gauche, inversion et stabilité finale. Ne pas répéter
automatiquement. Résultat physique D en attente. L'optimisation
ultérieure de fluidité se fera pour les deux axes ensemble.

## Résultat D et clôture fonctionnelle 2B.3 — 23 décembre 2026

Référence d2e9266. Opérateur : Qbo au sol (et non sur un socle
surélevé), distance ~1.1 m, mouvement combiné visuellement propre.
Repositionnement supervisé Tilt -0.357929 -> -0.071586 rad
(consigne -0.05, vitesse 0.12), Pan 0.122718 -> 0.112492
(2 pas mesurés, sans commande Pan). Feedback après démarrage
-0.061359 rad Tilt, mais après activation le Tilt revient
à -0.357929, près de la borne haute du banc. Le positionnement
initial de l'opérateur était difficile à cause du robot au sol.

Rapport D (30 s) : 818/818 observations en TRACKING, 0 perte,
70/73 confirmations globales, 3/3 locales après global vide.
Deux lignes rejetées dimensions n'ont pas empêché une
confirmation. 455 feedbacks, âge médian/max 4.885/8.462 ms.
179 messages tête (169 Pan, 58 Tilt, donc 48 combinés,
121 Pan seul, 10 Tilt seul). Amplitudes 0.536893 rad Pan
et 0.184078 rad Tilt. Vitesse médiane/max demandée Pan
0.082722/0.195212, Tilt 0.064039/0.30 rad/s. Aucune
commande base ni hors limites. Trois mesures Tilt hors
fenêtre tolérée, min -0.368155 rad; contrat FAIL sur ce
seul motif (pas de commande illégale). Delta diagnostics :
4 timeouts observation follower, 3 gaps de contrôle, 7 holds,
aucun nouveau timeout joint/tracker. 100% TRACKING sur
messages reçus ne prouve pas une continuité temporelle
sans interruption. Intervalle médian de messages 92.10 ms,
min 1.10 ms (arrivée, pas nécessairement publication).
Pan OK, Tilt WARN high position error (-23 pas, seuil 20)
au snapshot final en mouvement, sans erreur commande ni
défaut latched. Tensions 9.1/9.2 V.

Clôture 2B.3 fonctionnelle (Pan, Tilt, combinaison, regard fixe,
bornage), avec réserves explicites : limites du banc vertical
mal adaptées au robot au sol, feedback proche/hors tolérance,
fluidité à basse vitesse et interruptions temporelles. Ne pas
répéter A/B/C/D. Phase 2B.4 dédiée à ces points, pas de fusion
de branche à ce stade. Aucune modification du SBE ni des
environnements. Voir audit_vision_phase2b4.md.
