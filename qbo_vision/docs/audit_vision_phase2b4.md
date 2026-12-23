# Qbo Vision — 2B.4A : fenêtre verticale et acquisition de fluidité

23 décembre 2026, feat/vision-tracking-reliability. Prérequis :
2B.3 validée fonctionnellement avec réserves (voir son audit).
Aucune reprise des essais A/B/C/D. Ne pas toucher au SBE,
aux environnements ou au driver Dynamixel. Pas de changement
de gains, de vitesse, de filtre ou de générateur de consignes
dans cette première étape : la comparaison doit isoler les
effets de fenêtre et instrumenter le comportement existant.

## Adaptation du banc

Le robot est au sol. À 1.1 m, l'opérateur doit fortement
s'abaisser pour respecter le Tilt -0.35 rad. Ajouter un profil
indépendant config/face_follower_fluidity_bench.yaml,
identique à celui 2B.3 à l'exception de head_tilt_min_rad:
-0.48 rad (-27.50°, contre -20.05°). Limite haute +0.25,
Pan ±0.70, vitesse 0.30 rad/s, marge nominale de 0.0436 rad
avec la limite driver -30°. Les profils antérieurs et la
configuration normale restent inchangés. Vérifier la marge
mécanique réelle et les câbles avant essai; si doute, ne pas
utiliser la fenêtre élargie. Ne pas modifier limites physiques
ou neutres, ne pas essayer de joindre les butées.

Le probe accepte --profile chemin YAML (PyYAML déjà disponible
dans l'environnement ROS), vérifie l'enveloppe (plafond
indépendant Pan ±0.70, Tilt [-0.48,0.25], vitesse <=0.30).
Les valeurs des cinq paramètres bornes/vitesse sont publiées
par le diagnostic follower en lecture seule. La collecte
avec profil explicite échoue si diagnostic absent ou différent,
avant acquisition ou au snapshot final. Le mode historique
sans profil conserve exactement l'ancienne enveloppe, mais
ne vérifie pas les paramètres actifs (compatibilité). La
tolérance de feedback reste 0.01 rad; consignes strictes.
Ne pas confondre élargissement de la plage de test avec
validation rétroactive de B2/D.

## Analyse du générateur de consignes

AxisMotion calcule goal = clamp(position mesurée + erreur
optique) et régule la vitesse par PID, rampe et distance de
freinage. Chaque nouvelle observation admissible à cadence
limitée peut changer ce goal. Au centrage, inversion, gap
ou freinage non réalisable dans l'enveloppe, maintien ponctuel
puis réinitialisation de l'état. La diminution de vitesse
proportionnelle n'est donc pas à elle seule une garantie
de mouvement continu. Une variation des mesures asynchrones
caméra / servo, un changement de goal, un freinage/reprise
ou un timeout peuvent produire une transition visible.
Ne pas supprimer les maintiens nécessaires, ni repousser
un watchdog pour obtenir des courbes plus lisses.

Driver actuel : tick position 300°/1024 = 0.005113 rad;
quantification vitesse 0.111 rpm = 0.011624 rad/s, registre
entier arrondi vers le bas et borné à au moins 1. Une consigne
0.04 rad/s devient 3 unités (~0.03487 rad/s), 0.08 devient 6
(~0.06974). La vitesse réelle sous charge peut différer.
L'intervalle de réception des messages n'est pas forcément
l'intervalle de publication. Les rapports 2B.3 agrégés ne
distinguent pas saccade de position, changement de vitesse,
hold et délai; ne pas en déduire une cause unique.
Aucun réglage empirique des gains sans trace.

## Acquisition ciblée

Le probe passif ajoute --trace, bornée à 20000 lignes par
flux (pertes signalées, trace.complete indique la complétude).
Temps monotone relatif commun et timestamp ROS, âge des
messages, positions/vitesses mesurées (signées), consignes
avec dernier feedback reçu, état et centre normalisé de
l'observation, aucun visage/image/landmark/identité/track ID.
Enregistre les intervalles horodatés de commandes distincts
de ceux d'arrivée, et le nombre de commandes combinées.
Les traces ne constituent pas une capture synchrone du bus,
ni un acquittement du driver; elles ne donnent pas la raison
exacte d'un maintien individuel. Ne pas publier les rapports
privés bruts dans Git. START/END imprimés sur stderr même
avec redirection JSON; commencer le mouvement à START.

Validation locale : 7 exécutables C++ autonomes (335 contrôles
UBSan), 19 tests Python (15 + 4 profil/trace). Build ROS complet
non exécuté ici, à compiler sur Jetson. Régression ROS précédente
65 checks, pas de modification de logique de commande;
ne pas reprendre les rapports physiques antérieurs.

## Prochain essai unique E — 40 s, uniquement après accord de l'opérateur

Mettre à jour, recompiler qbo_vision (seul), exécuter les tests
C++ et Python comme 2B.3. Reprendre préparation sûre du banc
dans audit_vision_phase2b3.md (domaine 80, cinq terminaux,
mêmes commandes caméra, tracker, driver limité à 0.30,
base/scan/SBE désactivés). Position de départ : si besoin,
recentrer le Tilt avec la procédure manuelle validée et sans
follower actif. Ne pas aller vers une butée à la main. Terminal
4 uniquement, changer le fichier de paramètres :

```bash
ros2 run qbo_vision face_follower_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_follower_fluidity_bench.yaml \
  -r /cmd_joints:=/vision_bench/cmd_joints \
  -r /joint_states:=/vision_bench/joint_states \
  -r /qbo_arduqbo/base_ctrl/cmd_vel:=/vision_bench/cmd_vel
```

Vérifier graphe, diagnostic driver et feedback frais. Opérateur
assis ou accroupi à distance confortable ~1.5 m, ne pas se
forcer à une posture inconfortable. Activer tête seule via
set_follower_status, attendre centrage. Pan idéalement ±0.30,
Tilt entre -0.30 et +0.05 rad pour marge haute d'au moins
0.18 rad. Si impossible, désactiver et transmettre positions
(et hauteur approximative caméra/visage, distance); ne pas
tester en butée et ne pas augmenter davantage les limites.

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py \
  --profile ~/qbo_ws/src/qbo_vision/config/face_follower_fluidity_bench.yaml \
  --trace --mode tracking --seconds 40 > ~/qbo_head_2b4_E_baseline.json
```

À START : 0–5 s immobile; 5–15 s Pan seulement (10–15 cm
à gauche puis retour au centre, lentement); 15–25 s Tilt
seulement (10–15 cm haut puis retour, lentement);
25–35 s diagonale bas/droite puis retour, lentement;
35–40 s immobile. Distance constante, ne pas chercher les
butées; en cas d'erreur, bruit, saccade importante ou
mouvement inattendu, interrompre et mettre en sécurité.
Désactiver tête/base dès END, arrêter les nodes. Transmettre
JSON, position initiale après centrage, ressenti et distance.
Un seul rapport suffira à guider la phase de modification
du générateur de consignes; aucune validation de fluidité
nouvelle n'est revendiquée avant cet essai.

## Résultat E et validation 2B.4A — 23 décembre 2026

Référence 6709a06. Jetson : 7/7 exécutables C++ et 19/19 tests
Python confirmés par l'opérateur. Acquisition passive 40.003 s,
trace complète, aucune perte interne. 851 observations TRACKING
(21.27 Hz), aucune perte de suivi, 96/96 rechecks globaux réussis.
606 feedbacks (~15.15 Hz), âge médian/max 4.877/8.118 ms.
264 messages tête (205 Pan, 176 Tilt, 117 combinés), aucune
commande base, aucune consigne hors enveloppe, aucun feedback
hors tolérance, aucun défaut de contrat. Diagnostics finaux OK.
Pan mesuré [-0.352816, 0.143172] et Tilt [-0.398835,-0.199418]
rad; nouvelle fenêtre effectivement utilisée, sans clamp. Première
mesure dans la trace : Pan -0.046019 et Tilt -0.286343 rad,
déjà en mouvement sur Pan; ce n'est pas une pose initiale stabilisée.
Vitesse demandée médiane/max Pan 0.147249/0.207116 et Tilt
0.079162/0.15 rad/s. Consigne âge médian ~1.76 ms; observations
âge médian/max ~71.86/121.70 ms. Ces mesures ne sont pas un
temps de réponse physique complet.

16 gaps de contrôle supplémentaires, 19 messages de maintien,
24 maintiens d'axes; zéro nouveau timeout observation/feedback.
11 intervalles d'arrivée observation >200 ms et 5 intervalles
source >200 ms. Plusieurs maintiens coïncident avec des gaps;
ils peuvent aussi correspondre au centrage, à l'inversion ou
au freinage. Cause exacte de chaque saccade non démontrée.
Callback tracker ~24.55 ms, KCF ~20.98 ms, YuNet global ~27.90 ms
(moyennes du snapshot). Intervalle de consigne médian 83.74 ms
sur stamps, minimum 66.74 ms. Échantillonnage et vitesse
quantifiée des AX limitent l'interprétation mécanique.
L'enregistrement se termine en suivi actif et ne prouve pas un
centrage final stable. Opérateur : tremblements légers persistants,
réactivité importante. La phase 2B.4A est validée comme mesure
de référence, pas comme validation de fluidité. Pas de nouvelle
acquisition E. Rapports privés non ajoutés au dépôt.

## 2B.4B — candidat fluidité et réactivité

Les trois changements sont activés exclusivement par le paramètre
de démarrage read-only head_fluidity_enabled (défaut false), dans
config/face_follower_fluidity_candidate.yaml. Profil E original
et configuration normale inchangés. Aucun changement de gains,
bornes, seuils d'âge/timeout, hystérésis, cadence 15 Hz ou vitesse
0.30 rad/s sur le banc. Aucun changement du tracker, driver,
SBE, interfaces ROS ou environnement.

1. Distinguer gaps de frames et gaps de ticks de commande.
   Chaque observation valide, y compris rate-limited, actualise
   le repère du flux. Discontinuité réelle source ou arrivée >0.20 s
   (ou non-monotone) : maintien ponctuel immédiat, remise à zéro,
   puis observation fraîche nécessaire. Les leases existants
   restent prioritaires. Si flux continu mais intervalle de tick
   >2 périodes nominales (ou seuil de gap si inférieur), rebaser
   dérivée, ne pas intégrer la pause, borner la rampe à une période
   nominale. Pas de rattrapage, extrapolation ni commande timer
   avec observation cachée. Les gaps réels ne sont pas masqués.
2. Dérivée filtrée comme auparavant en cadence régulière.
   Contribution opposée au mouvement limitée à 50 % de P;
   le freinage lié à l'enveloppe, le centrage, les inversions et
   les limites gardent priorité. Pas de changement du terme D
   accélérant; rampes et vitesses bornées comme avant.
3. Stabilisation de petite correction à proximité de la cible
   (erreur <=2*seuil d'entrée) : garder le dernier goal seulement
   si la nouvelle consigne l'éloigne de moins d'un tick AX
   (~0.005113 rad), et qu'il reste plus de deux ticks en avant
   de la position mesurée. Jamais de retard pour une consigne
   plus proche, une grande correction, une inversion/centrage.
   Les vitesses restent recalculées, publications maintenues;
   aucun filtrage du feedback ni changement du timeout moteur.

Diagnostics supplémentaires : head_fluidity_enabled, Head timing
rebases, Head stabilized goals, Head derivative limited, Head ramp
dt s. Les trois derniers compteurs de correction (rebases, goals
et derivative) sont cumulatifs, les deux derniers par axe pour
les moves effectivement calculés. Head control gaps indique les
barrières de timing, Head control axis holds les maintiens publiés.
Le probe exige le mode actif true pour le profil candidat, en plus
des limites/vitesse, avant/après acquisition (pas une vérification
exhaustive de tous les paramètres). Les snapshots ne coïncident
pas exactement avec les limites de la trace.

Validation locale : 7 exécutables C++ autonomes (355 contrôles,
dont 20 nouveaux dans head_motion, UBSan), 20 tests Python.
Le probe ROS ajoute 6 contrôles (71 au total avec --fluidity)
et doit être exécuté sur Humble; non exécuté hors Jetson.
L'optimisation est une hypothèse à vérifier physiquement,
pas une démonstration de réduction de tremblements. Les gaps
réels >200 ms resteront cause possible de pause.

### Compilation et test logiciel (aucun mouvement réel)

Arrêter tous les nodes du banc. Shell hors venv :

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only origin feat/vision-tracking-reliability
source /opt/ros/humble/setup.bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd ~/qbo_ws/build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association|timing|follower_contract|head_motion|detection_stats)$'
cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p 'test_face_head_physical_probe.py' -v
```

Domaine 79 : aucun driver, aucune caméra, aucun tracker réel.
Terminal A :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
ros2 node list
ros2 run qbo_vision face_follower_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_follower.yaml \
  -p head_movement_enabled:=true -p base_rotation_enabled:=false \
  -p search_enabled:=false -p head_pan_kp:=0.4 -p head_tilt_kp:=0.5 \
  -p head_fluidity_enabled:=true \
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
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
python3 ~/qbo_ws/src/qbo_vision/tools/face_follower_ros_probe.py --fluidity
```

Attendu 71 checks. Arrêter A (Ctrl+C). En cas d'échec, ne pas
passer au banc physique; transmettre le résultat.

### Essai physique unique E candidat — 40 secondes

Même protocole, distance et hauteur que E référence (si possible
position opérateur confortable), pas de répétition automatique.
Domaine 80, cinq terminaux, procédure sûre du banc ci-dessus et
audit_vision_phase2b3.md. Terminal 4 : remplacer uniquement le
profil baseline par face_follower_fluidity_candidate.yaml.
Vérifier diagnostics, graphe sans base, marges de position et
head_fluidity_enabled true avant activation tête seule.
Après START, mêmes phases 0–5, 5–15, 15–25, 25–35, 35–40 s.
Acquisition :

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py \
  --profile ~/qbo_ws/src/qbo_vision/config/face_follower_fluidity_candidate.yaml \
  --trace --mode tracking --seconds 40 > ~/qbo_head_2b4_E_candidate.json
```

Désactiver tête/base dès END, vérifier arrêt réel et arrêter les
nodes. Comparer à E à durée et protocole similaires, en tenant
compte des gaps réels et des mouvements opérateur non mesurés :
rebases/holds/gaps, maintien de la vitesse et cadence, amplitude,
temps de reprise visible, stabilité et ressenti. Pas de CAD ou
mesure de latence mécanique indirectement déduite des stamps.
Rapport candidat et appréciation de l'opérateur attendus avant
activation du nouveau comportement dans la configuration normale.

## Résultat E candidat et validation 2B.4B — 23 décembre 2026

Référence 1526ea8. Jetson : 7/7 C++, 20/20 Python, 71/71 ROS,
confirmés. Rapport candidat 40.037 s, complet : 909 observations
TRACKING vs 851, aucune perte ni nouveau timeout observation/joint.
98/98 confirmations globales, 606 feedbacks. 399 messages tête
vs 264 (301 Pan, 304 Tilt, 206 combinés), aucune commande base,
aucune violation de l'enveloppe de consignes/positions. Pan
[-0.470421,0.240324] rad, Tilt [-0.439741,-0.040906] rad.
Gaps de contrôle 16 -> 0; holds 19 -> 12 (-37 %);
holds individuels 24 -> 13 (-46 %). 17 rebases, 80 goals
stabilisés, 1 limitation dérivée durant le snapshot. Le flux
caméra était aussi plus régulier : 11 -> 0 gaps d'arrivée
>200 ms, 5 -> 0 gaps source. Ne pas attribuer toute l'amélioration
à la loi de commande. Âge observation médian 71.86 ->70.19 ms,
intervalle de commande médian sur stamps 83.74 ->82.73 ms.
Amplitude Pan 0.49599 ->0.71074 rad, Tilt 0.19942 ->0.39884 rad.
Opérateur : mieux visuellement; perte du suivi lors de mouvements
rapides en dehors de l'enregistrement. Pas de preuve de latence
mécanique ni de centrage final (toujours en mouvement au snapshot).

Pan WARN final High position error -29 ticks (~0.148 rad);
Moving true, aucun défaut de commande/registre. Tilt OK (-17
ticks), tensions 9.1/9.2 V, températures 35/34 °C. Maxima
consignes Pan 0.30, Tilt 0.18412 rad/s; retours 0.37196 et
0.32547 rad/s, 7/2 échantillons >0.30. Le driver utilise la
même unité 0.111 rpm/count en lecture et écriture; la consigne
est arrondie vers le bas (0.30 -> 25 counts), sans preuve
d'une erreur d'unité. Analyse par déplacement/temps sur
fenêtres non chevauchantes 200–350 ms : max Pan/Tilt
0.29712/0.15760 rad/s (161 fenêtres par axe), aucun maximum
moyen >0.30. Référence 0.19015/0.11405. Ces fenêtres lissent
les pointes et ne prouvent pas qu'aucun dépassement instantané
n'a eu lieu. 16 consignes Pan >=95 % du plafond et aucune
Tilt; 54 feedbacks Tilt à <=0.05 rad d'une borne (Pan 0).
La proximité d'une limite peut également expliquer un
décrochage vertical; ne pas augmenter la fenêtre.

Validation 2B.4B de la fluidité fonctionnelle avec réserves
sur suivi rapide, warning Pan en mouvement et vitesses
instantanées remontées. Conservation du profil candidat.
Voir [2B.4C](audit_vision_phase2b4c.md). Aucun changement
production ou merge avant décision.
