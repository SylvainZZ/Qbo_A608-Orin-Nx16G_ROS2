# Qbo Vision — phase 2B.2 : régulation angulaire Pan & Tilt

23 décembre 2026 — branche feat/vision-tracking-reliability.
Prérequis 2B.1 validé sur Jetson; aucune reprise SBE, qbo_msgs,
Dynamixel, base, pilote, reconnaissance ou environnement.
La phase 2B.2 reste synthétique : ne pas démarrer les moteurs avant
2B.3 et validation explicite.

## Principe

Nouveau noyau C++ autonome face_head_motion.hpp, intégré à FaceFollower.
Entrées et stops de sûreté 2B.1 inchangés. Pour chaque observation
TRACKING valide, erreur de position angulaire :
- pan = -atan2(cx - principal_x, fx)
- tilt = atan2(cy - principal_y, fy)

Conventions précédentes préservées, centre de projection P utilisé au
lieu du milieu image, indépendant de la distance estimée. Le suivi
historique de statut (face_u/v en pixels et projection 3D approximative)
reste inchangé pour ne pas modifier le contrat SBE. L'image brute et P
ne constituent pas une nouvelle calibration optique; à vérifier en 2B.3.

Gains pan/tilt désormais dimensionnés en angles : Kp s^-1, Ki s^-2,
Kd sans unité (erreur rad, sortie rad/s). Les anciens 0.005 en pixels
ne sont pas réutilisables. Valeurs initiales conservatrices, non
optimisées sur robot : Kp 1.8, Ki 0 (intégrale optionnelle bornée à
0.2 rad*s, accumulation conditionnée par saturation), Kd 0.08,
filtre du premier ordre de la dérivée tau=0.12 s. Dérivée calculée sur
le dt source des observations effectivement traitées, pas le dt nominal.
Pas de commande si la sortie PD/PID voudrait partir contre l'erreur.
Pas de saut de dérivée sur acquisition ou après maintien.
PID de rotation base historique non modifié.

Chaque axe a sa propre hystérésis : entrée 0.045 rad (~2.58°),
sortie 0.025 rad (~1.43°). Un axe dans la zone morte émet un seul
maintien s'il possédait un goal; pas de commande répétitive. L'autre
axe peut continuer. En cas d'inversion de signe, maintien ponctuel,
réinitialisation puis reprise progressive sur une observation ultérieure
au prochain tick. Un maintien n'est PAS une vitesse zéro : driver AX
interprète zéro comme absence de nouvelle commande. Si les deux axes
émettent move/hold dans un tick, une seule JointState combinée est
publiée (pas de risque d'écrasement entre ces deux messages depth 1).

Consigne de position = dernière mesure + erreur angulaire,
bornes de commande conservatrices pan ±1.22 rad, tilt [-0.5, 0.3] rad;
limites physiques finales toujours gérées par Dynamixel. Pas de nouvelle
commande vers l'extérieur d'une butée; si déjà hors limite, retour
possible seulement dans la direction du domaine. Les maintiens utilisent
la position mesurée existante; le driver applique ses propres limites.
Pas de changement des bornes du firmware/driver.

Enveloppe vitesse de suivi : min 0.04 et max 0.8 rad/s, rampe
accélération 1.2 rad/s², décélération 1.8 rad/s², plafond anticipatif
sqrt(2 * decel * distance_angulaire_restante). La rampe porte uniquement
sur la vitesse de consigne, pas la vitesse mécanique mesurée. Si le
plafond de freinage devient incompatible avec la rampe normale, maintien
immédiat plutôt que l'envoi d'un goal trop rapide. Les maintiens sur
perte/inversion/centrage ne sont pas retardés pour respecter une rampe.
Ils utilisent head_hold_speed=0.2 rad/s comme en 2B.1. Une vraie
décélération mécanique doit être vérifiée sur le robot; le contrôleur
positionnel AX n'offre pas ici de commande d'accélération physique.

Cadence de suivi : maximum 15 Hz sur horloge monotone, uniquement à
réception de nouvelles observations acceptées; pas de replay d'une pose
ancienne par timer. La cadence réelle dépend de la cadence des images
(exemple 32 ms et cap 66.7 ms : un pas toutes les trois images, ~10.4 Hz).
Le dt de commande monotone limite la rampe; le dt source alimente la
dérivée et l'intégrale. Si l'un dépasse 0.2 s, ou si le dt source est
non croissant/trop petit à un tick, maintien puis nouvelle observation
fraîche exigée. Le watchdog 2B.1 reste prioritaire et indépendant;
une transition de sûreté/session peut bypasser la cadence de suivi.
Balayage désactivé par défaut; régulation du balayage et base hors 2B.2.

Diagnostics ajoutés : Head command rate Hz, Head control ticks,
Head rate limited observations, Head control gaps, Head control axis
holds, Head source dt s, Head command dt s, Pan/Tilt error rad,
Pan/Tilt requested speed (vitesse FOLLOW, zéro si hold/none, pas vitesse
matérielle), Pan/Tilt control. Mesures du dernier tick, réinitialisées
sur perte de session, compteurs cumulés. Aucun changement de message ROS.

## Validation locale

262 contrôles régression + 52 nouveaux = 314 contrôles autonomes C++
avec UBSan. Modèle positionnel idéal (aucune inertie, ni latence mécanique,
ni quantification réelle) à pas de 32 ms, cibles +0.5 / -0.25 rad :
erreurs finales 0.02349 / -0.02135 rad, vitesses maximales demandées
0.599 / 0.333 rad/s, 37 commandes d'axes, 2 maintiens, dernière commande
de mouvement à 1.92 s, pas de dépassement des cibles dans ce modèle.
Ce n'est pas une prédiction des temps réels de Qbo.
Syntaxe Python validée. Compilation et tests ROS complets sur Jetson
restent à exécuter. Ne pas utiliser les anciens gains unitaires en pixels.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association|timing|follower_contract|head_motion)$'
./test_face_head_motion
```

Banc isolé : domaine ROS temporaire 79, aucun moteur, tracker, caméra ou
SBE actif. Vérifier la liste de nodes vide avant lancement. Reprendre
les mêmes remaps 2B.1; overrides de test différents (0.4 et 0.5 s^-1
pour mesurer exactement les gains, plus faibles que les défauts YAML).
Le modèle synthétique garde des retours articulaires fixes et un centre
optique décalé à (290,210), différent du milieu de l'image 640x480.

Terminal A :
```bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
ros2 node list
ros2 run qbo_vision face_follower_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_follower.yaml \
  -p head_movement_enabled:=true -p base_rotation_enabled:=false \
  -p search_enabled:=false -p head_pan_kp:=0.4 -p head_tilt_kp:=0.5 \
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
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
python3 ~/qbo_ws/src/qbo_vision/tools/face_follower_ros_probe.py
ros2 topic echo /follower_audit/diagnostics --once
```

Attendus : 48 contrôles régression ROS puis 11 nouveaux contrôles
mouvement (59 total): centre optique, signes, montée vitesse, cadence,
maintien indépendant, hystérésis, réactivation, inversion,
maintien combiné, absence de répétition et arrêt final. Le rapport affiche
nombre commandes pan, première/max vitesse et min intervalle. Si une
assertion temporelle échoue, relever le résultat sans relâcher les
contraintes. Aucun mouvement physique dans le domaine de test.

## Validation Jetson — 23 décembre 2026

Six exécutables CTest réussis et 59/59 contrôles ROS (48 régression,
11 mouvement). Profil synthétique : huit commandes pan, première/max
0.080/0.218 rad/s, intervalle minimal 99.30 ms. Diagnostic final :
197 observations acceptées, 18 rejetées volontairement, 90 ticks,
92 observations limitées en cadence, zéro gap de contrôle, quatre
maintiens individuels, 19 maintiens comptabilisés, trois indisponibilités
de maintien dans les scénarios feedback invalide. Deux arrêts base
simulés. Axes idle, vitesses demandées nulles, aucune possession
d'actionneur, capacités désactivées. Gains d'essai 0.4/0.5 s^-1.
Phase 2B.2 validée logiciellement; pas de mesure mécanique.
Suite : [phase 2B.3](audit_vision_phase2b3.md).
