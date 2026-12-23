# Qbo Vision — phase 2A.2, stabilité temporelle du suivi

23 décembre 2026. Branche feat/vision-tracking-reliability.
Prérequis 2A.1 : overlay usb_cam officiel #338 validé sur le Jetson;
âge médian ~49 ms, tracker ~24 Hz, perte caméra diagnostiquée et reprise OK.
Aucun changement des messages, du follower, du SBE, des environnements,
des modèles ou du pilote depuis cette validation.

## Changements

- Kalman à vitesse constante indépendante sur X/Y (px, px/s), matrice
  et bruit de processus recalculés d'après le delta des stamps source.
  Covariance Joseph; paramètres initiaux sigma mesure 4 px et sigma
  accélération 300 px/s², à ajuster après mesure réelle.
- Géométrie brute KCF/détecteur distincte de la géométrie filtrée publiée.
  Rectangle, centre, taille et distance estimée utilisent le rectangle
  filtré cohérent; retard du centre borné à 25 % de la dimension brute
  (puis bornage image). Un point rouge représente ce centre sur le debug,
  rectangle vert filtré, gris brut. Les landmarks restent des mesures
  YuNet de l'image actuelle, non lissées et non translatées; l'ancien
  reconnaisseur reste désactivé jusqu'à phase 3, contrat à revoir alors.
- Lissage de taille indépendant de FPS : alpha nominal 0,35 à 25 Hz,
  alpha effectif 1-(1-alpha)^(dt/0,04); 0 et 1 désactivent le lissage.
  Aucun Kalman prédictif seul publié quand mesure invalide.
- KCF update sur chaque frame TRACKING, même lors d'une vérification.
  Fenêtre brute validée (bornes, forme, distance, saut et échelle).
  Détection de contrôle après 0,4 s source, pas modulo nombre de frames.
  YuNet ROI prédite, puis globale; Haar global en dernier recours
  (correction du défaut de coordonnées locales dans l'ancien fallback).
  Le contrôle accepte uniquement une détection proche de la mesure KCF
  (IoU >=0,30, centres distants <= demi largeur/hauteur KCF).
  Si compatible, mesure détecteur même frame utilisée pour le filtre,
  KCF recréé seulement si IoU <0,85; pas de reset Kalman ni changement d'ID.
  Si incompatibilité/absence, KCF valide peut continuer une vérification
  manquée; à la deuxième vérification manquée consécutive, perte.
  Si KCF échoue, perte immédiate, nouvelle candidature à l'image suivante.
  Pas d'association multi-visage garantie: à traiter en 2A.3.
- Reset complet (dont vitesse/covariance, cadence, rectangle et KCF) sur
  perte, disable, changement caméra/calibration ou intervalle acquisition
  >0,5 s. Nouveaux IDs uniquement après nouvelle candidature validée.
  Les compteurs/IDs ne sont pas réinitialisés lors de réactivation.
- Valeurs diagnostic additionnelles : track_sessions, tracking_losses
  (inclut fin volontaire de session), recheck_attempts, recheck_misses,
  kcf_refreshes, motion_dt_s (dernier delta utilisé, 0 à acquisition).
  Seuils et contrat temporal 2A.1 inchangés.

## Validation

Tests locaux C++ autonomes sans ROS/OpenCV : frame contract 48 contrôles;
track motion 44 contrôles (initialisation, dt variable, bruit sur cible
immobile, suivi linéaire, lissage à cadence différente, bornage, pertes,
reprise, cadence de recheck, gate et paramètres invalides), UBSan OK.
Ils valident la logique numérique, pas le pipeline OpenCV sur Jetson.
Compilation C++ ROS et validation tracking réelle à confirmer sur Qbo.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion)$'
```

Refaire les 11 vérifications ROS isolées de la phase 2A.1 avant les essais
réels (tracker remappé, pas de caméra réelle ni follower).
Pour les essais réels ouvrir un terminal caméra, sourcer Qbo puis
~/qbo_usb_cam_ws/install/local_setup.bash et lancer le launch caméra.
Terminal tracker (sans follower ni moteur) :

```bash
ros2 run qbo_vision face_tracker_node --ros-args \
  --params-file ~/qbo_ws/src/qbo_vision/config/face_tracker.yaml \
  -p start_enabled:=true -p publish_debug_image:=false
```

Terminal mesures, un seul visage, immobile 15 s puis déplacement lent
horizontal et vertical sur 15 s, garder la cible visible :

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_motion_ros_probe.py --expect-stable --seconds 15
ros2 topic echo /diagnostics --once
```

Répéter le probe pour le déplacement. Une seule session et aucun état
hors TRACKING attendus si cible visible et dans les limites. Un échec est
une mesure utile, pas à masquer. Aucun enregistrement de visages :
probe observe uniquement les messages, calcule statistiques agrégées
en mémoire, affiche nombres, pas de géométrie ou d'identité enregistrée.
Les sauts de centre pendant déplacement ne mesurent pas du bruit pur.
Comparer surtout centre immobile, fréquence, nombre de sessions,
contrôles vs rafraîchissements KCF, et réactivité visuelle (debug activable
au redémarrage du tracker). Tester sortie du champ et retour
(probe sans --expect-stable), arrêt/reprise caméra, et vérifier nouvel ID,
SEARCH/ERROR pendant absence de flux, reprise OK et aucun recyclage de
track_id. Pour un contrôle visuel local s'abonner à debug_image, mais
désactiver debug pour mesure de performance. Phase suivante 2A.3 :
association de cible, cas plusieurs visages et occlusions. Pas de
reconnaissance, pas de données personnelles, pas de mouvements jusqu'à 2B.
