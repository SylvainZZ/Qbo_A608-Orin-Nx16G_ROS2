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

## Résultats Jetson — 23 décembre 2026

CTest 2/2 (92 contrôles) et 11 vérifications ROS isolées validés.
Overlay caméra maintenu. Aucun contrat de géométrie violé par les probes.

| Essai | TRACKING / SEARCH / CANDIDATE | IDs | Âge médian / max (ms) | Saut médian / max (px) |
|---|---:|---:|---:|---:|
| Immobile 15 s | 433 / 1 / 2 | 2 | 61,947 / 81,456 | 0,112 / 3,133 |
| Déplacement 15 s | 446 / 0 / 0 | 1 | 63,725 / 74,155 | 0,040 / 0,837 |
| Déplacement répété 15 s | 444 / 0 / 0 | 1 | 62,313 / 75,882 | 1,422 / 6,033 |
| Deux sorties/retours 30 s | 511 / 168 / 64 | 11 | 56,839 / 137,986 | 1,505 / 10,516 |

Cadence médiane ~32 ms en suivi. Le test immobile strict échoue à cause
du changement d'ID; les deux essais de mouvement passent. Sorties/retours
passent le contrat structurel, mais onze IDs sont excessifs. 329 rechecks,
0 miss, 39 rafraîchissements KCF, 9 pertes cumulées au second diagnostic :
cela ne prouve pas une cause KCF (les causes n'étaient pas instrumentées).
Le suivi est visuellement fluide. Des casques LEGO en arrière-plan sont
parfois détectés; l'opérateur confirme que désactiver Haar supprime ces
accrochages lors de son essai. Ne pas généraliser à tous les objets.
Phase 2A.2 validée pour le contrat temporel et le filtre, stabilité
des sessions encore à confirmer en 2A.2B.

## Phase 2A.2B — récupération locale et causes de perte

- YuNet seul par défaut; Haar non chargé sauf opt-in explicite
  (`use_haar_fallback: true`, compatibilité). Aucun fallback Haar pendant
  récupération KCF. Aucun changement de modèle, d'environnement, de SBE,
  de follower ou de commande moteur.
- En cas d'échec KCF ou rectangle invalide, essai sur la même image valide
  avec YuNet dans la ROI prédite, sans recherche globale. Une seule
  détection, score au seuil YuNet, landmarks valides dans l'image,
  taille >=40 px sur chaque axe, ratio de taille entre 1/1,6 et 1,6,
  compatibilité IoU et centres avec dernier rectangle brut et prédiction.
  Intervalle source >0 et <=200 ms; maximum deux récupérations consécutives
  sans nouvelle mesure KCF valide. Initialisation KCF réussie obligatoire.
  Si succès, conserver ID, état TRACKING, Kalman et cadence réarmée;
  sinon terminer session et republier sans géométrie. Aucun passage
  prédictif seul, aucune récupération après invalidation caméra.
- Diagnostics cumulatifs `loss_*` par cause, `last_track_loss_reason`,
  `kcf_update_failures`, `kcf_geometry_rejections`, `last_kcf_failure`,
  `recovery_attempts/successes/failures/skipped`, `last_recovery_result`.
  Un échec KCF récupéré ne compte pas comme perte de session.
  Les seuils de récupération sont conservateurs et à valider sur Qbo;
  une compatibilité géométrique ne garantit pas l'identité d'une personne.
- Refaire CTest et 11 ROS isolés selon 2A.2; en réel, trois tests immobiles
  15 s, deux déplacements 15 s avec --expect-stable, puis deux sorties
  et reprises sur 30 s sans option. Comparer les compteurs avant/après.
  Vérifier la perte et reprise caméra et l'absence de faux suivi sans
  visage devant les casques LEGO :
  `python3 ~/qbo_ws/src/qbo_vision/tools/face_motion_ros_probe.py --expect-empty --seconds 20`.
  Attendu : uniquement SEARCH sur images fraîches, aucun CANDIDATE ou
  TRACKING. Pas de follower, pas de moteur. Les résultats matériels
  conditionnent la phase 2A.3 (association de cible).

Validation locale 2A.2B : 48 contrôles frame contract + 66 contrôles
track motion (dont 22 nouveaux sur la récupération), UBSan OK;
syntaxe du probe Python OK. Compilation ROS/OpenCV et essais sur Jetson
restent à valider.

### Validation réelle 2A.2B — 23 décembre 2026

| Essai | Position / mouvement | IDs | Âge médian / max ms | Saut médian / max px | Verdict |
|---|---|---:|---|---|---|
| A1 | Face à Qbo, 1,20 m | 3 | 62,015 / 116,446 | 0,195 / 3,700 | FAIL stable |
| A2 | Sur la droite de Qbo, même hauteur que A1 | 1 | 61,569 / 75,476 | 0,054 / 0,949 | PASS |
| A3 | Au milieu, debout | 1 | 61,106 / 78,859 | 0,076 / 1,199 | PASS |
| B1 | Déplacement | 1 | 59,639 / 91,967 | 1,254 / 4,391 | PASS |
| B2 | Déplacement | 1 | 61,210 / 72,806 | 1,390 / 6,771 | PASS |
| C | Deux sorties / retours | 3 | 61,672 / 73,188 | 2,127 / 14,885 | PASS |
| D | Casques LEGO sans visage, 20 s | 0 | 63,263 / 71,135 | — | PASS |

A1 : états 0:1, 2:4, 3:324, intervalle max de suivi 364,020 ms.
Les deux autres positions ne reproduisent pas l'anomalie; aucune
relation causale établie entre distance/position et interruption.
C : états 1:449, 2:6, 3:424, trois sessions contre onze auparavant.
D : 586 SEARCH, zéro métadonnée détecteur; pas de généralisation à
toutes les scènes. Tous les probes : zéro erreur de contrat.

Diagnostic final cumulé : 12611 images reçues/acceptées, 0 rejet,
1 timeout; 21 sessions / 20 pertes (15 KCF update, 2 géométrie KCF,
1 stream, 1 motion_gap, 1 recheck). 106 échecs update + 2 rejets
géométrie, dont 103 tentatives, 91 succès (88,35 % des tentatives),
12 échecs et 5 non autorisées. 91 récupérations évitent la rupture
immédiate; compteurs non isolés par essai et sorties volontaires incluses.
895 rechecks, 4 misses, 221 rafraîchissements KCF. Diagnostic OK,
YuNet actif, Haar désactivé. Phase fonctionnellement validée, A1 reste
un point de surveillance. Ne pas assouplir les délais à l'aveugle.
Phase suivante : [2A.3 — association spatiale](audit_vision_phase2a3.md).
