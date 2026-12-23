# Qbo Vision — 2B.4C : qualification du suivi dynamique

23 décembre 2026 — feat/vision-tracking-reliability.
Prérequis 2B.4B validée avec réserves : voir
[audit_vision_phase2b4.md](audit_vision_phase2b4.md).
Dernière qualification ciblée du follower en mouvement
avant clôture de son audit, sous réserve des résultats.

## Choix technique

Les mesures 2B.4B montrent une amélioration visible, et la
vitesse moyennée par déplacement sur 200–350 ms ne dépasse
pas le plafond. La vitesse rapportée instantanément le dépasse
parfois. Ne pas augmenter vitesse, accélération ni gains sans
distinguer limite de poursuite, perte visuelle et défaut
mécanique. Aucun changement de loi de commande en 2B.4C :
même exécutable validé, même configuration
face_follower_fluidity_candidate.yaml, mêmes limites 0.30 rad/s,
accélération 0.60, décélération 1.00, même cadence et leases.
À 1.5 m, vitesse angulaire 0.30 rad/s correspond approximativement
à 0.45 m/s de déplacement latéral près de l'axe (géométrie
idéalisée, pas capacité mesurée de suivi). Aucun objectif de
poursuite illimitée, aucune provocation de butée ni de perte.
Le warning de position n'est pas désactivé ni son seuil changé.

## Instrumentation passive

Ajout --dynamic au probe existant (requiert --mode tracking
et profil fluidité candidat). Active automatiquement la trace.
Ne publie ni commande ni service. Calibration CameraInfo P
avec même convention pan/tilt que follower, contrôle frame et
dimensions. Erreur optique calculée pour TRACKING, null si
indisponible. États follower, capacités, diagnostics horodatés
(raison, niveau, erreurs moteur), transitions non-TRACKING
et reacquisition observée, gaps d'arrivée/source >200 ms,
silence aux frontières. Pas de stockage d'image, visage ou
IDs d'identité/track. Les événements caractérisent une
corrélation par temps d'arrivée, pas une causalité ni un
acquittement du driver.

Synthèse par axe : erreur optique absolue, nombre de grandes
erreurs >0.15 rad, consignes >=95 % du plafond, nombre de
retours près des limites (0.05 rad), chaque vitesse rapportée
>plafond, vitesses moyennes déduites des positions sur fenêtres
non chevauchantes de 200–350 ms (gaps feedback >250 ms
exclus). Les deux mesures de vitesse ne sont pas interchangeables.
Ne pas assimiler un pic de vitesse rapportée à la violation
d'une consigne; ne pas assimiler une moyenne sous plafond à
l'absence de pic. Le contrat d'origine conserve son sens :
validité des commandes/positions observées, non preuve
de sécurité mécanique ou de performance. Un état follower
inhibé à proximité d'une observation TRACKING (<=150 ms à
l'arrivée) est signalé, sans prétendre qu'il l'a traitée.
Le rapport indique si les sources de preuve requises ont été
observées; aucun zéro déduit d'un flux manquant. Les pertes
DDS non observables restent possibles.

Préflight supplémentaire : calibration valide, flux/feedback
frais, tête seule active, tracker/follower/2 moteurs OK.
Le probe reste passif même en cas d'échec; l'opérateur désactive
le mouvement. Un état WARN pendant l'acquisition est enregistré,
pas masqué; arrêter si persistant ou comportement anormal.

## Validation logicielle

28 tests Python autonomes (20 régression + 8 analyse).
Aucun fichier C++, configuration ou interface modifié, ni
SBE ou environnement. Les 7 C++ / 71 ROS 2B.4B déjà validés
ne sont pas à relancer si mêmes binaires et même profil.
Il n'est pas nécessaire de recompiler.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only origin feat/vision-tracking-reliability
cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p 'test_face_head*.py' -v
```

## Essai unique F — 40 s, suivi dynamique modéré

Même préparation sûre et cinq terminaux domaine 80 que 2B.4B,
hors venv, caméra overlay corrigée, driver limité 0.30,
follower profil candidat, base et scan désactivés.
Ne pas démarrer en présence d'un autre publisher moteur.
Vérifier position, marges, diagnostics, activation tête seule,
visage centré, départ immobile et stable. Si impossibilité
d'obtenir une marge suffisante ou diagnostic WARN initial,
ne pas poursuivre; désactiver et transmettre le diagnostic.
Ne pas augmenter la plage tilt ni la vitesse pour cet essai.

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_head_physical_probe.py \
  --profile ~/qbo_ws/src/qbo_vision/config/face_follower_fluidity_candidate.yaml \
  --dynamic --mode tracking --seconds 40 > ~/qbo_head_2b4_F_dynamic.json
```

À START : 0–5 s immobile; 5–15 s Pan gauche/retour lent,
10–15 cm; 15–25 s même amplitude à allure naturelle légèrement
plus vive (sans mouvement brusque, sans chercher le décrochage);
25–30 s petit déplacement vertical lent puis retour;
30–40 s immobile pour observer stabilisation et diagnostic.
Même distance confortable que l'essai E. Si décrochage spontané,
cesser déplacement et rester visible; ne pas chercher à le
reproduire. Si mouvement anormal, bruit, limite ou diagnostic
persistant, interrompre et désactiver immédiatement.

Dès END ou erreur, désactiver tête/base et vérifier arrêt réel.
Ne pas redémarrer d'office. Rapporter fichier JSON, ressenti,
distance approximative et instant du décrochage s'il survient.
Aucun autre essai systématique. Le diagnostic dynamique est
qualifié si traces complètes, sources requises présentes,
contrat PASS, absence de défaut persistant et arrêt observé.
Si réserve sur décrochage à mouvement rapide, documenter
domaine d'usage et traiter une poursuite plus sportive plus
tard seulement si nécessaire; ne pas prolonger l'audit
par une recherche de performance maximale non requise.

## Clôture de la phase 2B — 23 décembre 2026

Validation physique par l'opérateur sur Orin NX / Humble :
7 tests C++, 71 vérifications ROS follower (2B.4B), 28 tests
Python (2B.4C) et 11 vérifications ROS tracker (2A), cumul de
campagnes distinctes. Essai F : 40.006 s, contrat PASS et
trace complète, 889 observations TRACKING, aucune perte
tracker, 606 feedbacks, 377 commandes tête (75 combinées),
aucune commande base ni consigne hors limites.

- Latence observation médiane/max : 69.16/136.46 ms.
- Deux timeouts follower avec reprise sur observation fraîche ;
  quatre gaps d'arrivée >200 ms. Pas de défaut persistant.
- Pan/Tilt : vitesse maximale commandée 0.300/0.166 rad/s ;
  maximum des vitesses moyennées 0.290/0.174 rad/s.
  Pics instantanés Pan jusqu'à 0.325 rad/s distincts des
  moyennes. WARN position transitoires, retour OK au dernier
  diagnostic moteur. Aucun défaut registre ou latched.
- Tilt mesuré min -0.480647 rad, dépassement de 0.000647 rad
  dans la tolérance feedback du banc (0.01 rad).
- Erreur optique finale Pan/Tilt : +1.45/-1.09 degrés ;
  dernier feedback vitesse nulle sur les deux axes. La trace
  ne couvre pas une immobilité prolongée après désactivation.
- Ressenti opérateur très satisfaisant ; réserve sur poursuite
  rapide et variations d'éclairage en usage réel.

**Décision : audit Face Tracker / Face Follower clos avec
réserves d'usage.** Aucun changement de gains ou limites,
pas de nouveau test physique systématique. Le profil
`face_follower_fluidity_candidate.yaml` devient le profil de
référence qualifié pour le suivi tête seul, à sélectionner
explicitement avec activation contrôlée, limites driver
0.30 rad/s et base/scan désactivés. Ne pas substituer
automatiquement ce fichier au profil de production
`face_follower.yaml` : plages, vitesse et activation diffèrent.
La loi de fluidité reste opt-in ; son activation en production
sera une décision d'intégration distincte. Ne pas augmenter
les limites mécaniques à partir de ces mesures.

Conserver l'overlay usb_cam validé ; aucune modification SBE,
environnement AIML ou driver Dynamixel. La suite concerne
la séparation des données personnelles et la reconnaissance,
sur une nouvelle branche. Ne pas publier la trace physique
brute ni les données nominatives.
