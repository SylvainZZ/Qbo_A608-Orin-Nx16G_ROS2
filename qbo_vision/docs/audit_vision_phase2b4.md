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
