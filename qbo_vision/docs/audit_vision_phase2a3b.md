# Qbo Vision — 2A.3B : confirmation hybride et instrumentation

23 décembre 2026. Même branche feat/vision-tracking-reliability.
Prérequis et résultats réels : audit_vision_phase2a3.md.

## Confirmation hybride

À chaque recheck, YuNet global reste prioritaire. Une association unique
compatible conserve le suivi; une association ambiguë termine la session
sans repli. En cas d'absence de correspondance, un unique appel YuNet
dans la ROI prédite est permis sur la même image seulement si :
- dernière mesure source distante de >0 et <=200 ms, image encore fraîche;
- aucun candidat global incompatible ne chevauche la mesure KCF ou la
  prédiction, et aucune ligne globale brute n'est restée non validée;
- YuNet disponible; aucun Haar ni pose prédite seule.

Le local doit produire exactement une ligne brute, une mesure valide
avec landmarks/score au seuil existant, taille/IoU/centres compatibles
avec KCF et prédiction, et image encore fraîche. Sinon SEARCH et réserve
spatiale existante. Succès : même ID, Kalman conservé, refresh KCF selon
IoU existant. Pas de seconde tentative ni report de cadence globale.
Le compteur faces_detected conserve le maximum des nombres bruts
global/local sur cette image, sans additionner les deux détections.
Le choix conservateur bloque notamment les lignes globales filtrées :
un visage global invalide pourrait être un concurrent. Cette politique
peut encore provoquer des pertes, à évaluer. Géométrie, pas identité.

Diagnostics : global_recheck_matches/empty/filtered/incompatible/
ambiguous, local_confirm_attempts/successes/failures/blocked,
last_local_confirm. recheck_misses désigne désormais les échecs finaux
après décision hybride. Les compteurs de confirmation et récupération
décrivent les passes, pas la garantie finale d'une publication si le
traitement expire ou si une exception survient après confirmation.

## Instrumentation

Pour callback, kcf_update, kcf_init, yunet_global, yunet_local, debug_draw,
debug_publish, observation_publish, arrival_gap, source_gap :
_count, _sum_ms, _last_ms, _mean_ms, _max_ms. Statistiques cumulées à
mémoire constante, aucune image ni donnée biométrique conservée.
- callback : intégralité du callback actif, conversions et debug compris.
- global/local : appel YuNet, préparation ROI/image et validation.
- debug_draw : dessin géométrie et texte (deux échantillons possibles par
  image), debug_publish : conversion et publication. Observation : appel
  de publication seul. Mesure temps écoulé côté node, pas temps CPU pur.
- arrival_gap : espacement des débuts de callbacks (horloge monotone),
  pas cadence USB physique. source_gap : espacement positif des stamps
  source admis par le filtre temporal, avant layout/traitement. Références
  remises à zéro à activation/désactivation; les retours temporels ne
  produisent pas de delta négatif.
- last_timeout_since_commit_ms et last_timeout_previous_callback_ms :
  contexte du dernier timeout (âge depuis dernier commit/start et durée
  du callback terminé précédent). Ne permettent pas à eux seuls
  d'attribuer la cause à la caméra, au scheduler ou à un abonnement.

## Validation

Tests autonomes C++ : frame contract 48, motion 66, association 58
(dont 17 nouveaux), timing 18, total 190, UBSan OK. Syntaxe Python et
4 checks synthétiques de rapport OK. Compilation ROS/OpenCV et essais
réels à réaliser sur Jetson. Aucun changement de SBE, follower, moteurs,
environnements, driver caméra, messages, seuils ou modèle.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association|timing)$'
```

Refaire les 11 vérifications ROS isolées (2A.1).
Pour les mesures réelles garder overlay usb_cam, même lumière, distance
1,20 m, visage face caméra et même durée. Redémarrer le tracker entre
les deux configurations (sans follower). D'abord debug false, aucun
viewer, puis debug true avec rqt_image_view réellement abonné.
Après stabilisation, exécuter :

```bash
python3 ~/qbo_ws/src/qbo_vision/tools/face_motion_ros_probe.py --expect-stable --seconds 30 --timing --expect-debug off
# Redémarrer tracker debug true et ouvrir viewer; mêmes conditions :
python3 ~/qbo_ws/src/qbo_vision/tools/face_motion_ros_probe.py --expect-stable --seconds 30 --timing --expect-debug on
```

Le probe récupère automatiquement snapshots diagnostics avant/après,
affiche deltas et moyennes de la fenêtre encadrée par les diagnostics
(approx. à 1 s près de chaque bord), maxima depuis démarrage node.
PASS timing snapshot signifie rapport valide, pas une garantie de
performance. Répéter si anomalie, les maxima incluent échauffement.

Puis sans viewer, refaire C (deux personnes, --expect-stable
--require-multiple --seconds 20), D (occultation, --seconds 30),
E (départ après suivi initial, --expect-tracks 2 --seconds 20),
F (LEGO, --expect-empty --seconds 20), avec --timing --expect-debug off.
Sur interruption, compléter si nécessaire par camera_stamp_probe.py
dans un terminal séparé, pour comparer espacement source/callback réel;
pas de changement de seuils avant identification. Le probe ne conserve
que des agrégats, aucune image ni identité.
