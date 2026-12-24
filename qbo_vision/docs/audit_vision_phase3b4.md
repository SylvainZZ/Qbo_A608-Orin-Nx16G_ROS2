# Vision — phase 3B.4 : confirmation et révocation d'identité

23 décembre 2026 — branche feat/vision-recognition-reliability.
Prérequis 3B.3 validé. Pas de modification SBE, AIML, environnement,
ONNX, base privée, interface qbo_msgs ou commandes de mouvement.

## Politique candidate

Le moteur de production réutilise la même comparaison que le banc :
maximum par personne, cosinus double, seuil strict > 0,45, marge >= 0,10
entre deux personnes distinctes et rejet des égalités numériques.
Un seul candidat est possible : seul le seuil est alors applicable
(conformément au banc), aucune marge n'est prétendue mesurable.
Une comparaison faible, ambiguë, invalide ou sans candidat n'apporte
aucune preuve de nom.

Suppression du vote majoritaire et du cache par face_id de 3 secondes.
Cap global de 200 ms entre tentatives (horloge monotone), y compris
enrôlement, dont l'intervalle de collecte reste inchangé.
Le cache historique aurait imposé environ 6 s pour trois confirmations.
La cadence effective reste celle des observations YuNet exploitables.
Les paramètres recognition_cache_time et identity_window sont retirés;
min_samples_for_publication vaut 3 et identity_max_gap_s vaut 1,2.
Ces deux derniers réglages et la marge sont des paramètres de démarrage,
pas des réglages dynamiques; aucune modification de paramètre SBE.

## État temporel

- NO_FACE sans session; UNKNOWN pour une session sans preuve suffisante;
  CANDIDATE à une ou deux comparaisons consécutives avec le même nom;
  RECOGNIZED dès trois. Toute contradiction redémarre la confirmation
  à un, ne publie jamais directement le nouveau nom.
- Toute comparaison non acceptée, qualité ou taille insuffisante,
  échec d'extraction, paire incohérente ou perte du stockage révoque
  immédiatement une identité confirmée. Une erreur de comparaison est
  également traitée sans identité. Les observations KCF seules ne sont
  pas des preuves; elles n'allongent pas le délai d'identification.
- Le timer de 100 ms révoque après 1,2 s sans preuve qualifiante,
  même si KCF continue; le watchdog du flux de 500 ms reste prioritaire.
  La perte de session, changement de track/face/frame/dimensions,
  invalidation explicite, enrôlement ou modification de base réinitialisent
  les preuves. Les estampilles dupliquées et non monotones ne comptent pas.
- Un résultat positif contient uniquement le nom et le score de la même
  comparaison fraîche et confirmée. Un résultat négatif porte unknown,
  score nul; les mesures ordinaires gardent le header source.
  Sur une révocation asynchrone, une seule notification unknown conserve
  le face_id de l'ancienne cible, avec header nul, distance et qualité
  nulles : ce n'est pas une nouvelle image. L'interface reste inchangée.
  Les futurs consommateurs devront traiter ce signal de contrôle;
  aucune adaptation SBE n'est réalisée ici.
- Diagnostics agrégés (état, confirmation, expirations, révocations,
  abstentions, cadence). Aucun nom dans les diagnostics ou logs ajoutés.
  Les modes input/embedding audit ne publient toujours aucune identité.

## Validation synthétique

Tests C++ autonomes : états, trois preuves, absence de vote sur des
comparaisons faibles, identité/score cohérents, changement de candidat,
duplicata, session, invalidation, gap, horloge monotone. Le test de base
privée synthétique étend la vérification à la comparaison réellement
utilisée en production (max par personne, marge, égalité, seuil).
Le test n'ouvre pas le stockage privé du robot.

Sur Qbo, arrêter les nodes vision et actionneurs; pas de caméra ni de
mouvement. Compiler puis lancer :

```bash
cd ~/qbo_ws/src
git switch feat/vision-recognition-reliability
git pull --ff-only
source /opt/ros/humble/setup.bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd ~/qbo_ws/build/qbo_vision
ctest --output-on-failure -R '^test_face_'
cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p 'test_face_*.py' -v
```

Attendu : 14 tests C++, 56 Python. La non-régression ROS extraction se
vérifie dans deux terminaux (domain 79 local, aucune connexion moteur) :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -p embedding_audit_only:=true \
  -r camera_left/image_raw:=/recognition_audit/image_raw \
  -r /qbo_face_tracking/face_observation:=/recognition_audit/face_observation \
  -r /qbo_face_recognition/result:=/recognition_audit/result \
  -r /qbo_face_recognition/enrollment_progress:=/recognition_audit/enrollment_progress \
  -r /diagnostics:=/recognition_audit/diagnostics
```

Dans le deuxième terminal :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
python3 ~/qbo_ws/src/qbo_vision/tools/face_sface_ros_probe.py
```

Attendu : 12/12, 30 paires et extractions, aucune identité.
Arrêter le node après le test. Ce test contrôle la non-régression
du transport et de l'extraction; la preuve de la publication temporelle
en fonctionnement normal et des performances avec les vrais visages
est réservée à la phase 3B.5. Pas de donnée personnelle à transmettre.

État : implémentation candidate, validation Qbo attendue.
