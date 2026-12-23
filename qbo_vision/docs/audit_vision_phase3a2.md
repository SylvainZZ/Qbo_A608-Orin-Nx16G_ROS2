# Qbo Vision — 3A.2 : stockage privé et interfaces

23 décembre 2026 — feat/vision-private-data.
Prérequis 3A.1 validé sur Jetson. Aucun changement de seuil SFace,
de modèle, SBE, environnement, tracker ou follower.

## Politique de stockage

Par défaut, paramètres `faces_path` et `path_faces_learn` vides :
résolution sous le home de l'utilisateur Linux effectif (passwd,
pas le répertoire courant). Un chemin explicite doit désigner
exactement la destination prévue :
- ~/qbo_private/vision/faces : persons.yaml et embeddings/*.bin.
- ~/qbo_private/vision/learning : capture manuelle.

Le dépôt et le workspace doivent rester hors de qbo_private.
Aucun fallback vers Git, build, install ou le répertoire courant.
Les racines doivent être précréées, possédées par l'utilisateur
effectif et en 0700, sans lien symbolique. Nouveau déploiement
sans données : créer explicitement ces quatre répertoires en
0700, sans démarrer le node en root. Les fichiers de la base
doivent être réguliers, en 0600, appartenir à l'utilisateur et
ne pas avoir de liens physiques multiples.

Le modèle SFace générique est désormais résolu dans le share
du package installé lorsque sface_model est vide ; le paramètre
explicite reste disponible. Pas de téléchargement.

## Base SFace C++

Chargement intégral ou refus : manifeste valide, noms et
références sans traversée de chemin, références uniques, taille
128 float32, vecteurs finis non nuls. Une base vide valide peut
être alimentée par un apprentissage explicite. Une base privée
absente ou invalide inhibe la reconnaissance positive et
l'apprentissage, et ne crée aucun répertoire. Liste retournée
vide et diagnostic ERROR, redémarrage après correction.

Les écritures vérifient la base avant modification, génèrent des
noms de fichiers opaques uniques en 0600 (création exclusive),
écrivent le manifeste par fichier temporaire privé et renommage.
Ne publient en mémoire les nouvelles entrées qu'après publication
du manifeste. En cas d'échec avant publication, tentative de
nettoyage des seuls nouveaux fichiers. Suppression : manifeste
mis à jour avant effacement des fichiers devenus non référencés ;
un échec d'effacement est signalé, sans prétendre au succès.
La qualification détaillée des transactions, pannes brutales,
orphelins, fusion et concurrence reste en 3C. Un seul writer,
aucune modification manuelle des fichiers pendant l'exécution,
ni processus concurrent de migration. La garde runtime vérifie
les répertoires et le manifeste ; ce n'est pas une surveillance
intégrale du contenu à chaque image ni une protection contre
un processus malveillant possédant le même UID.

## Capture et ancien moteur

face_capture_node ne s'abonne pas à la caméra par défaut.
Activation explicite au démarrage (capture_enabled=true) et
nom volontaire valide, stockage privé learning, sous-dossier
0700, écritures JPEG exclusives en 0600, arrêt sur erreur.
La capture héritée transforme encore l'image reçue entière :
ne pas l'utiliser pour enrôler à l'insu d'une personne ; elle
reste hors du moteur SFace. Le moteur expérimental Python
ArcFace (ancien entrypoint qbo_face_recognizer) est désactivé :
il contenait une capture automatique d'inconnus et un
téléchargement de modèle. Aucun changement d'environnement.

Suppression des noms dans les journaux et diagnostics de ces
composants. Compteurs agrégés d'identités et nombre réel
d'empreintes. Les messages métier et services ROS existants
(result, enrollment_progress, list_persons) conservent leurs
champs nominaux pour compatibilité future SBE. Ils ne sont pas
anonymes ni authentifiés par ce changement. Réseau ROS de
confiance uniquement ; ne pas publier de rosbag ou de retour
nominatif. ROS_LOCALHOST_ONLY utilisé pour les essais isolés.
Les anciens journaux ou copies ne sont pas nettoyés ici.

## Validation

50 tests Python (39 + 11), huit tests C++ autonomes exécutés
dans l'espace de travail. Neuvième test C++ (base synthétique)
et compilation ROS sur le Jetson requis, non exécutables dans
l'espace de travail sans ROS / OpenCV C++ / yaml-cpp.

Arrêter les nodes vision et matériels. Ne pas supprimer
qbo_private ni les fichiers suivis ; ne pas lancer de capture
ou d'apprentissage réel pour ce test. Ne pas refaire --stage-copy.

```bash
cd ~/qbo_ws/src
git switch feat/vision-private-data
git pull --ff-only origin feat/vision-private-data
cd qbo_vision
python3 -m unittest discover -s test -p 'test_face_*.py' -v
cd ~/qbo_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd ~/qbo_ws/build/qbo_vision
ctest --output-on-failure -R '^test_face_'
```

Attendu : 50 Python et 9 C++. Les tests base utilisent
exclusivement des données synthétiques sous /tmp ; aucun accès
au référentiel réel ni action moteur.

Essai ROS de lecture au repos dans deux terminaux, sans caméra
ni follower/driver, hors venv. Dans les deux terminaux :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
export ROS_DOMAIN_ID=79
export ROS_LOCALHOST_ONLY=1
```

Terminal A :

```bash
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -r camera_left/image_raw:=/vision_audit/image_raw \
  -r /qbo_face_tracking/face_observation:=/vision_audit/face_observation
```

Terminal B :

```bash
ros2 topic echo /diagnostics --once
```

Attendu : stockage prêt, 30 empreintes si base historique
inchangée, nombres agrégés uniquement ; ne pas appeler
list_persons, ne pas transmettre de noms. Ctrl+C terminal A.

Deuxième démarrage A avec chemin interdit :

```bash
ros2 run qbo_vision face_recognition_node --ros-args \
  --params-file "$(ros2 pkg prefix --share qbo_vision)/config/face_recognition.yaml" \
  -p faces_path:=/tmp/qbo_vision_invalid \
  -r camera_left/image_raw:=/vision_audit/image_raw \
  -r /qbo_face_tracking/face_observation:=/vision_audit/face_observation
```

Terminal B : diagnostic ERROR stockage indisponible ; vérifier
le refus d'apprentissage avec un nom fictif, sans effectuer de
capture :

```bash
ros2 topic echo /diagnostics --once
ros2 service call /face_recognition/start_enroll qbo_msgs/srv/StartEnrollPerson "{name: 'SyntheticAudit'}"
```

Attendu success=False. Ctrl+C au terminal A. Aucun mouvement.

## Clôture et retrait

Validation opérateur sur Jetson : 50/50 Python, 9/9 C++. Essai A :
stockage privé prêt, 30 empreintes, diagnostic OK, aucune donnée
nominative affichée. Essai B : chemin refusé, diagnostic ERROR,
apprentissage refusé. Deux sauvegardes (poste et NAS) confirmées ;
restauration et chiffrement non vérifiés par cet audit.
Retrait autorisé des 31 fichiers suivis de l'arbre courant.
Aucun nettoyage des 424 chemins historiques, aucune modification
de visibilité ni de ~/qbo_private. Les copies déjà publiées peuvent
rester accessibles dans les anciens commits ou clones ; traitement
distinct à coordonner. Ne pas forcer une mise à jour Git conflictuelle.
