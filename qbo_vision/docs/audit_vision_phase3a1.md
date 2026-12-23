# Qbo Vision — 3A.1 : inventaire et préparation de la séparation privée

23 décembre 2026 — `feat/vision-private-data`, sur main après PR #36.
Phase 2B close. Aucun changement de comportement des nodes, du SBE,
des firmwares, des modèles ou des environnements Python.

## Constat sur le dépôt public

Inventaire de l'arbre Git après PR #36 (pas de lecture des données
biométriques) : 31 fichiers suivis sous `qbo_vision/faces/`, dont
30 `.bin` et un YAML. Aucune image raster sous qbo_vision dans l'arbre
inspecté. Ce constat ne couvre pas les fichiers locaux non suivis,
ni les autres branches, clones ou anciens objets. Les fichiers
binaires et le manifeste identitaire ne sont pas des assets publics.
Ne pas publier leurs contenus, noms, valeurs, empreintes ou identités.

Chemins indépendants à reprendre en 3A.2 :
- `config/face_recognition.yaml` et défaut C++ dans
  `src/face_recognition.cpp` : `faces_path` absolu sous le checkout.
- `qbo_vision_py/face_capture_node.py` : `path_faces_learn` absolu
  sous `faces/learn`, création automatique de dossiers.
- `qbo_vision_py/face_recognizer_node.py` : `path_faces_learn`
  relatif, écriture possible selon répertoire courant. Ancien moteur
  Python expérimental : inventorié, pas exécuté ni réactivé.
- `src/face_database.cpp` : lecture, création, suppression de
  `persons.yaml` et `embeddings/` ; journaux avec noms à revoir.
- `launch/qbo_face_vision.launch.py` utilise le YAML installé ;
  CMake installe launch/config et le package Python, pas faces/.
  Vérifier la configuration installée lors de la bascule 3A.2.

## Étape locale sur le Jetson, sans ROS et sans compilation

Arrêter reconnaissance et capture (et ne pas les lancer durant
l'audit des chemins). Ne pas effacer de fichiers ni lancer de
`git clean`, `git reset --hard` ou réécriture d'historique.
Ne jamais pousser de fichiers de visages modifiés.

```bash
cd ~/qbo_ws/src
git status --short --untracked-files=no | wc -l
# S'il existe des modifications suivies, ne pas changer de branche
# avant de les avoir examinées localement, sans les pousser.
git fetch origin
git switch feat/vision-private-data
git pull --ff-only origin feat/vision-private-data
cd qbo_vision
python3 -m unittest discover -s test -p 'test_face_private_inventory.py' -v
python3 tools/face_private_inventory.py
```

Le rapport JSON ne contient que les comptages, tailles cumulées
et indicateurs de vérification. Il ne contient aucun chemin de
personne, identité, image ou hash de contenu. Le nombre historique
porte seulement sur les chemins distincts dans les refs Git locales
visibles ; ne prouve pas l'absence de copies ailleurs.

Après arrêt de tout processus susceptible d'écrire ces fichiers,
et si aucun autre processus de migration ne tourne :

```bash
python3 tools/face_private_inventory.py --stage-copy
```

Cible par défaut : `~/qbo_private/vision/faces` (manifeste et
embeddings), `~/qbo_private/vision/learning` (ancien `faces/learn`,
si présent). Racine privée 0700, sous-dossiers 0700, fichiers 0600.
Copie vérifiée localement fichier par fichier par taille et SHA256,
avec relecture de la source avant publication. Aucun déplacement,
aucune suppression, aucun écrasement de destination existante ;
un échec préserve la source. Les liens symboliques/fichiers spéciaux
sont refusés, les racines doivent être hors workspace. Si le dossier
vision privé existe déjà : arrêter, ne pas le supprimer ; examiner
la migration avec l'opérateur. Ce script couvre le chemin historique
standard ; des données ailleurs (autres `path_faces_learn`, anciens
exports, logs ou sauvegardes) nécessitent un inventaire local séparé.

Transmettre uniquement le JSON agrégé et le bilan de tests. Prévoir
une sauvegarde privée chiffrée sur le QNAP et vérifier sa restauration
avant toute suppression. Le fichier `.gitignore` est renforcé à titre
préventif mais ne retire pas les fichiers déjà suivis.

## Frontière 3A.1 / 3A.2

Après confirmation de la copie et de la sauvegarde, retirer les
fichiers personnels de l'arbre public courant, adapter les chemins
C++/Python et exemples de configuration, valider l'absence de fallback
vers Git/workspace, des droits permissifs et des écritures implicites.
Tester avec des données synthétiques ; pas de transfert de données
biométriques au dépôt ni à un rapport partagé. Le retrait du checkout
ne supprime pas les copies des commits historiques. Traiter séparément
la réécriture de l'historique sur approbation explicite et coordination
avec collaborateurs, copies et forks. La mise en privé du dépôt peut
être décidée en attendant ; aucune modification de visibilité ici.
Les éventuelles données AIML privées, tokens/configurations domotiques
et règles SBE feront l'objet d'une étape dédiée, pas de modification
pendant 3A.1.


## Validation Jetson — 23 décembre 2026

39 tests Python réussis. Inventaire agrégé : 31 chemins suivis,
aucun manquant ; 31 fichiers de référentiel (16 404 octets),
aucun fichier d'apprentissage courant. 424 chemins distincts dans
l'historique des refs locales (pas un nombre de personnes ni une
mesure exhaustive des copies). Copie privée intégrale vérifiée,
source inchangée, les quatre répertoires cibles en 0700.

Phase 3A.1 techniquement validée par l'opérateur. La sauvegarde
chiffrée QNAP et sa restauration restent à confirmer avant retrait
des originaux Git. Passer à la sécurisation des chemins sur la
même branche, sans suppression ni réécriture à ce stade.
