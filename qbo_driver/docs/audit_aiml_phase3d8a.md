# Audit AIML — phase 3D.8A : basculement opérationnel vers V2

**22 décembre 2026 — validé sur Qbo par Sylvain.**
Base : PR #29, phase 3D.7B validée (341 tests, 1 943 cas de frontière,
90 appels ROS, mesures de latence documentées). Aucun changement SBE,
interfaces ROS, environnement Python, modèle, index persistant ou
référentiel de réponses. La phase 3D.8 est découpée pour éviter de
changer simultanément moteur, données et contrat d'intégration.

## Objectif : un moteur unique en production

Le V2 est désormais le mode par défaut, aussi bien dans la déclaration
du paramètre ROS que dans le YAML livré. Legacy et shadow sont
explicitement sélectionnables pendant la qualification, uniquement
pour le retour arrière et la comparaison. Pas de fallback automatique :
une abstention V2 n'est pas une panne et ne doit pas être contournée
par une réponse historique moins contrainte.

Le V2 ne crée aucun IndexStore, ne charge ni FAISS, ni QALoader, ni
LLMEngine au démarrage. Ces imports et objets n'existent que dans la
branche legacy/shadow. Le paramètre index_dir n'est utilisé que dans
ces modes. Aucun changement de dépendance installée ou du venv.
Les anciens fichiers QA restent nécessaires aux contrôles de migration,
de quarantaine et à la construction du catalogue de référence : ils
ne seront pas supprimés au moment de ce premier basculement.
Le lot V2/shadow est borné à 64 embeddings par batch, legacy à 128,
conformément aux limites validées des chargeurs.

Il n'y a pas d'intérêt à conserver deux moteurs de production après
validation de V2 et adaptation du SBE. La cible finale est :
- une implémentation active V2 ;
- aucune inférence legacy, aucun index legacy actif, aucune double
  publication diagnostique ;
- historique Git/rapports pour reproductibilité et retour à une version
  antérieure, pas de fallback silencieux dans le processus ;
- retrait explicite de la vectorisation historique et des paramètres
  inutiles après vérification des consommateurs ;
- séparation des témoins de migration et du catalogue réellement requis
  pour un déploiement autonome, avant retrait éventuel des données
  historiques. Les fichiers persistants restent intacts.

## Diagnostic actif

En V2, un seul statut `qbo_aiml: AIML Status`, hardware_id AIML.
Le nom principal reste identique pour les consommateurs existants.
Les champs `Index ready`, `Generation` et les nombres de variantes
legacy ne sont plus émis dans ce mode : ils n'indiquaient pas la
disponibilité du V2. Champs explicites : Mode, Ready, State, Engine,
Embedding model, Model revision, Bank passages, Bank SHA256, Legacy
index active, Legacy vectorization available, Embedding batch size,
Last startup error, metrics V2. Les modes legacy et shadow conservent
le diagnostic historique ; shadow conserve un deuxième statut candidat
qui ne remplace jamais celui du moteur servant les réponses.

| Situation V2 | Level | State | Ready |
| --- | --- | --- | --- |
| Modèle et banque validés | OK (0) | READY | True |
| Erreur interne sur requête | WARN (1) | DEGRADED | True |
| Échec de démarrage | ERROR (2) | UNAVAILABLE | False |

Un rejet attendu (entrée mal formée, diagnostic inconnu) ne dégrade
pas le moteur. Une erreur d'embedding ne disparaît pas du diagnostic
simplement parce qu'une réponse déterministe suivante réussit.
Le compteur d'erreurs reste cumulatif après récupération. En shadow,
une erreur du worker ne contamine pas le statut legacy et un worker
arrêté est signalé indisponible. Une lecture métrique pendant une
inférence shadow ne bloque pas la publication et conserve le dernier
état observé.

La preuve de source de aiml.py est actualisée, sans modifier les
intentions ou formulations existantes. Les nouveaux messages d'erreur
V2 ne sont pas encore des entrées vocales du registre : leur intégration
et la migration de la supervision SBE font partie de la suite.

## Services et sûreté

/aiml/generate_text et /aiml/vectorize_index restent annoncés.
Dans V2, toute vectorisation legacy est rejetée explicitement.
Un modèle absent ou un référentiel divergent laisse le service de
génération joignable et renvoie success=false, texte vide, diagnostic
ERROR. Pas de chargement automatique de l'historique et pas de
téléchargement. Un refus ou une abstention légitime du moteur reste
inchangé. Les actions ne sont jamais exécutées et le contexte JSON
n'est pas une source de télémétrie authentifiée.

Le checkout v2_source_root demeure requis pour contrôler les sources
auditées. Le nom du statut principal et le service sont préservés,
mais aucune assertion de compatibilité complète avec les consommateurs
SBE n'est faite avant leur audit ; notamment les clés FAISS historiques
ne sont plus présentes en V2. Cette phase est à tester avec SBE arrêté.

## Validation

353 tests locaux recensés : 349 réussis, 4 ignorés faute de composants
ROS 2/FAISS réels. 12 nouveaux cas : mode par défaut/YAML, absence des
dépendances legacy au démarrage, état READY unique, modèle absent
et service fail-closed, rejet de vectorisation, dégradation et
récupération, métriques occupées non bloquantes, chemin d'index
legacy ignoré, bornes du batch, mode invalide, isolement shadow,
worker arrêté, récupération du calcul sémantique, sérialisation ROS
et échec de chemin réel modèle. Plusieurs invariants sont vérifiés dans
un même cas. Le chargeur V2 garde la même banque épinglée et le même
contrat de réponse.

### Essais sur Qbo (SBE arrêté)

1. Mise à jour/compilation hors venv, puis tests dans le venv existant :

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-v2-operational
git pull --ff-only
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
```

2. Benchmark réel sur fichiers installés, moteur arrêté (1 943/1 943
attendus, pas de modification des décisions) :

```bash
cd ~
SHARE=$(ros2 pkg prefix --share qbo_driver)
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.qbo_aiml.runtime_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d6b.json" \
  --json > "$HOME/aiml_phase3d8a.json"
```

3. Lancement standard sans engine_mode explicite :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Second terminal, venv et overlay sourcés :

```bash
ros2 param get /qbo_aiml engine_mode
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_3d8a.json"
ros2 topic echo /diagnostics --once
ros2 service call /aiml/vectorize_index std_srvs/srv/Trigger "{}"
```

Attendus : v2, 30 demandes, 20 sans inférence et 10 avec, 0 erreur
interne, 5 diagnostics inconnus rejetés, statut V2 principal unique,
READY et 688 passages, vectorisation rejetée. Vérifier la génération
legacy (cat ~/.local/share/qbo/aiml/index/current.json) inchangée.

4. Test matériel d'échec de démarrage (après Ctrl-C du moteur normal,
sans déplacer le modèle réel) :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml \
  -p v2_model_dir:=/tmp/qbo_absent
```

Second terminal :

```bash
ros2 topic echo /diagnostics --once
ros2 service call /aiml/generate_text qbo_msgs/srv/GenerateText \
  "{type: 'conversation', text: 'Qui es-tu ?', context_json: '{}'}"
```

Attendus : ERROR, UNAVAILABLE, Ready=False, success=False et texte
vide. Puis arrêter et relancer sans override. Retour en legacy
possible exclusivement avec `-p engine_mode:=legacy`, modèle et index
historiques intacts. Pas de besoin de refaire les 90 appels de 3D.7B.

## Suite

3D.8B : enrichir de façon explicite la question « Quel prénom portes-tu ? »
et les formulations d'indisponibilité des lectures techniques, sans
abaisser les seuils validés ; versionner et rejouer les références.
3D.8C : préparer un contrat typé séparé pour le SBE (provenance et
fraîcheur des données, diagnostics groupés), puis essai conjoint avec
Listen/TTS. La suppression des chemins legacy intervient après cette
validation ; les modèles et index sur le robot ne sont jamais supprimés
automatiquement. Aucune modification du SBE ni du venv dans ce lot.

## Clôture matérielle — 22 décembre 2026

- 353/353 tests réussis sur Qbo. Benchmark 1 943/1 943, zéro erreur interne, 455 inférences et 1 488 chemins sans inférence. Les 1 943 résultats hors temps sont identiques au rapport 3D.7B.
- Rapport aiml_phase3d8a.json SHA256 : 54167eaa932a218800bcf22c8dd2ea152fddb2e4356224b1b3acbf021628bdcf. Le champ phase reste 3D.7B (runner inchangé).
- Latence benchmark moyenne 41,32 ms ; sans inférence 0,099 ms (p95 0,132 ms), sémantique 176,13 ms (p95 203,17 ms). RSS de pic 1 549 MiB.
- ROS réel : mode v2 par défaut, statut unique READY, banque 688 passages, 30 demandes, 10 inférences, 20 sans, 5 rejets attendus, zéro erreur interne, moyenne interne 43,82 ms, maximum 178,25 ms. Démarrage environ 12 s. Vectorisation historique explicitement rejetée.
- Modèle absent : ERROR/UNAVAILABLE, service joignable, success=False et texte vide, aucun fallback legacy. Essai confirmé par les logs et diagnostics transmis ; fichier JSON du probe ROS non transmis.

Validation matérielle acceptée ; fusion autorisée par Sylvain. Le SBE reste hors périmètre et aucune modification du venv n'est nécessaire.
