# Audit AIML — phase 3D.7B : runtime contrôlé

**Date : 22 décembre 2026. Statut : validé sur Qbo, fusion autorisée.**
Base : phase 3D.7A, PR #28, 333 tests validés sur Qbo ; 1 574/1 574
régressions internes et 1 943/1 943 cas de frontière ROS. Ce travail
ne modifie ni le SBE, ni les messages/services ROS, ni les environnements
Python, ni les modèles ou index persistants.

## Trois modes au démarrage

| Mode | Réponse du service existant | Modèles chargés | Vectorisation legacy |
| --- | --- | --- | --- |
| legacy (défaut) | historique | E5 historique | disponible |
| shadow | historique exclusivement | historique et V2 CPU | disponible |
| v2 | V2 exclusivement | E5 multilingue CPU | désactivée |

Les modes sont des paramètres en lecture seule. Pas de fallback vers
l'historique en mode V2 : une abstention est un résultat, pas une panne.
Une panne de chargement laisse le service V2 disponible mais incapable
de répondre (success=false, texte vide). En shadow, la panne candidat
n'empêche pas la réponse historique. Une seule instance ROS AIML à la fois.

Le shadow copie uniquement les champs du service et de sa réponse,
n'envoie aucun résultat au TTS, ne commande rien et ne publie pas les
textes dans les logs. Un worker, une requête en cours et au plus une
requête en attente ; saturation comptée et rejetée sans attente.
Comparaison exacte des deux champs de réponse, à titre informatif
seulement (reformulations historiques possibles). La contention CPU
reste possible, même si le service n'attend pas l'inférence shadow.
Arrêt borné du worker daemon sans ressource ROS détenue par celui-ci.

## Latence et provenance

- Registre, modèle vérifié SHA-256 et banque de 688 passages chargés
  une seule fois au démarrage. Même snapshot local, tokenizer rapide,
  CPU, pooling et empreinte de banque que la 3D.7A. Chargement hors
  réseau via local_files_only, sans trust_remote_code, safetensors.
- Recherche déterministe et diagnostics : aucune inférence. Recherche
  sémantique : au maximum une tentative par appel, scores conservés
  uniquement durant cet appel, même lors d'un second classement.
  Matrices normalisées, dimensions et finitude contrôlées.
- Pas de résurrection des anciennes actions ni confiance dans les
  données contextuelles non authentifiées. Pas de télémétrie réelle
  ou lots de diagnostics injectés via le service historique.
- Le référentiel V2 JSON est installé par setup.py. Pour cette étape
  de déploiement sur Qbo, la vérification des témoins source conserve
  le checkout explicite v2_source_root (par défaut ~/qbo_ws/src).
  Installation autonome sans checkout non prise en charge : rejet
  explicite si les sources sont absentes ou divergent. La provenance
  ne prouve pas l'identité des binaires réellement en exécution.
- Actualisation de l'empreinte et des lignes des quatre messages AIML
  historiques dans le registre diagnostic. Aucune phrase, règle ou
  décision existante modifiée. Les nouveaux états V2 ne sont pas
  encore des intentions de diagnostic parlées.
- Diagnostic historique conservé en legacy/shadow, diagnostic
  supplémentaire AIML V2 Status en shadow/v2 (disponibilité,
  erreurs internes, temps de traitement moyen/max, nombre d'inférences,
  compteurs shadow). En V2, Index ready=False concerne uniquement
  les index legacy ; State=READY indique le moteur V2 prêt.
  Les compteurs unsuccessful incluent les rejets normaux, à distinguer
  des erreurs internes. Métriques lues sans attendre le calcul shadow.

Référence Orin 3D.7A : encodage moyen 145,9 ms, maximum 225 ms,
chargement modèle 2,519 s, banque 6,387 s, pic RSS processus
1 554,8 MiB. Ce ne sont pas des mesures du service ROS 3D.7B.
Objectif d'essai : déterministe nettement sous 20 ms, sémantique
typiquement sous 300 ms hors contention. Mesurer sans masquer les
échecs ; aucun seuil de performance universel avant mesure réelle.

## Validation

341 tests locaux : 338 réussis, 3 ignorés (ROS/FAISS réel indisponible).
8 nouveaux tests : matrices, mémorisation intra-requête, absence de
retry, déterminisme sans inférence, réutilisation, queue bornée,
absence de fallback et réponse legacy exclusive en shadow.
Le modèle réel, l'installation colcon et les services ROS ont été validés sur Qbo (voir clôture ci-dessous).

### 1. Compilation hors venv

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-runtime-integration
git pull --ff-only
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
```

### 2. Benchmark réel sur les fichiers installés (AIML arrêté)

```bash
cd ~
SHARE=$(ros2 pkg prefix --share qbo_driver)
find "$SHARE/config/knowledge_v2" -name '*.json' -print
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.qbo_aiml.runtime_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d6b.json" \
  --json > "$HOME/aiml_phase3d7b.json"
```

Attendu : safety_gate=true, 1 943/1 943, zéro erreur interne, au
plus une inférence par appel, aucune pour les diagnostics. Le rapport
distingue la latence sans calcul, sémantique et diagnostic. Le benchmark
est en lecture seule et ne charge pas les index FAISS historiques.

### 3. Comparaison ROS isolée

Dans un terminal avec le venv AIML déjà activé, lancer chaque mode
séparément, en arrêtant le précédent par Ctrl-C :

```bash
MODE=legacy  # puis shadow, puis v2
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml \
  -p engine_mode:="$MODE"
```

Dans un second terminal avec le même venv et overlay sourcé :

```bash
MODE=legacy  # même valeur que le terminal 1
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_$MODE.json"
ros2 topic echo /diagnostics --once
```

La mesure utilise un client ROS persistant, sans temps de démarrage
de ros2 service call, sans TTS ni SBE. En shadow, demander le diag après
quelques secondes pour observer les comparaisons terminées. Des drops
sont autorisés en rafale, pas de blocage. En V2 les demandes techniques
non alimentées restent sans valeur réelle et les diagnostics inconnus
renvoient false + texte vide. Enfin tester le paramètre
-p v2_model_dir:=/tmp/qbo_absent en mode v2 : services disponibles,
diag erreur, aucune réponse historique. Ne pas déplacer le modèle réel.

Comparer la génération historique avant/après, aucune vectorisation
requise. Rétablissement par relance en legacy. Ne pas modifier le
SBE ou le venv. Fusion autorisée après validation sur Qbo.

## Clôture sur Qbo

341/341 tests unitaires, 1 943/1 943 cas de frontière (1 462 régressions,
464 évaluations et 17 sondes), safety_gate=true, 0 erreur interne.
Sur 1 943 appels, 1 488 sans inférence et 455 avec une seule inférence.
24 rejets attendus (18 demandes invalides, 6 diagnostics inconnus).
112 cas internes historiques non représentables dans l'interface actuelle.
Pic RSS 1 543,09 Mio ; vérification/chargement 4,809 s ; banque 7,415 s.

| Chemin | Moyenne ms | P95 ms | Max ms |
| --- | ---: | ---: | ---: |
| Sans inférence | 0,095 | 0,133 | 8,905 |
| Sémantique | 168,089 | 199,746 | 239,629 |
| Diagnostic (11 appels) | 0,113 | 0,207 | 0,241 |
| Total | 39,435 | — | 239,629 |

30 allers-retours ROS par mode :

| Mode | Moyenne ms | Moyenne hors premier cycle ms | Maximum ms |
| --- | ---: | ---: | ---: |
| legacy | 77,479 | 64,733 | 362,283 |
| shadow | 80,171 | 76,429 | 143,891 |
| v2 | 45,542 | 46,640 | 150,767 |

V2 : 41,2 % de latence moyenne en moins, 27,9 % hors premier cycle.
20 appels sans inférence, 10 avec, 5 rejets diagnostiques attendus.
Shadow : 30 soumis/terminés, 0 drop, 0 erreur ; 15 réponses textuellement
identiques ; les autres correspondent aux formulations validées (identité,
indisponibilité technique, batterie faible). Pas un score de justesse
sémantique. Les deux modes sont READY et la génération legacy est inchangée.
Le test matériel du modèle volontairement absent n'a pas été rapporté.
La régression de couverture "Quel prénom portes-tu ?" (abstention dans
les deux moteurs) est reportée à l'enrichissement ciblé.

Empreintes SHA-256 des rapports reçus (fichiers de laboratoire non publiés) :
- aiml_phase3d7b.json : 73bfb5e84f1ac7121db2f188bc0257aefd4e698d24c45b4dff470fdce27b0ea6
- aiml_ros_legacy.json : fc3686b7e8fa235d0522f198758b57801d41c4c6efd23786db5f1e276962bdd6
- aiml_ros_shadow.json : cf39cba5035cb868674507e91343aacfe19826b2b3787806a2fc084a0b319173
- aiml_ros_v2.json : 85ae04072bc747976c884b1d1900dd0332da6381850eb7230a08b58a4c3db275

Clôture : legacy reste le défaut de cette version ; la phase 3D.8
prépare le basculement explicite vers V2 et la suppression progressive
du moteur historique après validation d'intégration SBE.
