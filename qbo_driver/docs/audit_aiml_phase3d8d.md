# Audit AIML — phase 3D.8D : diversité contrôlée et mémoire de présentation

22 décembre 2026 — candidat à valider sur Qbo. Base PR #32
(3D.8C, 388 tests, 2 221 cas, 30 requêtes ROS, aucune erreur interne).
Aucune modification de venv, modèles, index, SBE, Listen, TTS,
message/service ROS ou banque sémantique (688 passages).

## Objectif

La décision du routeur est indépendante de sa formulation vocale.
Le mode **fixed** reste le défaut reproductible. Avec **cycle**,
le moteur sélectionne alternativement deux réponses déjà relues
pour une intention conversationnelle reconnue, sans appel au modèle
supplémentaire, sans réécriture générative et sans modifier la décision.

- 95 intentions, 190 formulations existantes inspectées.
- 76 intentions autorisées à alterner ; 19 restent fixes.
- Le registre `response_variants.json` décrit les décisions et motifs pour
  les 95 intentions et épingle l'empreinte de leurs paires de réponses.
  Toute modification de ces textes impose une nouvelle revue explicite.
- La première formulation demeure identique au résultat de 3D.8C.
  Les secondes formulations écartées perdent notamment des réserves
  sur les capacités, répondent moins directement ou contiennent une
  ponctuation à retravailler pour PicoTTS. Aucune réécriture du corpus
  dans cette phase ; les formulations fixes seront revues séparément.
- Les lectures techniques (valeur, unité, fraîcheur, provenance), diagnostics,
  refus, actions en quarantaine et échecs restent strictement identiques.
  Même intention, même chemin, mêmes indicateurs de sûreté.
- En cas de registre incomplet ou modifié, le runtime ne devient pas READY.
- `v2_response_policy` est un paramètre ROS de démarrage, non mutable
  à chaud. Valeurs fixed et cycle. Le mode shadow/legacy exige fixed.

## Mémoire de présentation

`PresentationMemory` dans `response_variation.py` est indépendante
du routeur, de l'encodeur et de ROS. Elle conserve au maximum 76
identifiants canoniques et leur dernier indice de variante choisi.
Séquence 0,1,0,1 par intention ; deux intentions ont des cycles
indépendants. Les contrats GenerateText et StructuredReply partagent
la même instance et la sélection intervient sous le verrou runtime
après validation du résultat. Les erreurs, refus et lectures ne
consomment pas de variante. En fixed, aucune mémoire n'est alimentée.

`runtime.variation.memory.snapshot()` renvoie une copie indépendante
du dictionnaire, accessible seulement dans le processus. Aucun texte
utilisateur, identité personnelle, état technique, historique vocal,
date, fichier ou donnée persistante. Réinitialisation au redémarrage.
Il s'agit des réponses **produites**, pas de la preuve qu'une annonce
a été prononcée. Une réponse annulée avant TTS a néanmoins consommé
sa variante. La mémoire n'est pas encore une mémoire sociale.

Le futur SBE pourrait posséder la mémoire des annonces réellement
prononcées, des événements récents et du contexte de conversation.
On décidera au moment de l'audit des consommateurs, des droits d'accès,
de l'expiration et du transport ; aucun nouveau topic/service ni
interface réseau n'est ajouté ici. Ne pas confondre ce contexte avec
la provenance des mesures ou une autorisation d'action.

Diagnostic V2 ajoute :
- Response policy
- Presentation cyclic intents
- Presentation remembered intents
- Presentation alternate replies

La preuve SHA256 du fichier aiml.py et les quatre lignes témoins de
diagnostic legacy sont actualisées, sans modification de leur contenu
ni du référentiel des événements.

## Validation

Tests unitaires de couverture du registre, mode fixe, cycle indépendant,
rejet des changements non revus, copie mémoire, politique ROS et
380 appels couvrant les 95 intentions dans les deux contrats sans
inférence. En local, 850 anciens résultats déterministes hors conversation
rejoués à l'identique en mode cycle (25 refus attendus, 0 erreur interne).

Le benchmark réel rejoue le test complet 3D.8C en mode fixed
(2 221 cas, 554 inférences), puis teste 380 réponses (304 cycliques,
76 exclues), 850 gardes historiques et une paire sémantique/exacte
partageant la mémoire. Attendu : 1 232 cas supplémentaires,
une seule inférence dans cette série (la demande sémantique),
aucune inférence pour la variation. Les compteurs globaux du
benchmark incluent aussi 190 appels de référence exacts (deux contrats
par intention), nécessaires à la comparaison des champs.

### Qbo — compilation et tests

Arrêter le moteur AIML et le SBE ; compiler hors du venv AIML.

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-v2-response-variation
git pull --ff-only
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
```

Benchmark, moteur arrêté :

```bash
cd ~
SHARE=$(ros2 pkg prefix --share qbo_driver)
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.qbo_aiml.response_variation_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d8b.json" \
  --json > "$HOME/aiml_phase3d8d.json"
```

Référence d'entrée : bien utiliser le rapport 3D.8B épinglé, comme
pour 3D.8C. Aucun téléchargement ni vectorisation.

Terminal 1 en mode normal :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Terminal 2 :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_3d8d_fixed.json"
ros2 topic echo /diagnostics --once
```

Arrêter le terminal 1 (Ctrl-C), puis redémarrer en cycle :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml \
  -p v2_response_policy:=cycle
```

Terminal 2 :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_3d8d_cycle.json"
ros2 topic echo /diagnostics --once
```

Chaque probe = 30 demandes, 25 sans inférence, 5 inférences, 5 refus
attendus, aucune erreur interne. Deux questions d'identité consécutives
partagent le même cycle : en fixed, 10 réponses canoniques ; en cycle,
5 canoniques pour identity et 5 secondes variantes pour paraphrase.
Attendu en cycle : 1 intention mémorisée, 5 réponses alternatives ;
en fixed : 0, 0. Si d'autres clients interviennent, ces compteurs
peuvent naturellement différer. Le probe ne demande aucun mouvement
et ne déclenche pas le TTS. Comparer les temps sur l'Orin avant merge.

## Validation définitive sur Qbo — 22 décembre 2026

402/402 tests confirmés. Benchmark aiml_phase3d8d.json (SHA256
ac92772ef900b80607026c35940602fceb9d9768ccbf79383af531086ad98ff4) :
3 453/3 453 scénarios, safety_gate true, 1 981 résultats historiques
identiques. 76 intentions mémorisées, 153 variantes alternatives,
555 inférences au total (dont une pour la nouvelle paire sémantique),
0 erreur interne. Les 3 643 requêtes instrumentées incluent 190 appels
exacts de référence. Moyenne cycle déterministe 0,119 ms.

Probe fixed (SHA256 f63f7f3c7802f3fb183599fd6a72c6a39624d0fe007c8002565846141a6fd85a) :
30 demandes, 25 sans inférence, 5 refus attendus, 0 erreur interne ;
aller-retour ROS moyen 22,783 ms. Le premier probe nommé cycle a
été effectué en mode fixed, confirmé par le paramètre ROS et le diagnostic ;
il ne qualifie pas le cycle. Redémarrage explicite avec
v2_response_policy:=cycle, puis probe définitif (SHA256
9875357fabf50a648363984d778c9bff0aa77300c36c012c98502a8a97786640) :
30 demandes, 25 sans inférence, 5 inférences, 5 refus attendus,
0 erreur interne, 1 intention mémorisée, 5 variantes alternatives
sur 10 réponses d'identité ; A/B répété cinq fois. Toutes les autres
réponses sont identiques au fixed. Moyenne ROS 23,159 ms, maximum
144,959 ms ; moyenne interne 21,668 ms, maximum 139,160 ms.
Banque inchangée, READY. Merge autorisé par Sylvain.
