# Audit AIML — phase 3D.9 : qualification finale du V2

22 décembre 2026 — qualification sur Qbo validée ; clôture autorisée (feat/aiml-v2-finalization).
Base PR #33 validée sur Qbo (402 tests, 3 453 cas, cycle ROS correct).

## Changements

V2 reste le moteur par défaut. Le node ROS et son fichier YAML activent
désormais cycle ; fixed reste une surcharge au démarrage, et le défaut
de RuntimeV2.load pour les benchmarks Python. Legacy/shadow exigent fixed ;
avec le YAML de production, spécifier les deux paramètres pour le rollback.
Aucun autre mode ni changement à chaud. Aucun nouvel accès ROS.

Les 19 réponses exclues de 3D.8D ont été relues. 16 variantes secondaires
sont corrigées et activées (joke, joke_again, day_activity, day_night,
riddle, pride, learning, evening_activity, temperament, fallibility,
vision, shyness, guess, home_preference, daytime, animal_observation).
92 intentions cycliques / 95, 190 formulations au total. Les trois
exceptions motto (ponctuation canonique), talkativeness et imagination
(capacités non qualifiées) restent fixes. La reformulation de ces
réponses canoniques est différée, afin de ne pas masquer une régression
sous un changement de référence. Aucun changement de phrase primaire
ni de question, seuil, corpus legacy, modèle ou banque 688 passages.
Le hash des réponses révisées est actualisé ; la preuve du code aiml.py
est actualisée dans le registre diagnostic sans modifier ses événements.
Les textes nouveaux sont relus mais pas encore écoutés via PicoTTS.

Le probe ROS accepte --expect-policy fixed/cycle : vérifie le paramètre
réel du node V2 via GetParameters, refuse un mode différent, vérifie
chaque résultat et retourne un code non nul si échec. La séquence attend
un node neuf sans autre client (mémoire initiale vide). Sans cette option
son comportement reste inchangé.

## Audit de compatibilité et dette legacy

Inspection en lecture seule du dépôt (recherche GitHub et lecture du
client qbo_social/qbo_social/clients/aiml_client.py et GenerateText.srv).
Le client SBE utilise /aiml/generate_text, type conversation ou diagnostic,
text, context_json, réponse success et response_text. Aucune modification
du service. ask_conversation transmet params ; en V2 ce contenu ne
constitue pas de mesure fiable ni d'autorisation. ask_diagnostic transmet
key, severity, message ; un diagnostic inconnu retourne false et texte vide,
une abstention conversationnelle valide retourne true et texte prudent.
QueryAIMLAction déclenche le TTS si succès et texte non vide ; son verrou,
polling 50 ms et timeout 8 s seront à revoir lors de l'audit SBE.
Ne pas confondre succès d'un texte et exécution d'une action.
La recherche de références au service de vectorisation a trouvé le node,
les tests, le test_engine historique et la documentation ; elle ne prouve
pas l'absence de consommateurs externes ou de configurations déployées.

FAISS, QALoader et LLMEngine sont importés dans les branches legacy/shadow,
pas lors du démarrage V2. IndexStore et answer_policy restent importés
par le node ; les outils de benchmark / migration emploient encore les
corpus data_pairs et leurs empreintes. V2 ne charge ni Qwen ni l'ancien
index FAISS ; les passages sont encodés avec le modèle multilingue E5
local vérifié, puis recherchés par produit matriciel CPU NumPy.
Les données QA historiques restent nécessaires à la vérification des
registres et de leurs migrations ; ne pas les supprimer. Le snapshot du
modèle, le service de rollback, les fichiers de legacy, le venv et
setup.py sont conservés. Le retrait définitif est reporté après audit
SBE et test des consommateurs, notamment qbo_home_intent. Aucun changement
SBE, qbo_home_intent, Whisper ou AIML venv.

## Contrat et responsabilité

AIML décide de la famille, identifie une intention, sélectionne une
formulation et s'abstient lorsque les garde-fous l'exigent.
StructuredReply V1 est un contrat interne Python seulement, pas un
service ROS ; le futur adaptateur SBE fournira la télémétrie typée et
validée provenant des contrôleurs, avec horloge locale monotone.
Le SBE possède l'orchestration, les délais de parole, les priorités,
la déduplication inter-événements, la confirmation et la permission
des actions ; AIML n'exécute rien. Les 28 champs de lecture et les
diagnostics groupés restent validés dans le contrat interne ; pas
de télémétrie réelle inventée via GenerateText.
La mémoire AIML conserve seulement les derniers indices générés par
intention, au plus 92 ; non persistante, pas d'identité ni de texte
utilisateur. Déplacer éventuellement la mémoire des annonces réellement
prononcées au SBE, après avoir défini les frontières de confiance.
Pas de modification de l'architecture SBE à ce stade.

## Qualification

405 tests recensés, 401 réussis localement, 4 ignorés faute de ROS/FAISS.
Benchmark réel : rejouer 2 221 cas fixed et 1 232 cas cycle. Comparer les
1 232 cas cycle à 3D.8D épinglé, 1 200 strictement identiques, 32 nouvelles
formulations secondaires attendues (16 intentions x 2), uniquement
response_text modifié. Les groupes changent pour les 64 passages promus.
Attendus : 3 453/3 453, safety_gate true, 555 inférences globales,
92 intentions mémorisées, 185 alternatives, 0 erreur interne.
Probe ROS : 30 demandes, 25 sans inférence, 5 inférences, 5 refus
attendus et zéro erreur interne. Cycle 1 intention mémorisée et
5 alternatives ; fixed 0/0. Aucun ordre exécuté.

### Qbo — essais

Arrêter le SBE et le node AIML ; compiler hors du venv AIML.

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-v2-finalization
git pull --ff-only
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
cd ~
SHARE=$(ros2 pkg prefix --share qbo_driver)
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.qbo_aiml.finalization_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d8b.json" \
  --variation-report "$HOME/aiml_phase3d8d.json" \
  --json > "$HOME/aiml_phase3d9.json"
```

Démarrer sans surcharge, vérifier cycle par défaut :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Autre terminal :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --expect-policy cycle --repeats 5 > "$HOME/aiml_ros_3d9_cycle.json"
ros2 topic echo /diagnostics --once
```

Arrêter puis redémarrer comme ci-dessus, avec `-p v2_response_policy:=fixed`
en plus. Exécuter :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --expect-policy fixed --repeats 5 > "$HOME/aiml_ros_3d9_fixed.json"
ros2 topic echo /diagnostics --once
```

Ne pas lancer d'autre client entre démarrage et probe. Remettre cycle
au redémarrage normal. Aucun package Python à installer, aucun index
à reconstruire. Les résultats ci-dessous autorisent le merge.


## Résultats de clôture sur Qbo — 22 décembre 2026

Code qualifié : fa537d3c090980dd38f4ccd080935ce63bbb83e1.
405/405 tests rapportés réussis par Sylvain sur le Jetson Orin NX,
3 453/3 453 cas vérifiés dans le benchmark JSON (2 221 fixed + 1 232
cycle), 1 200 cas cycle identiques et 32 alternances revues.
Les trois rapports ont safety_gate=true. 3 643 requêtes globales
(incluant 190 appels de référence), 3 088 sans inférence, 555 avec,
62 refus attendus, zéro erreur interne, 92 intentions mémorisées et
185 alternatives. Le modèle et les 688 passages sont inchangés.

| Mesure (ms) | Cycle | Fixed |
|---|---:|---:|
| ROS moyenne, 30 appels | 24.75 | 26.57 |
| ROS maximum | 150.38 | 181.47 |
| Interne AIML moyenne | 21.42 | 25.06 |
| Interne AIML maximum | 149.31 | 180.47 |
| ROS moyenne hors question inconnue (25 appels) | 3.97 | 1.68 |

Les deux probes valident 30/30 comportements attendus, dont cinq
refus de diagnostics inconnus, et zéro erreur interne. Les diagnostics
sont READY/OK, modèle épinglé, banque SHA256
9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7,
legacy inactif. Cycle : 92 intentions cycliques, une mémorisée,
cinq alternatives ; fixed : 92, zéro, zéro.
Écart de latence faible face à 3D.8D ; cinq répétitions par catégorie
ne permettent pas de conclure à une différence de performance.
Pas de validation de charge simultanée ni de délai de bout en bout
Listen/SBE/TTS, ni de test auditif des nouvelles formulations.

Empreintes des rapports conservés par Sylvain (SHA256 des fichiers reçus) :

- aiml_phase3d9.json : 1debcf6e340952acc3784431430e0f999f50b0b892cd147af4eb0f98013142ce
- aiml_ros_3d9_cycle.json : fc20fb27205ca23528e3dc93b4898470f83888a09e62de2407048d60431782c2
- aiml_ros_3d9_fixed.json : 314bbfdb6e1bb2661c737cb3f7d875a0b623f33f12700b6267cf72527dbea745

Conclusion : qualification autonome AIML V2 clôturée et merge autorisé
par Sylvain. Cycle par défaut ; fixed reproductible ; conservation
temporaire du legacy sans activation automatique jusqu'à audit des
consommateurs. Prochaine étape QBoard2. Environnements Python et SBE
inchangés.
