# Audit AIML — phase 3D.8C : contrat structuré V1

22 décembre 2026 — candidat à valider sur Qbo.
Base PR #31, 3D.8B validée (366 tests, 1 981/1 981 cas, ROS 25/30
sans inférence). Aucun changement du SBE, des messages/services ROS,
du modèle, du catalogue, des seuils, du venv ni des index.

## Objectif et frontière de confiance

Le nouveau module `structured_contract.py` et la méthode
`RuntimeV2.handle_structured(request, snapshot=...)` sont utilisables
**uniquement en Python, dans le processus du moteur**. Aucun nouveau
service ROS, topic, abonnement ou client, aucun accès matériel, aucun
envoi au TTS. Le service GenerateText conserve exactement sa signature,
ses réponses et son comportement fail-closed. Le JSON client ne permet
toujours pas d'injecter une mesure, un statut groupé ou une autorisation.
La banque E5 reste 688 passages, empreinte inchangée.

Ce contrat prépare les adaptateurs du futur SBE, mais ne les implémente
pas. Un objet typé, un identifiant source et un timestamp sont des
données, pas une preuve d'identité du producteur. Seul un adaptateur
interne de confiance pourra constituer la télémétrie à partir de
sources ROS effectivement contrôlées. L'authentification, la conversion
des horloges, la gestion du cache et l'invalidation à la déconnexion
restent à concevoir lors de l'intégration. Aucune valeur réelle n'est
publiée ou supposée par cette phase.

## Contrat V1

| Entrée | Champs |
| --- | --- |
| Utterance | text, version=1 |
| DiagnosticBatch | observations: tuple, version=1 |
| DiagnosticObservation | key, severity (ok/warn/error/stale), message, observed_at_s |
| TelemetrySnapshot (séparé) | samples: tuple de TelemetrySample |
| TelemetrySample | field_id, source, key, unit, value, observed_at_s, valid, frame |

Dataclasses immuables, validation stricte des types à l'entrée ; un
dict, un mauvais numéro de version, une liste mutable, un champ
inconnu ou répété sont refusés. La télémétrie ne fait pas partie
du texte ou de l'enveloppe de question.

StructuredReply : version, success, response_text, family, intent_id,
reason, path, telemetry (facultatif), diagnostics (facultatif),
authorized=False et executed=False. Aucun identifiant ou argument
d'action exécutable n'est fabriqué ; la reconnaissance d'action
reste action_unconfirmed, le SBE devra décider indépendamment.

**success signifie « résultat valide traité », pas « information
disponible » ni « action effectuée ».** Un lot valide non reconnu
peut donc retourner success=True, reason=unrecognized et une
formulation prudente, tandis que le service historique continue à
retourner success=False pour un diagnostic inconnu. Le SBE décide
seul si le résultat mérite une annonce. Un lot contradictoire,
malformé ou hors délai est refusé avec texte vide.

## Lectures

Réutilisation du classificateur V2 et du validateur read_field.
28 champs enregistrés, contrôle source/key, unité, valeur/borne,
type exact, validité, repère quand requis, âge maximal par champ
(0,5 s à 3 s selon le registre). Aucun calcul d'autonomie ou de
mesure non enregistrée. Une mesure validée retourne son échantillon
et le texte, par exemple (données SYNTHÉTIQUES) :

- battery.voltage, source Qboard_3|Battery Controller, key Voltage (V),
  unité V, valeur 12.63 -> « La tension actuelle de ma batterie est
  de 12,63 V. »
- si sample absent, périmé, invalide ou incompatible : texte
  d'indisponibilité 3D.8B, raison précise et aucun échantillon en sortie.

Toutes les observations sont datées dans le domaine **monotonic
local du processus consommateur**. L'horloge de référence est lue
par l'adaptateur, jamais fournie dans la question. Aucun timestamp
futur ; nouvelle validation juste avant la réponse pour éviter de
parler d'une mesure expirée pendant l'inférence. Une mesure future
au début reste rejetée même si elle devient temporellement plausible
pendant la requête. Pas de garantie de fraîcheur après la remise
au futur SBE/TTS : le consommateur devra recontrôler l'âge.

## Diagnostic groupé

1 à 16 observations, fenêtre maximale de 5 s (proposition V1 interne,
à confirmer à l'audit SBE). La sévérité stale n'est pas l'âge :
un diagnostic récent signalant des données périmées est valide.
Un timestamp invalide refuse tout le lot, jamais de suppression
silencieuse d'un statut. Validation également avant la réponse.

Réutilisation de la synthèse déterministe validée 3D.5, sans
inférence. Résumé : nombre reçu/unique, doublons, fusions, inconnus,
niveaux, incertitude, événements, segments vocaux, indices de source
et timestamps de chaque observation. Les messages bruts inconnus
ne remontent pas dans la réponse. Les deux erreurs de lecture
de registre pan/tilt peuvent former une seule phrase en conservant
les deux événements distincts. Aucune politique de priorité, délai
de prise de parole, notification, répétition, acquittement ni
corrélation temporelle inter-lots : responsabilité SBE.

## Runtime et validation

Les deux interfaces utilisent un verrou, un encodeur, un cache
de scores limité à la requête et les mêmes compteurs, sans double
inférence. Le nouveau contrat est non exposé par le node ROS.

22 nouveaux tests unitaires (388 recensés, 384 réussis localement,
4 ignorés faute de composants ROS/FAISS). Rejeu local : 1 526
cas historiques sans inférence + 141 nouveaux cas déterministes,
1 667/1 667. Les inférences réelles doivent être vérifiées sur Orin.

Benchmark 3D.8C : rapport Qbo 3D.8B épinglé par SHA256, 1 981
résultats wire strictement identiques, même nombre d'inférences
pour chaque cas ; 29 lectures exactes (28 champs), 99 lectures
sémantiques précédemment reconnues, 91 lots de diagnostics
(avec les attentes indépendantes de la synthèse), 11 rejets
de télémétrie, 7 rejets d'enveloppe, 1 action en quarantaine,
1 identité et 1 vérification de l'isolation du wire. Total 2 221.
Mesures entièrement SYNTHÉTIQUES, pas de liaison au matériel.
Les 99 lectures sémantiques doivent continuer à faire une seule
inférence ; 554 inférences au total. Une expiration réelle pendant
le benchmark est un refus légitime du moteur mais fera échouer
le scénario attendu de lecture fraîche : examiner le temps mesuré.

### Essais sur Qbo

SBE arrêté ; compiler hors du venv AIML :

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-v2-structured-contract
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
python -m qbo_driver.qbo_aiml.structured_contract_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d8b.json" \
  --json > "$HOME/aiml_phase3d8c.json"
```

Attendus : 2 221/2 221, safety_gate true, 0 erreur interne,
1 981 anciens cas strictement identiques. Les 99 cas supplémentaires
sémantiques ne requièrent pas une nouvelle vectorisation.

Terminal 1 (mode normal, inchangé) :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Terminal 2 :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_3d8c.json"
ros2 topic echo /diagnostics --once
```

30 demandes, 25 sans inférence, 5 avec, 5 refus attendus, READY,
banque 688 passages. Ce probe contrôle la non-régression ROS ;
il ne teste pas une télécommunication SBE qui n'existe pas encore.

## Suite

3D.8D : diversité contrôlée des formulations statiques, mode
déterministe de référence conservé. Lors de l'audit SBE : définir
le véritable transport authentifié ou isolé, adapter les sources
et horloges, organiser les événements et les annonces, puis
qualifier Listen/AIML/TTS conjointement avant retrait du legacy.

## Validation sur Qbo — 22 décembre 2026

388/388 tests confirmés par Sylvain. Rapport aiml_phase3d8c.json
(SHA256 10b4bbe2e29dfb0c66dfc95e52bdf8febe6dbbf13359f96512f09ece6f925865) :
2 221/2 221, safety_gate true, 1 981 résultats historiques identiques,
554 inférences, 1 667 sans inférence, 0 erreur interne. Les 37 refus
sont attendus. Moyenne 38,175 ms, maximum 223,073 ms.
Probe ROS aiml_ros_3d8c.json (SHA256
8cf5d85c76242a0641f56f8a183bcbd17d7fd75232e284391274f40578795cc3) :
30 demandes, 25 sans inférence, 5 inférences, 5 refus attendus,
0 erreur interne. Moyenne interne 23,146 ms, maximum 166,732 ms,
aller-retour ROS moyen 25,644 ms. Démarrage 12,189 s, banque 688
passages inchangée, READY. Validation du contrat interne, pas encore
intégration au SBE. Merge autorisé par Sylvain.
