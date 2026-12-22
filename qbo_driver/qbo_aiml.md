# qbo_aiml — Documentation opérationnelle V2

État 3D.9 validé sur Qbo le 22 décembre 2026 : 405 tests, 3 453 cas benchmark et 60 comportements ROS attendus validés. Pour l'ancien moteur FAISS/Qwen,
voir [documentation historique](https://github.com/SylvainZZ/Qbo_A608-Orin-Nx16G_ROS2/blob/8435a0ba5c435e77c0e0e691346d7994106539e8/qbo_driver/qbo_aiml.md).

## Architecture

AIML est un moteur de compréhension et de formulation, pas un contrôleur
d'action. Les intentions exactes, lectures et diagnostics déterministes
ne demandent pas d'inférence. Une requête nécessitant le chemin
sémantique utilise au plus une inférence multilingue E5-small, sur CPU,
avec vectorisation de la banque au démarrage (688 passages, empreinte
validée). Aucun LLM génératif dans V2. Les données de migration, les
sources contrôlées et les empreintes des fichiers modèles sont vérifiées
avant disponibilité. Le moteur s'abstient plutôt que d'inventer une
réponse. Pas de fallback automatique vers legacy.

Référentiel : config/knowledge_v2/{conversation,technical_reads,actions,
diagnostics}, validé contre data_pairs. 95 intentions conversationnelles,
190 formulations, 92 intentions alternantes dans la phase 3D.9.
La mémoire de présentation est locale et non persistante, indexée par
intention, partagée entre les deux contrats.

## Démarrage (ROS2 Humble, venv AIML existant)

```bash
source ~/qbo_ws/install/setup.bash
source ~/venvs/aiml/bin/activate
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Paramètres de démarrage : engine_mode=v2, v2_response_policy=cycle
(default opérationnel 3D.9), embedding_batch_size=32, v2_source_root,
v2_model_dir (snapshot épinglé dans YAML). Pour un test reproductible
ajouter `-p v2_response_policy:=fixed`. Le défaut Python de RuntimeV2.load
reste fixed. Aucune modification de l'environnement Python nécessaire.

Rollback explicite temporaire : `-p engine_mode:=legacy -p v2_response_policy:=fixed`
ou shadow avec fixed ; dépendances et génération historiques doivent
exister. Aucun retrait avant qualification avec les consommateurs.
Ne pas supprimer les corpus historiques ni les index de rollback.

## Interface ROS existante

`/aiml/generate_text`, qbo_msgs/srv/GenerateText :
type (conversation/diagnostic), text, context_json -> success, response_text.

- conversation : texte reconnu ou abstention prudente ; success ne
  signifie ni certitude ni autorisation d'action. Les params JSON
  ne sont pas une source fiable de télémétrie ; les lectures sans mesure
  validée annoncent l'indisponibilité.
- diagnostic : context_json avec key (hardware_id|status_name), severity
  et message, reconnaissance déterministe. Un événement non reconnu
  retourne false et texte vide.
- erreur d'infrastructure ou enveloppe malformée : false, texte vide.
- aucune exécution matérielle, aucune publication vers TTS.

`/aiml/vectorize_index` (std_srvs/Trigger) est conservé pour la
compatibilité de service ; en V2 retourne explicitement false.
En legacy seul, les index persistants restent utiles.

`/diagnostics` : qbo_aiml: AIML Status, READY / UNAVAILABLE / DEGRADED,
mode, banque, compteurs, politique de réponse, mémoire et erreurs.
Les temps internes diffèrent des aller-retours ROS. Un refus attendu
n'est pas une erreur interne.

## Contrat interne structuré V1

RuntimeV2.handle_structured accepte Utterance ou DiagnosticBatch, avec
TelemetrySnapshot séparé. StructuredReply conserve famille, intention,
raison, chemin, mesure validée ou synthèse des événements, et
authorized/executed toujours false. Les données doivent provenir d'un
adaptateur de confiance ; un objet Python n'authentifie pas une source.
Horloge monotone locale, fraîcheur et provenance contrôlées. Aucune
exposition ROS de cette interface actuellement. Le futur SBE possède
la coordination, la confirmation des actions, l'arbitrage des annonces
et leur mémoire réelle. Voir [contrat 3D.8C](docs/audit_aiml_phase3d8c.md)
et [mémoire 3D.8D](docs/audit_aiml_phase3d8d.md).

## Validation et maintenance

Voir [qualification 3D.9](docs/audit_aiml_phase3d9.md) pour les commandes
de compilation, tests, références épinglées et probes avec contrôle
du mode. Pas de changement de modèle, d'index ou de venv. Toute évolution
de formulation requiert revue du registre et nouvelle validation.
Les anciens documents de phases sont des états historiques, pas des
instructions de lancement actuelles.
