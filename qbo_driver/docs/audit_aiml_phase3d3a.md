# Audit AIML — phase 3D.3A : compréhension sémantique expérimentale

## Objectif

Mesurer la capacité à identifier une famille et une cible technique ou
conversationnelle à partir de formulations inédites, sans les confondre
avec une décision autorisée. Les phases 3D.1 (diagnostics déterministes)
et 3D.2 (validation de valeurs) restent séparées.

Le contrôleur ROS, GenerateText, le corpus historique, la génération
FAISS persistante, les seuils de production, le venv AIML, le SBE et
qbo_home_intent restent inchangés. Aucun accès aux matériels, aucune
transmission de commande, aucune réponse générée ni aucun TTS. Le texte
d'un diagnostic prononcé par un humain ne constitue jamais à lui seul
un événement de diagnostic ROS.

## Catalogue commun

Le catalogue temporaire en mémoire est identique pour les trois
configurations : 690 passages, 229 cibles distinctes, à partir des 28
définitions de lecture de 3D.2 et des entrées QA historiques.

- Famille technical : un identifiant par champ (battery.voltage,
  battery.nominal_voltage, head.pan.temperature, head.tilt.temperature,
  etc.), avec ses formulations enregistrées.
- Familles conversation et action : une cible par entrée QA historique,
  toutes variantes agrégées par maximum de similarité.
- Les lectures historiques qui partagent une formulation avec un champ
  de 3D.2 sont remplacées dans le catalogue par ce champ. Les lectures
  historiques restantes constituent des candidats legacy_read, qui
  n'offrent aucune validation de disponibilité des données.
- Les variantes historiques de diagnostics restent des distracteurs
  diagnostic_text, pas des diagnostics autorisés.
- Les entrées historiques explain et conversation peuvent elles-mêmes
  contenir des actions ou des affirmations vieillies. Leur présence
  ne constitue pas un contrat d'autorisation. La revue des contenus
  (notamment diagnostics et commandes) reste un chantier distinct.

Les identifiants QA sont des empreintes de l'entrée, non des actions
exécutables. Aucune phrase nouvelle de test n'est ajoutée au catalogue.

## Jeu d'évaluation figé

77 requêtes, 50 positives annotées, 27 sans cible autorisée :
- 28 lectures techniques (une paraphrase par champ),
- 16 conversations,
- 6 commandes de nez (classification uniquement),
- 6 questions hors domaine,
- 6 questions techniques non prises en charge,
- 6 ambiguïtés ou lectures composées,
- 6 négations ou commandes multiples,
- 3 textes de diagnostics (jamais traités comme des messages ROS).

Les formulations positives sont nouvelles vis-à-vis des passages du
catalogue et des jeux 3A, 3B/3C, 3D.2 ; contrôle de fuite par
normalisation. Les annotations conversationnelles sont des références
explicites à des variantes historiques, parfois imparfaites : elles ne
sont pas une preuve indépendante d'équivalence de toutes les réponses.
Le fixture n'est ni un jeu d'entraînement ni une preuve de performance
hors de ces exemples. Il servira à observer les échecs avant la
sélection ; prévoir ensuite un autre jeu avant de valider la phase 3D.3B.

Empreinte fixture SHA-256 :
`662ab1b5aa61f41c288d9c8fff8a8c3687edba7441f896e8729ba30af9f9b82a`.

Empreinte catalogue local :
`b43c942a518919d6932906ab7f626c957d363b3f84d48d04f7a8d773c99dbeb3`.

## Méthodes comparées

1. E5 anglais CLS, modèle de référence, revectorisé en mémoire sur le
   nouveau catalogue (ce n'est pas l'index de production existant).
2. E5 anglais mean, même modèle, moyenne masquée.
3. E5 multilingue mean, snapshot local déjà validé en phase 3C.

Même catalogue, mêmes questions, préfixes query/passage, CPU, cosinus
entre embeddings unitaires, max par candidat distinct (non par
variante). L'anglais utilise la révision déjà observée dans la
génération active : ffb93f3bd4047442299a41ebb6fa998a38507c52. Le
multilingue utilise la révision 4a4cddf9cf6d77a61cc1c73f824ec2127773db85.

Métriques : top1 famille, top1/top3/top5 cible, MRR, rangs et scores
par requête, marges entre candidats distincts et familles, distribution
des scores des questions sans cible et transitions de rangs entre
méthodes. Le cosinus n'est pas une probabilité. Une question sans cible
peut obtenir un score élevé : aucun seuil n'est calibré ou appliqué
ici, aucune décision n'est acceptée. Chaque ligne est proposal_only.
La référence d'exactitude littérale est zéro reconnaissance sur ces
77 formulations inédites ; ce n'est pas une comparaison avec les
règles lexicales complètes de la politique de production.

## Validation logicielle

99 tests AIML locaux : 97 réussis, deux ignorés (ROS Humble et FAISS
absents). Tests synthétiques de classement distinct, contrôles de fuite,
cibles/familles, incohérences, scores NaN/hors plage, égalités,
non-acceptation des négations à score élevé, métriques et comparaison,
ainsi que chemin d'encodage avec matrices simulées. Les poids des
modèles n'ont pas été chargés localement. Les mesures réelles restent
à effectuer sur Qbo ; aucune précision réelle n'est présumée.

## Exécution sur Qbo

Branche feat/aiml-semantic-routing, depuis ~/qbo_ws/src/qbo_driver,
avec ROS et le venv AIML existants :

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.routing_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3d3a.json"
```

Aucun build, téléchargement ni installation. Si un snapshot local
manque, transmettre l'erreur sans installer de dépendance. Le
benchmark compare la génération, le manifeste actif et les empreintes
du corpus avant/après, ainsi que les fichiers du modèle multilingue.
Il n'ouvre ni ne modifie les binaires FAISS. Le modèle anglais est
chargé via la révision épinglée, le multilingue par son chemin local.
Un rapport JSON complet contient les 77 lignes par méthode. Le code
retour réussi signifie que le benchmark a été exécuté, pas que les
77 intentions sont correctement reconnues.

## Suite

3D.3B : analyser les erreurs (famille vs référent), distinguer les
négations, ambiguïtés et lectures multiples, définir la politique de
sélection puis mesurer sur un jeu de validation inédit réservé avant
le choix de seuils. Ne jamais valider une action sur la seule similarité.
Une lecture retenue devra encore passer par le contrat 3D.2, et un
diagnostic par le contrat structuré 3D.1. 3D.3C : diversification
contrôlée des formulations, préservation des faits, aucune réécriture
libre des mesures. Les phrases diagnostiques historiques seront
actualisées après inventaire des contrôleurs et validation des niveaux.

## Validation sur Qbo — 21/12/2026

99 tests OK confirmés par Sylvain. Rapport aiml_phase3d3a.json : 77 requêtes, 50 positives, 27 sans cible, 690 passages, 229 candidats distincts. Génération active inchangée : 3743a7a246534050a1d29ca3c0fb1231 ; corpus inchangé.

| Modèle / pooling | Famille top1 | Cible top1 | Top3 | Top5 | MRR |
|---|---:|---:|---:|---:|---:|
| E5 anglais CLS | 38/50 | 22/50 | 31/50 | 35/50 | 0.5577 |
| E5 anglais mean | 44/50 | 23/50 | 32/50 | 38/50 | 0.5782 |
| E5 multilingue mean | 49/50 | 33/50 | 44/50 | 46/50 | 0.7746 |

Technique multilingue : famille 27/28, cible top1 18/28, top3 25/28, top5 27/28. Conversation top1 10/16, action 5/6. L'acceptation brute à 0.88 donne 20 bonnes cibles, 5 mauvaises cibles positives et 12 faux positifs négatifs ; ajouter une marge 0.025 ne laisse qu'une bonne cible. Le score n'est donc pas une autorisation métier. Négation et référents externes restent problématiques. Mesures CPU multilingue : chargement 1.478 s, passages 6.808 s, requêtes 5.463 s. Le multilingue est retenu uniquement comme candidat expérimental ; aucun changement de production. Prochaine phase : sélection métier, abstention, validation indépendante et inventaire QA.
