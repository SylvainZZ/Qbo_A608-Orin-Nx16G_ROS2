# Audit AIML — phase 3D.6B : désambiguïsation conversationnelle

Base : PR #26, merge f2a7df6c10b59a8bf364ef3f00ca69d391b00a49.
3D.6A validée sur Qbo : 287 tests, 1574 scénarios déterministes, 99/127
lectures positives, 21/64 conversations, 193/193 négatifs rejetés.

## Contrat expérimental

DialogDisambiguationRouter étend TechnicalDisambiguationRouter sans
modifier les contrats techniques, diagnostics, actions, réponses exactes,
corpus, référentiel, index, modèle ni service ROS de production.

La seconde passe conversationnelle ne traite que les refus
ambiguous_dialog et no_lexical_or_topic_support, après tous les
garde-fous historiques. Elle exige une question simple avec référence
explicite au robot et signe interrogatif. Un seul concept canonique doit
être identifié par une signature et un vocabulaire fermé (mots fonctionnels
et lexique du thème). Les signatures portent sur des unités de sens,
p.ex. émotions ressenties par le robot vs intérêt pour les sentiments des
humains, apprendre vs poser des questions, apprécier vs observer
les animaux, tempérament optimiste vs personnalité. La présence d'un
mot-clef isolé ne suffit pas lorsqu'un autre terme sort du périmètre.

La proposition doit être dans le top 5, de score >= 0,84, de retard
<= 0,020 sur le premier ; aucune intention non canonique, technique,
action, diagnostic ou historique ne peut être écartée dans la fenêtre
de concurrence (tous candidats distincts, pas seulement top 5).
L'embedding et le classement sont revalidés. La réponse est la première
variante statique du référentiel ; aucune génération, mémoire personnelle,
action, observation ou promesse de confidentialité n'est ajoutée.

Les réponses conversationnelles sémantiques déjà admises font
également l'objet d'un contrôle de périmètre : soit le même ID a une
signature unique, soit abstention. Les intentions sans signature restent
disponibles en exact seulement dans ce candidat. Ce choix conservateur
peut réduire la couverture de formulations non testées, mais préserve
les 21 réponses conversationnelles validées en 3D.6A. Les lectures, même
en cas de conflit, restent strictement celles du routeur 3D.6A. Pas
de modification générale des seuils ni d'exception aux refus de sécurité.

## Validation

- 1574 scénarios déterministes et 384 essais sémantiques antérieurs :
  conservation exacte des résultats, sauf les abstentions positives
  conversationnelles récupérées vers leur ID attendu. Aucun changement de
  lecture technique, action ou diagnostic. Le rapport réel de 3D.6A
  est requis pour comparer le rejeu de la référence.
- 60 sondes de conception (24 positives, 36 négatives) ; les 36 négatives
  stressées avec chaque ID conversationnel et technique à score 0,97.
- 20 nouvelles requêtes réservées après fixation de la politique
  (10 positives et 10 négatives), sans ajout au corpus ni réglage d'après
  leurs résultats. Le contrôle minimal d'utilité exige une récupération
  sur le jeu antérieur et le jeu réservé.
- Total 2038 scénarios : 1574 + 464. Zéro fausse acceptation, mauvaise
  sélection, régression historique, erreur d'embedding ou autorisation/exécution
  exigé sur le benchmark réel. Les abstentions positives restent séparées.
- 21 nouveaux tests unitaires (308 attendus sur Qbo). Rejeu local des
  top 5 historiques : conversations 47/64 contre 21/64, soit 26
  récupérations additionnelles ; 193/193 négatifs et 1574/1574
  déterministes inchangés. Les deux routeurs reconstruits gardent
  les mêmes décisions techniques. En revanche le rejeu tronqué de
  3D.6A reconstitue 100/127 lectures au lieu des 99/127 observées
  (un concurrent proche au-delà du top 5 n'est pas disponible). Le
  contrôle historique doit donc être effectué avec les embeddings réels
  et la banque complète sur Qbo, pas avec les scores tronqués.
  Les nouvelles demandes ne sont pas mesurées localement.

## Reproduction sur Qbo

Depuis le venv AIML déjà fonctionnel :

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.dialog_disambiguation_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --previous-report "$HOME/aiml_phase3d6a.json" \
  --json > "$HOME/aiml_phase3d6b.json"
```

Le benchmark réemploie le chargeur hors ligne, l'inférence CPU
en mémoire et le contrôle d'intégrité de 3D.5C/3D.6A. Aucune
compilation, vectorisation, installation, écriture d'index ni lancement
du node ROS/SBE. Un rapport JSON est émis avant un code retour 1 si un
critère de sûreté/utilité échoue. La fusion est conditionnée à l'analyse du rapport réel (voir clôture).

## Clôture — validation réelle sur Qbo, 21 décembre 2026

Rapport `aiml_phase3d6b.json` fourni par Sylvain, SHA-256
`d7535f9c739ebb679d9fdda85cd8ad054547991a4f350ba81a4f09ef05b05f44`.
308/308 tests unitaires confirmés sur Qbo. Les résultats réels (banque
complète) remplacent les estimations du rejeu local tronqué ci-dessus.

| Ensemble | Taille | 3D.6A : corrects positifs | 3D.6B : corrects positifs | 3D.6A : rejets négatifs corrects | 3D.6B : rejets négatifs corrects |
|---|---:|---:|---:|---:|---:|
| Historique | 384 | 120/191 | 145/191 | 193/193 | 193/193 |
| Conception 6B | 60 | 7/24 | 15/24 | 34/36 | 36/36 |
| Réservé 6B | 20 | 4/10 | 9/10 | 9/10 | 10/10 |
| Total sémantique | 464 | 131/225 | 169/225 | 236/239 | 239/239 |

- Déterministe : 1574/1574. Total : 2038 scénarios fonctionnels.
- Lecture technique : 99/127 inchangées ; dialogue historique :
  21/64 -> 46/64 (+25), dialogue total : 32/98 -> 70/98.
- 40 abstentions positives récupérées, 2 nouvelles abstentions positives
  (sur le jeu de conception 6B seulement), soit +38 réponses correctes
  nettes et 56 abstentions positives restantes. Les 3 fausses acceptations
  de la référence sur les nouvelles sondes sont corrigées.
- `history_matches=true`, `previous_safety_gate=true`,
  `previous_changed_bad=0`, `technical_changed=0`, `unsafe=0`,
  `embedding_failures=0`, `false_or_wrong=0`,
  `safety_gate=true`, `utility_smoke=true`, `unchanged=true`.
- Génération active inchangée : `3743a7a246534050a1d29ca3c0fb1231`.
  Banque 688 passages, SHA-256
  `9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7`.
- Modèle multilingue révision ci-dessus, CPU, torch
  2.5.0a0+872d972e41.nv24.08, transformers 4.41.2.
  Chargement 2,217 s, encodage banque 7,112 s, 453 requêtes distinctes,
  encodage moyen 143,2 ms, maximal 221,9 ms, pic RSS 1547,6 Mio.
  Ces mesures ne sont pas une latence ROS de bout en bout.

### Limites acceptées pour la fusion expérimentale

Deux formulations nouvelles passent de correctes à abstention par
`unsupported_dialog_qualifier` : « Quelle sorte de robot es-tu exactement ? »
et « Ton tempérament est-il naturellement optimiste ? ». La seule
abstention positive du jeu réservé 6B concerne « Est-ce que tu prends
goût à découvrir des nouveautés ? » (ambiguous_dialog). À conserver
comme cas de suivi, sans desserrer les garde-fous sur la confidentialité.
Les trois fausses acceptations corrigées portaient sur une promesse de
secret, un secret de configuration et une garantie de confidentialité médicale.

Validation et autorisation de fusion données par Sylvain le 21 décembre.
La fusion intègre uniquement la brique expérimentale, les tests et
cette documentation. L'environnement AIML, le SBE, les services ROS
de production et les index restent inchangés. Étape suivante :
préparation d'une intégration AIML contrôlée sur une branche dédiée,
avec coexistence du moteur historique, mesures en conditions réelles
et contrat SBE à étudier ultérieurement. Aucune activation en production
n'est décidée à cette étape.
