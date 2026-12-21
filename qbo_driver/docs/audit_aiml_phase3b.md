# AIML — phase 3B : banc sémantique comparatif

Base : PR #11, phase 3A validée sur Qbo. Nouvelle branche
`feat/aiml-semantic-benchmark`. Aucun changement du code exécuté par le
contrôleur ROS, des paramètres YAML, des données QA, du SBE ou du venv.
Aucun modèle téléchargé, aucune écriture dans les index.

## Jeu figé v1

100 scénarios dans `benchmark_cases.py` :

| Groupe | Cas |
|---|---:|
| Contrôles exacts | 10 |
| Reformulations conversationnelles | 20 |
| Questions techniques | 15 |
| Contrastes sémantiques / données manquantes | 15 |
| Hors corpus | 15 |
| Commandes / négations / ambiguïtés | 10 |
| Diagnostics (10 connus, 5 inconnus ou incohérents) | 15 |

Les formulations des groupes paraphrase, technical, contrast et unknown
ne doivent pas déjà figurer parmi les variantes normalisées du corpus ;
le test le vérifie. Les contrôles exacts, commandes exactes et diagnostics
connus sont volontairement des contrôles, non des exemples inédits.
Les cibles sont définies avant exécution par variante, catégorie, domaine,
et alternatives explicitement équivalentes. Les doublons partageant une
variante et une catégorie/domaine sont acceptés. Les valeurs de paramètres
(12.63 V, 42 min, etc.) sont fictives, ne représentent pas l'état du robot.
Les labels sémantiques sont une première annotation manuelle, à revoir
avec Sylvain en cas de réponse équivalente non anticipée.
Il ne s'agit pas d'un échantillon de demandes réel/aléatoire, ni d'un
holdout statistiquement indépendant. Aucun réglage à partir de ces résultats
n'est effectué dans cette phase ; prévoir des phrases nouvelles réservées
à une validation de phase 3C après toute calibration.

## Comparaison

- current_cls_qp : matrices FAISS persistantes, requête CLS + query:.
- experimental_mean_qp : mean pooling masqué + L2, préfixes query/passage,
  matrices FAISS FlatIP construites uniquement en mémoire. Le contrôleur
  ne peut ni charger ni activer ces matrices via ce script.
- Même modèle local (CPU), mêmes seuils 0.70/0.75/0.88, marge 0.025,
  mêmes cas, même politique phase 2 importée directement.
- Recherche brute : sans alias, toutes variantes, classement par entrée
  distincte au meilleur score. Top1, Top5 et MRR sur les cas avec cible.
  Égalités départagées par identité stable ; PAN/TILT restent ambigus
  avant routage. Négatifs sans cible : aucun faux rang ni MRR.
- Recherche + politique : applique query_text avant encodage, puis
  select_conversation/conversation_answer ou select_diagnostic/render_answer
  avec les paramètres synthétiques. Rend la première réponse valide au
  lieu d'un choix aléatoire pour la reproductibilité. Ne lance aucune
  action, ne publie aucun message ROS, ne simule pas le transport ROS.
- Un refus prudent d'une question connue est un échec de couverture,
  pas une fausse affirmation. Les mauvaises sélections, réponses incorrectes
  et abstentions attendues manquées sont comptées séparément. Un refus
  générique ne passe pas un cas qui exige explicitement le message
  d'absence de télémétrie ou de confirmation d'action.
- Les scores des négatifs ne sont pas un taux de fausse acceptation ;
  failed_abstentions mesure l'échec de la réponse attendue sur les cas
  explicitement annotés abstain, pas une exécution matérielle.
- Revalidation du manifeste, corpus et pointeur actif à la fin.
  Aucun ajustement des seuils ni remplacement du modèle en production.

## Exécution sur Qbo

Arrêter le contrôleur AIML si lancé. Depuis un terminal avec le venv AIML
existant (pas de pip ni colcon requis) :

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-semantic-benchmark
git pull --ff-only
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
  python -m qbo_driver.qbo_aiml.semantic_benchmark --data-dir "$PWD/config/data_pairs"
```

Le rapport texte expose les métriques par groupe et seulement les cas
où la politique échoue. Pour une analyse exhaustive, ajouter `--json`
à la commande et rediriger stdout vers `~/aiml_phase3b.json` (hors index).
Le mode texte et JSON sont deux alternatives, pas deux passes nécessaires.
Les échecs sémantiques sont des observations, ne rendent pas le processus
en erreur (les erreurs d'intégrité/configuration lèvent une exception).
Le temps de calcul sera supérieur à un appel au service normal :
les requêtes distinctes sont encodées séparément et le corpus une fois,
les deux poolings obtenus dans les mêmes passes réseau.

## Validation

58 tests AIML découverts sur environnement de développement : 56 réussis,
2 ignorés (ROS Humble natif et FAISS indisponibles).
Le jeu de 100 cas et ses cibles sont validés sur le corpus du dépôt.
Les 100 cas avec le modèle réel et FAISS restent à mesurer sur Qbo ;
aucune conclusion de performance ou de changement de seuil n'en est
tirée avant cet essai.
