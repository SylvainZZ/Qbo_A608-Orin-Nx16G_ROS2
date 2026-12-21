# Audit AIML — phase 3D.6A : désambiguïsation des lectures techniques

Base : PR #25, merge 996fc5798877375c312a477714acdf2d81d22883.
3D.5C validée sur Qbo : 262 tests, 1574 scénarios déterministes,
69/157 demandes positives et 147/147 négatives correctement écartées.

## Contrat expérimental

TechnicalDisambiguationRouter enveloppe le routeur 3D.5C. Aucune
modification du service ROS, de la conversation, des diagnostics, des
actions, du corpus, du référentiel, des index ni du modèle. La banque de
688 passages et le modèle multilingue épinglé restent ceux de 3D.5C.

Pour une lecture non reconnue en exact, les contrôles historiques
doivent déjà produire un ID technique unique. La seconde passe peut
résoudre une ambiguïté de classement (candidat dans le top 5, score
>= 0,80, retard sur le premier <= 0,020) uniquement si des marqueurs
discriminants sont explicites : composant, grandeur, axe, côté ou
qualificatif. Une signature supplémentaire ne peut pas introduire
de nouvel ID, ni sélectionner un autre champ que l'ancien sélecteur.
Les signatures concurrentes et les conflits explicites sont rejetés.
Aucun concurrent non technique à proximité (fenêtre 0,020 sous le
candidat, vérifiée sur l'ensemble des intentions distinctes) ne peut
être écarté pour récupérer une lecture. Les seuils de 3D.5C ne sont
pas diminués globalement. Pas de désambiguïsation du couple mécanique.

Exception strictement bornée : une interrogation complète sur
l'état de l'alimentation externe peut distinguer l'adjectif « active »
de l'impératif. Le contrôle réutilise le sélecteur historique après
normalisation uniquement de cet adjectif, sans changer l'embedding
de la demande originale. Une commande d'activation, une négation ou
un enchaînement n'est jamais autorisé.

Des garde-fous supplémentaires rejettent aussi une lecture sémantique
apparemment claire si elle demande une consigne, une capacité restante,
une unité non gérée, une grandeur dérivée ou un qualificatif contradictoire.
Le résultat exact reste prioritaire et inchangé. Les réponses et valeurs
sont toujours déterminées par read_field, avec ses contrôles de source,
d'unité, de fraîcheur et de contexte. Les permissions restent fausses.

Ce sont des signatures explicites et conservatrices, pas une analyse
grammaticale complète ni un nouveau classifieur appris. Certains cas
légitimes restent volontairement rejetés. Aucun changement de production.

## Validation

- 1574 scénarios déterministes préservés.
- Comparaison des 304 cas sémantiques de 3D.5C, mêmes embeddings entre
  référence et candidat ; le rapport historique Qbo est requis pour
  comparer les réponses et résultats de la référence rejouée.
- 60 sondes de conception (24 positives, 36 négatives) ; les 36 négatives
  ont été testées avec chaque champ technique artificiellement surclassé.
  Deux défauts supplémentaires détectés (capacité restante exprimée en Ah
  et kelvins au pluriel) corrigés. Ces sondes ne sont donc pas réservées.
- 20 requêtes réservées après fixation des règles (10 positives et
  10 négatives), sans ajout au corpus ni réglage d'après leurs scores.
- Total : 1958 scénarios (1574 + 384).
- Le benchmark exige zéro régression déterministe, zéro modification
  d'une ancienne réponse validée, d'une abstention conversationnelle ou
  négative, zéro erreur d'embedding, faux positif ou mauvaise sélection.
  Une ancienne abstention technique ne peut évoluer que vers le bon
  champ. Le contrôle d'utilité exige un gain sur les anciens cas et
  sur le jeu réservé, sans fixer un taux global arbitraire.
- 25 tests unitaires nouveaux, total 287 attendus sur Qbo.
- Rejeu local des top 5 enregistrés dans aiml_phase3d5c.json : 89/157
  positives correctes contre 69, dont 68/93 techniques contre 48 ;
  147/147 négatives toujours rejetées, 1574/1574 déterministes inchangés.
  Les scores hors top 5 ne sont pas disponibles dans ce rapport historique
  et sont remplacés par -1 ; il s'agit d'une estimation optimiste lorsque
  d'autres concurrents sont proches. Les scores des nouvelles requêtes
  ne sont pas mesurés localement. Validation réelle Qbo requise.
- Les tests locaux n'installent pas le modèle ni ROS/FAISS. Le résultat
  du benchmark réel devra confirmer le gain et l'absence de régression.

## Reproduction sur Qbo

Depuis le venv AIML déjà fonctionnel :

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.technical_disambiguation_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --previous-report "$HOME/aiml_phase3d5c.json" \
  --json > "$HOME/aiml_phase3d6a.json"
```

Le benchmark réemploie le chargeur hors ligne et le contrôle d'intégrité
de 3D.5C, en ajoutant un seul point d'injection pour l'évaluateur. Les
valeurs de contexte sont synthétiques, pas des mesures actuelles du robot.
Il ne charge aucun nouveau modèle et ne modifie aucun index ni venv.
L'échec d'un contrôle de sûreté/utilité retourne 1 après émission du JSON.
Ne pas lancer le SBE ni remplacer l'AIML ROS de production.

## Validation finale sur Qbo — 21 décembre 2026

287/287 tests confirmés, 1574/1574 scénarios déterministes inchangés. Rapport réel : 384 essais sémantiques, 120/191 positifs corrects, 71 abstentions positives et 193/193 négatifs rejetés ; zéro mauvaise sélection, fausse acceptation, erreur d'embedding ou autorisation/exécution. Les 127 lectures positives progressent de 63 à 99 (+36), dont 9/10 positives réservées reconnues ; les 10 négatives réservées rejetées. Les 64 conversations restent à 21 sélections. Quatre fausses acceptations de la référence sur les nouvelles demandes (activation alimentation, consigne CPU, kelvins CPU et GPU) sont corrigées. history_matches, previous_safety_gate, safety_gate, utility_smoke et unchanged vrais ; previous_changed_bad=0. Génération 3743a7a246534050a1d29ca3c0fb1231 inchangée. CPU : chargement 2,210 s, passages 6,763 s, moyenne requête 137 ms, max 222 ms, RSS maximal 1544,1 MiB. Validation expérimentale, sans activation ROS ni modification SBE/venv. Prochaine phase : désambiguïsation conversationnelle, conservation du contrat technique.
