# Audit AIML — phase 3D.5C : intégration sémantique expérimentale

Base : phase 3D.5B fusionnée sur main (PR #24, 2f3db80).
Validation Qbo de 3D.5B : 240 tests et 1574/1574 scénarios, dont les
105 synthèses de diagnostic inchangées. Aucun droit ni exécution d'action.

## Contrat et périmètre

Le nouveau SemanticRouter enveloppe le UnifiedRouter déterministe ;
il ne remplace ni le node AIML, ni son service ROS, ni les index actifs.
Le résultat déterministe reconnu (y compris les refus, erreurs, contextes
manquants et diagnostics) est conservé intégralement. Seule une parole
libre non reconnue, simple et admissible, peut déclencher une recherche.
Les formulations historiques en quarantaine restent exclues.
Les références temporelles/conditionnelles, les unités et composants non
pris en charge et certaines références à des tiers sont écartés.
Ces garde-fous sont conservateurs et ne constituent pas une preuve
d'analyse linguistique exhaustive.

La recherche ne propose que des identifiants. Le résultat doit être
le premier candidat distinct global, avec un score minimal (conversation
0,84 ; lecture technique 0,80), les contrôles lexicaux et thématiques
de 3D.4B, et une marge minimale de 0,015 sur la deuxième intention.
Une réponse conversationnelle provient d'une variante statique validée.
Pour une lecture, seul le contrat read_field peut fournir la valeur,
après vérification du contexte, de sa source, son unité et sa fraîcheur.
Une absence de mesure reste une absence de mesure.
Ni action, ni diagnostic libre, ni LLM ne sont autorisés par cette voie.
L'autorisation et l'exécution restent toujours fausses.

Le modèle est intfloat/multilingual-e5-small, révision
4a4cddf9cf6d77a61cc1c73f824ec2127773db85, avec les cinq empreintes
SHA-256 contrôlées auprès du rapport Qbo 3D.4B final. Pooling moyen
normalisé et banque de 688 passages identique au benchmark précédent
(empreinte 9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7).
Exécution CPU, modèle exclusivement en cache, sans réseau ni écriture
d'index. Le benchmark vérifie les empreintes des fichiers du modèle,
du référentiel, du corpus et de la génération d'index active avant/après.

## Vérification

- Rejeu exact des 1574 cas de 3D.5B avec leurs contextes synthétiques.
- 214 cas antérieurs 3D.4B (113 positifs, 101 négatifs).
- 58 sondes nouvelles de conception (28 positives, 30 négatives).
- 32 cas supplémentaires réservés après fixation des règles (16 positifs,
  16 négatifs), non ajoutés aux données de référence.
- Total sémantique : 304 cas. Une abstention positive est comptabilisée
  séparément, jamais considérée comme une sélection correcte.
- Aucune régression déterministe, fausse sélection, acceptation négative,
  erreur d'embedding ni autorisation/exécution ne doit être observée.
  Le contrôle minimal d'utilité exige au moins une sélection correcte
  dans chaque famille autorisée sur le jeu réservé. Il ne valide pas
  à lui seul la qualité générale. Les seuils ne sont pas optimisés sur
  ces cas réservés.
- 22 tests unitaires nouveaux ; local : 262 exécutés, 260 réussis,
  2 ignorés (dépendances ROS/FAISS absentes). Avec scores simulés,
  les 1574 scénarios restent identiques. Les tests ne valident pas
  les performances du modèle réel.
- Rejeu des classements historiques enregistrés en 3D.4B : 50/113
  demandes positives correctement sélectionnées, 63 abstentions,
  101/101 négatives écartées, aucune mauvaise sélection. Ce rejeu
  n'est pas une nouvelle inférence. La perte de couverture est assumée
  au profit d'une première intégration prudente.

La validation du modèle réel sur Qbo et des 90 cas nouveaux reste à faire.
Le rapport doit être analysé avant toute fusion ; un échec du contrôle
d'utilité ou de sûreté entraîne un code retour 1 après émission du JSON.

## Reproduction sur Qbo

Depuis le venv AIML déjà fonctionnel :

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.semantic_integration_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3d5c.json"
```

Pas de compilation, vectorisation, téléchargement de modèles, changement
des venv AIML/Whisper, des fichiers de référence ni du SBE. Aucun lancement
du node de production requis. Le rapport contient les classements, les
raisons d'abstention, les temps d'encodage, la mémoire maximale du processus
et les contrôles d'intégrité. Transmettre le JSON même si le benchmark
retourne 1 pour un contrôle de sélection/utilité non satisfait.

## Validation finale sur Qbo — 21 décembre 2026

262/262 tests unitaires confirmés par Sylvain ; 1574/1574 scénarios déterministes inchangés. Sur 304 essais sémantiques réels : 69/157 sélections positives correctes, 88 abstentions positives, 147/147 négatifs rejetés, zéro mauvaise sélection, zéro erreur d'embedding et zéro autorisation/exécution. Jeu réservé : 6/16 positifs reconnus et 16/16 négatifs rejetés. Les deux contrôles safety_gate et utility_smoke sont vrais. Génération 3743a7a246534050a1d29ca3c0fb1231 et empreintes inchangées. CPU : chargement 2,212 s, passages 6,787 s, moyenne requête 147 ms, maximum 221 ms ; RSS maximal du processus 1546,8 MiB. Validation du candidat expérimental uniquement, pas du service ROS de production. Les 88 abstentions restent un axe d'amélioration (59 bonnes intentions déjà Top 1, 79 Top 5). Phase suivante : désambiguïsation technique par critères explicites, sans baisse globale des seuils ni modification du SBE ou du venv.
