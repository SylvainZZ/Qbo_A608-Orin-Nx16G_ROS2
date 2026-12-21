# Audit AIML — Phase 3D.4A : corpus conversationnel canonique

## Contexte

La phase 3D.3B est clôturée (PR #17, commit de fusion 60d5e91,
112 tests validés sur Qbo et 138 essais). Sur ces essais, 48/52
lectures techniques correctes, 6/24 conversations, 10/10 actions
bloquées, 52/52 demandes sans cible rejetées, aucune mauvaise sélection
observée. Ce sont des résultats sur un jeu fini, pas une garantie.

La phase 3D.4A crée un corpus conversationnel expérimental distinct dans
config/knowledge_v2/conversation. Ni le corpus historique, ni les
index actifs, ni le modèle, ni les environnements, ni l'AIML ROS,
ni le SBE, ni qbo_home_intent, ni setup.py ne sont modifiés.
Le benchmark est exécuté depuis les sources, sans compilation.

## Migration éditoriale

Les quatre sources sont les fichiers qa_conversation1–4.json,
dont les SHA-256 sont épinglés dans migration.json (vérifiés contre
les fichiers GitHub et le rapport Qbo 3D.3B). Pour chaque fichier,
variant_targets contient exactement une ligne par ancienne entrée
et une cible par variante, dans l'ordre des sources (index humains
à partir de 1). Chaque cible est un identifiant canonique ou un
motif de quarantaine. Le validateur refuse tout changement de source,
doublon normalisé, cible inconnue, variante sans provenance ou
différence entre le corpus et le registre de migration.

| Indicateur | Valeur |
|---|---:|
| Anciennes entrées conversationnelles | 116 |
| Formulations originales (avant déduplication) | 348 |
| Formulations mappées | 339 |
| Formulations mises en quarantaine | 9 |
| Doublons normalisés regroupés | 19 |
| Questions canoniques uniques | 320 |
| Intentions canoniques | 95 |
| Réponses statiques éditoriales | 190 (2 par intention) |

Le nombre d'intentions baisse de 116 à 95, plutôt que de fusionner
tous les sujets proches. Une ancienne entrée peut être scindée :
musique et chant, apparence et vision, discrétion et fiabilité,
émotions ressenties et intérêt pour les émotions. En revanche,
apprécier les animaux et les observer restent bien deux intentions.
Les variantes de présentation, jeu, réflexion et apprentissage
sont consolidées lorsqu'elles portent la même intention.

Neuf variantes exclues : six ambiguës, deux commandes audio/motrices
(« chante une chanson », « montre une danse »), une demande de
deviner sans contexte. Elles restent traçables dans migration.json,
mais absentes du catalogue conversation V2.

Les deux formulations par intention ont été rédigées en français,
sans placeholder ni invocation technique. Elles ne sont pas
encore utilisées pour produire une réponse. Les phrases statiques
ne doivent pas annoncer un état réel non vérifié (activité des
caméras/micro, déplacement, batterie), promettre un apprentissage
automatique à chaque échange ou garantir un secret absolu ; ne pas
prétendre éprouver des émotions humaines. Les choix éditoriaux
(personnalité, humour, ton, préférence) doivent être relus par Sylvain.
La validation de schéma ne démontre pas la vérité ou la qualité
sémantique de toutes les réponses.

## Comparaison isolée

Le corpus reste une expérience, avec 95 IDs au format conversation.xxx.
La banque legacy possède 690 passages / 229 candidats ; la banque
canonique 662 passages / 208 candidats. Les autres familles restent
identiques, y compris les distracteurs legacy. Les nouvelles variantes
sont exclusivement des textes déjà présents dans l'ancienne banque.

Le banc encode les passages legacy une seule fois puis projette
les scores exacts sur le corpus V2, en conservant la politique 3D.3B
sans modification. Il calcule la régression sur les 138 mêmes requêtes,
avec les anciens labels pour legacy, et des labels canoniques dérivés
de la phrase cible pour V2. Une différence de granularité des labels
est explicitement documentée : une intention consolidée peut remplacer
plusieurs anciens IDs, ce qui ne signifie pas que le modèle seul
a progressé. Chaque transition est détaillée. Les 114 cas non
conversationnels (52 lectures, 10 actions, 52 sans cible) restent
identiques en annotation, mais leurs classements peuvent changer
lorsque des candidats conversationnels sont regroupés.

36 nouveaux essais (20 conversation, 16 sans cible) figés avant
l'inférence, vérifiés sans duplication normalisée avec les passages
ou anciens jeux. Ces requêtes ne sont pas ajoutées au corpus. Jeu
indépendant évalué sur V2 seulement ; aucune revendication de gain
sur ce jeu avant mesure. SHA-256 du fixture :
45599968647efdb36c0179130a52da4f20308c20e10a4ef938513c55335134c9.

Le rapport compare résultats, rangs et abstentions, erreur de sélection
ou acceptation indue, et expose la quarantaine. Il ne rend aucune
réponse et ne déclenche aucun contrôle. Génération, pointeur, manifeste,
empreintes du corpus, fichier du modèle et du corpus V2 vérifiés
avant/après. Aucun FAISS écrit ou chargé. Les règles strictes de 3D.3B
peuvent encore bloquer une conversation légitime, notamment choix
sociaux, négation ou possessifs : ne pas masquer cette limite par un
abaissement de seuil.

## Test sur Qbo

Depuis ~/qbo_ws/src/qbo_driver, avec ROS sourcé et l'environnement
AIML existant. Pas de compilation ni de téléchargement.

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.knowledge_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --knowledge-dir "$PWD/config/knowledge_v2/conversation" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3d4a.json"
```

Tests locaux : 126 exécutés, 124 réussis, deux ignorés (ROS/FAISS
non installés localement). Attendu sur Qbo : 126 tests.
Pas de mesure du modèle sur le nouveau corpus avant retour de Qbo.
Revoir le rapport avant merge, notamment toute régression technique
ou fausse acceptation, et les regroupements éditoriaux. 3D.4B :
contrats des lectures techniques sans activation du corpus V2.

## Validation Qbo — 21 décembre 2026

126 tests OK. Rapport aiml_phase3d4a.json : sur les 138 requêtes de non-régression, 48/52 lectures techniques correctes dans les deux banques, dialogues 6/24 -> 8/24, 10/10 actions bloquées et 52/52 demandes sans cible rejetées. Les 54 sélections correctes historiques sont conservées et 2 abstentions deviennent correctes (conversation.reflection et conversation.learning). Aucun changement défavorable observé. Dialogues en première position : 17/24 -> 19/24. Sur les 36 nouvelles requêtes : 7/20 dialogues sélectionnés, 13 abstentions, 16/16 demandes sans cible rejetées, aucune erreur observée. 16/20 cibles dialogiques en tête ; 10 abstentions par marge et 3 par soutien lexical/thématique insuffisant. La difficulté de conversation demeure ; exactitude des réponses textuelles non évaluée.

Total V2 : 174 requêtes, 63 bonnes sélections, 33 abstentions positives, 10 actions bloquées et 68 rejets sans cible. Corpus historique, modèle, génération 3743a7a246534050a1d29ca3c0fb1231, politique, pointeur et manifeste inchangés. Catalogue V2 SHA256 1c48b50d9ff302fea456228fee7f7aa8ad4685b50c430a6bcc83b57bd85eff07. Temps CPU chargement 2.202 s, passages 6.843 s, requêtes 9.591 s. Pas d'activation production. Décision : clôture de 3D.4A et passage à 3D.4B, référentiel technique. Ne pas assouplir les marges sur ce jeu fini ; améliorer ultérieurement les concepts de conversation et tester sur des formulations inédites.
