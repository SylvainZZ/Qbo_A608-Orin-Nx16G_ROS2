# AIML — phase 3A : audit E5 en lecture seule

## Référence avant expérimentation

Phases 1 et 2 : PR #10 intégrée sur main (f95987c). Sylvain confirme
42 tests unitaires, 18 scénarios réels et essais batterie manuels.
Génération de référence 3743a7a246534050a1d29ca3c0fb1231, 209 entrées,
672 variantes principales et 92 diagnostics. Aucun changement de venv,
corpus, SBE, seuils, modèle, format ou politique de production.

### Audit statique

- qa_loader.encode utilise le premier token CLS, puis L2.
- index_store.rebuild utilise `passage: ` pour les variantes, et
  qa_loader.search_topk utilise `query: ` pour la requête.
- IndexFlatIP sur les vecteurs unitaires (produit scalaire = cosinus).
- Le modèle est chargé sur CPU avec AutoModel et mode eval ; pas de
  génération LLM dans cet audit.
- La fiche officielle intfloat/e5-small-v2 recommande le pooling moyen
  des tokens non masqués, suivi d'une normalisation L2. Elle distingue
  les préfixes des tâches asymétriques et symétriques (query/query pour
  la similarité entre reformulations), explique la concentration des
  cosinus élevés par la faible température d'entraînement et indique
  une limitation à l'anglais. Source :
  https://huggingface.co/intfloat/e5-small-v2 (sections Usage, FAQ, Limitations).
  Les scores ne sont pas des probabilités.
- Notre corpus est principalement français et indexe des questions,
  pas des passages de réponse : les trois facteurs sont à évaluer, pas
  à corriger simultanément. Changer de modèle est hors phase 3A.

## Protocole

`embedding_audit.py` charge le modèle local sur CPU, en mode hors ligne
et local_files_only. Lit et valide la génération active avec IndexStore.load,
reconstruit une copie des matrices FAISS, encode les variantes en RAM,
ne fait jamais appel à rebuild, ne sauvegarde aucun index ni modèle.
Vérifie à la fin le pointeur et revalide les empreintes des fichiers.
À exécuter de préférence contrôleur AIML arrêté, pour éviter une
reconstruction concurrente et des mesures de temps perturbées.

| Configuration | Pooling | Requête / corpus |
|---|---|---|
| persisted_cls_qp | CLS, index actuel | query / passage |
| recomputed_cls_qp | CLS recalculé | query / passage |
| mean_qp | Moyenne masquée + L2 | query / passage |
| mean_qq | Moyenne masquée + L2 | query / query |
| mean_no_prefix | Moyenne masquée + L2 | aucun / aucun (contrôle) |

Mêmes textes indexés, même modèle, mêmes cibles et même normalisation.
Les requêtes sont évaluées en batch unitaire comme en production ; les
variantes du corpus utilisent des lots de 32 par défaut (production).
La casse des recherches conversationnelles est ramenée au minuscule comme
en production, les requêtes diagnostic conservent leur contexte structuré.
Aucune application des alias de phase 2 ni du routage/filtre lexical :
on mesure la recherche brute, jamais la décision du service ROS.
Le classement par produit scalaire NumPy est mathématiquement comparable
au FlatIP, mais des égalités ou différences numériques minimes sont
possibles ; les entrées distinctes sont regroupées par contenu complet.
Pour les axes Dynamixel, des messages identiques peuvent donner des
vecteurs identiques : un rang Pan/Tilt brut incertain est attendu et
ne justifie pas de retirer le routage strict de production.

20 cas figés avant mesure : 3 formulations exactes, 8 reformulations,
3 diagnostics connus, 5 négatifs conversationnels (dont une négation)
et 1 diagnostic inconnu. Les cibles sont identifiées par variante,
domaine et catégorie ; les doublons équivalents de présentation sont
acceptés. Le cas état du nez évalue la cible explain, sans valider
l'affirmation d'état erronée du corpus historique. Les cas négatifs
n'ont aucune cible attendue dans cette évaluation et ne définissent
pas un taux de fausse acceptation (pas de politique de réponse).
Ce petit jeu n'est ni un benchmark indépendant ni une calibration ;
il servira à préparer une évaluation plus large en phase 3B.

Métriques : top1/top5, MRR, écart signé entre meilleure entrée correcte
et meilleur concurrent, scores min/médiane/max des tops, top5 détaillé,
cohérence des vecteurs persistants/recalculés (écart max, cosinus min,
normes), stabilité au padding et durées d'encodage. Le chronométrage
calcule les deux poolings ensemble, donc ne compare pas leur coût
individuel. Aucun nouveau seuil n'est proposé à ce stade.

## Exécution sur Qbo

Pas de compilation nécessaire depuis le répertoire source ; pas de
pip, pas de téléchargement, pas de nouvelle vectorisation.

```bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
  python -m qbo_driver.qbo_aiml.embedding_audit --data-dir "$PWD/config/data_pairs"
```

`--json` produit le rapport complet sur stdout, redirigeable dans un
fichier hors index si souhaité. `--batch-size` permet un lot plus petit
si nécessaire ; conserver 32 pour la comparaison nominale.
Le script n'écrit aucun fichier d'index. Le jeu réel et le classement
sont testés localement avec données numériques synthétiques : 49 tests
découverts, 47 réussis, deux ignorés (FAISS/ROS natifs absents).
Validation du chemin modèle et des mesures réelles sur Orin attendue.

## Résultats matériels — 21 décembre 2026

Essai utilisateur sur Orin NX 16 Go, CPU, modèle E5 révision
ffb93f3bd4047442299a41ebb6fa998a38507c52. Chargement 0,946 s.
Génération 3743a7a246534050a1d29ca3c0fb1231 intacte et revalidée :
672 variantes principales, 92 diagnostics, 209 entrées, dimension 384.
Écart absolu max CLS stocké/recalculé : 0 pour les deux matrices ;
cosinus min 0,99999988 et 0,99999994. Écart padding ~1,6e-7 (CLS)
et ~1,2e-7 (mean).

| Configuration | Exact top1/3 | Reformulations top1/8 | Top5/8 | MRR | Diagnostics top1/3 | Médiane négatifs |
|---|---:|---:|---:|---:|---:|---:|
| CLS query/passage (stocké et recalculé) | 3 | 4 | 7 | 0,604 | 2 | 0,9483 |
| Mean query/passage | 3 | 6 | 6 | 0,769 | 2 | 0,8665 |
| Mean query/query | 3 | 4 | 6 | 0,617 | 2 | 0,8980 |
| Mean sans préfixes | 3 | 5 | 6 | 0,689 | 2 | 0,8907 |

Mean Q/P améliore le top1 de 25 points sur ces huit reformulations,
mais perd un top5. Le prénom passe du rang 3 au rang 1, l'autonomie
4 à 1, l'état du nez 5 à 12. Les scores corrects PAN/TILT (~0,858/0,860)
passent sous le seuil diagnostic actuel de 0,88. Les égalités PAN/TILT
imposent toujours le routage strict. La négation du nez en jaune reste
proche d'une commande (0,938). Les scores négatifs sont des scores bruts,
pas des fausses acceptations. Aucun seuil ni pooling de production modifié.

Temps cumulés mesurés : corpus passage 9,165 s, query 7,857 s, sans
préfixe 5,227 s, requêtes query 0,947 s et sans préfixe 0,938 s,
soit ~25,1 s avec le chargement, hors autres opérations. Les deux
poolings partagent une passe réseau ; pas de comparaison de latence individuelle.

Conclusion : phase 3A validée sur matériel par l'utilisateur. La phase 3B
élargit le jeu, sépare contrôles exacts, reformulations inédites et négatifs,
et mesure aussi la politique de réponse, sans toucher au SBE ni au venv.
La suite unitaire exécutée localement précédemment ne remplace pas un
nouveau passage complet sur Orin (non rapporté pour 3A).
