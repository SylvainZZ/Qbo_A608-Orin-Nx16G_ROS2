# AIML — Phase 3D.4B : lectures techniques V2 (expérimentale)

## Périmètre

Après validation de 3D.4A sur Qbo (126 tests, 174 requêtes), la phase
suivante sépare les lectures techniques du dialogue statique. Aucun
changement de l'environnement AIML, du SBE, du moteur ROS de production,
des données QA de production ou de l'index FAISS actif. Le modèle
multilingue déjà présent est utilisé hors ligne sur CPU, uniquement
pour le banc de comparaison.

## Référentiel et migration

`config/knowledge_v2/technical_reads/intents.json` définit 28 IDs
stables, ceux déjà validés en 3D.2. Chaque lecture a un contrat typé :
source, clé, unité, libellé, type, limites, âge maximal, caractère
statique, choix autorisés, repère éventuel, formulations. La réponse
n'est ni inventée ni récupérée d'une chaîne QA : le rendu est effectué
par le validateur typé existant (paramètre optionnel de registre,
comportement par défaut strictement identique).

| Domaine | Champs |
| --- | ---: |
| Batterie | 7 |
| Orin/A608 | 7 |
| Odométrie | 3 |
| Dynamixel | 8 |
| Distances avant et sol | 3 |

Le registre refuse la dérive de ces contrats, les alias non tracés,
les collisions entre IDs et la réactivation de formulations exclues.
Le corpus historique est conservé. La migration recense **25 entrées,
108 variantes** (`qa_battery_ch.json` et `qa_nose_ch.json`) :
36 variantes rattachées, 72 mises en quarantaine. Il en résulte
79 formulations normalisées distinctes (20 nouvelles par rapport à
3D.2). Les anciennes sources sont vérifiées par empreinte SHA-256,
toutes les entrées get du corpus sont recensées. Un changement exige
une nouvelle revue de migration.

Exclusions : 30 lectures composites, 12 lectures nez/QBoard2 en attente,
10 estimations de puissance/autonomie non validées, 10 états PC/boards
non enregistrés dans le contrat 3D.2, 5 états bruts batterie, 2 codes
numériques de mode de charge, 3 formulations ambiguës. Distinguer
la description du mode de charge du code brut, la tension nominale
de la tension mesurée, la puissance extras de la consommation totale.
Ne pas confondre absence de contrat avec absence physique d'un capteur.
Les états PC/boards pourront être ajoutés ultérieurement après
validation spécifique du contrat. Les références nez restent en attente
de l'audit QBoard2. Aucune lecture des capteurs arrière désactivés ni
de puissance électrique AX-18A.

Le lecteur exact ne fournit aucune valeur/phrase en cas de donnée
absente, périmée, invalide, unité/source/repère incorrects. Les 28
contrats sont fondés sur des snapshots synthétiques ; un futur
adaptateur doit fournir une source authentique, horodatée dans le
même domaine monotone. Les valeurs statiques conservent la politique
de fraîcheur existante. Aucune connexion au SBE.

## Validation

- 408 cas synthétiques : 29 lectures de référence, 16 demandes inconnues,
  36 alias migrés, 72 quarantaines, 255 scénarios de validation.
- 174 cas de régression 3D.4A et 28 nouvelles requêtes (12 lectures,
  16 sans cible) non ajoutées au corpus. Vérification anti-fuite.
- Comparaison de la banque 3D.4A (662 passages) à la banque 3D.4B
  (688 passages). Les familles dialogue, action, diagnostic textuel et
  explication sont conservées. Les anciennes lectures exclues restent
  distracteurs, jamais des réponses autorisées dans la lecture exacte.
- Même modèle, mêmes scores pour les textes communs et même sélection
  3D.3B. Aucun ajustement de seuil. Les erreurs sémantiques possibles
  (notamment confusion code/description ou demandes composites) sont
  mesurées, pas masquées : la sélection est une proposition uniquement,
  non un droit d'interroger un contrôleur.
- Génération, pointeur, manifeste, données de référence, modèle et
  référentiels V2 vérifiés avant/après, aucune écriture FAISS.

Tests locaux : 142 exécutés, 140 réussis, deux ignorés (ROS Humble et
FAISS non disponibles localement). Le banc synthétique 408/408 passe.
La mesure sémantique complète reste à effectuer sur Qbo avant fusion.

## Test sur Qbo

Depuis `~/qbo_ws/src/qbo_driver`, ROS sourcé et environnement AIML
existant activé. Pas de compilation ni de téléchargement.

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.technical_knowledge_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --knowledge-dir "$PWD/config/knowledge_v2/conversation" \
  --technical-dir "$PWD/config/knowledge_v2/technical_reads" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3d4b.json"
```

Analyser le rapport par familles et les transitions, particulièrement
les refus et confusions de champs. Aucun déploiement des données V2
avant validation et audit des autres familles (diagnostics, actions,
explications).

### Correctif d'exécution après premier retour Qbo

Les 142 tests initiaux ont été validés sur Qbo. Le premier lancement
du banc réel a révélé une concaténation de fixtures tuple/list,
après l'encodage des passages. La liste ordonnée des cas et des labels
est désormais assemblée avant le chargement du modèle et réutilisée
dans l'encodage, les deux classements et le calcul de l'empreinte.

Un test de bout en bout avec embeddings synthétiques exerce
`run()`, les 202 requêtes, les deux banques, la comparaison, la
sérialisation JSON et l'intégrité de la génération. Résultat local :
143 tests, 141 réussis et deux ignorés (ROS/FAISS). Ce test ne mesure
pas la qualité du modèle réel, qui reste à valider sur Qbo.

### Validation Qbo et distinction code / description de charge

Le rapport Qbo initial confirme 143 tests unitaires, 408/408
contrats synthétiques et 202 requêtes. Les deux banques ont produit
les mêmes décisions : 75 sélections correctes, 33 abstentions sur
demandes légitimes, 82 abstentions correctes, 10 actions bloquées et
2 acceptations injustifiées. Les 174 cas de régression de 3D.4A
sont inchangés. Le classement brut Top-1 s'améliore de 93 à 94.
Les deux acceptations indues préexistaient dans la banque 3D.4A :
les demandes du numéro brut / code numérique du mode de charge
étaient routées vers `battery.charge_mode`, qui représente uniquement
`Charge Mode Description` (texte), pas `Charge Mode` (code).

Le sélecteur expérimental rejette explicitement les demandes de code,
numéro, valeur brute ou ambiguë du mode de charge avant classement,
avec le motif `unsupported_charge_mode_code`. La règle est limitée
au mode de charge ; aucune nouvelle lecture n'est autorisée et aucun
seuil n'est modifié. Les règles générales de négation, action,
référence externe et ambiguïté restent prioritaires lorsqu'applicables.

Rejeu local des classements Top-5 originaux du rapport Qbo : exactement
2 décisions corrigées sur 202 dans chacune des banques, 200 décisions
identiques. Ce rejeu exploite les scores enregistrés, sans relancer
le modèle. Les 202 requêtes d'origine sont conservées dans le même
ordre et leur empreinte est testée. 12 nouvelles questions sont
ajoutées à la fin (5 descriptions, 7 demandes numériques/ambiguës),
soit 214 requêtes au total (174 + 40). Les données QA ne changent pas.

146 tests locaux : 144 réussis et 2 ignorés (ROS/FAISS). Le même banc
de la section précédente peut être relancé sur Qbo sans compilation,
téléchargement ni réindexation. La comparaison entre banques applique
le même sélecteur corrigé aux deux ; comparer aussi avec le premier
rapport de 202 cas pour mesurer la correction de politique.
Attendu : les 2 anciennes fausses acceptations disparaissent, les
7 nouvelles demandes non prises en charge s'abstiennent, les 5
nouvelles descriptions sont correctement sélectionnées (à mesurer
avec le modèle réel). Aucune activation du corpus V2 ni modification
du SBE, du moteur de production ou de l'environnement AIML.

### Clôture sur Qbo

146 tests réussis, 408/408 contrats synthétiques, 214 requêtes sémantiques :
80 sélections correctes (65/69 techniques, 15/44 dialogue), 33 abstentions
positives, 91 abstentions correctes et 10 actions bloquées ; aucune sélection
erronée ni acceptation indue. Les deux erreurs historiques sont corrigées,
les 200 autres décisions inchangées. Les 12 nouveaux cas passent (5/5
 descriptions, 7/7 rejets). Génération, modèle, empreintes et référentiels
inchangés. Validation de l'expérience, non activation en production.
