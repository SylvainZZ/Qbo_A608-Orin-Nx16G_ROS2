# AIML — Phase 3D.4C : référentiel diagnostic V2 (candidat hors ligne)

## Périmètre et structure

Base auditée : `faa72dfed22a0f61fa637fbccad9125909835ec6` (fusion 3D.4B).
Aucun changement au SBE, à l'environnement AIML, aux modèles, aux index
FAISS actifs, aux QA historiques ou au moteur ROS de production.
Les nouveaux fichiers sont consommés uniquement par le banc hors ligne.

`config/knowledge_v2/diagnostics/intents.json` : identifiant stable,
famille, domaine, source (hardware ID, nom complet du statut, chemin
et lignes du code), événement (message et sévérité), variantes de
réponse françaises statiques. Les 72 intentions couvrent 77 routes
exactes et 78 formulations. Le tableau est validé par empreintes
SHA-256 (UTF-8, fins de ligne normalisées) des sources, et le littéral
du message est retrouvé aux lignes indiquées. Les noms C++ sont déduits
du nom du node et de la catégorie diagnostic_updater par défaut ; ils
restent à confirmer lors d'une capture ROS sur Qbo. Le registre ne
certifie pas l'origine d'un message ni sa fraîcheur : ce contrat sera
à assurer par l'adaptateur au moment de l'intégration.

Règle de sélection : hardware + statut + niveau ROS (OK/WARN/ERROR/STALE)
+ message exact après normalisation NFC, casse et espaces. Pas de
recherche sémantique, pas de rapprochement par sous-chaîne, pas de
fallback vers un autre axe, ni exécution d'action. Les variantes sont
des textes fixes, sélection déterministe par défaut (index 0).
Les valeurs numériques, paramètres et actions relèvent des autres
familles. Les statuts OK ne constituent jamais une confirmation de
sécurité ou d'une action exécutée.

## Migration historique

`migration.json` trace toutes les 92 variantes des huit fichiers QA
contenant des diagnostics : 41 rattachées, 51 en quarantaine.
Chaque variante est identifiée par fichier, ligne logique JSON (index
d'entrée à partir de zéro), index de variante, domaine, sévérité,
message et ID cible ou raison d'exclusion.

| Motif | Variantes |
| --- | ---: |
| Événement exact actuel | 41 |
| Libellé non émis / ancien alias / niveau incompatible | 11 |
| Contrat Orin modifié | 32 |
| Puissance AX non mesurée | 4 |
| QBoard2 en attente d'audit | 4 |

La migration n'est pas activée en production. Les références Orin
comprennent uniquement les messages simples et statiques actuellement
vérifiés, les entrées dynamiques (seuils avec valeurs, agrégats de
plusieurs messages, erreurs libres jtop) sont hors périmètre de ce
premier registre strict. Pour Listen et TTS les erreurs dynamiques
ou construites par préfixe (p. ex. Audio capture: Configured microphone
unavailable, Pulse sink unavailable: …) sont également différées :
il faut un contrat de classification explicite, pas de correspondance
approximative. La bouche reste en quarantaine jusqu'à l'audit QBoard2.

### Points de vigilance

- Les deux axes Dynamixel ne sont jamais interchangés ; pas de
  puissance électrique AX inventée.
- La communication batterie perdue est STALE, pas ERROR.
- La base distingue commande d'arrêt envoyée et arrêt confirmé.
- Les capteurs arrière désactivés ne deviennent pas opérationnels
  lorsque les mesures avant/sol sont valides.
- Le LCD présente un défaut de cohérence de libellé dans le code
  actuel : ERROR + LCD Operational est possible lorsque le contrôle
  I2C a répondu mais que le bit de présence est absent. Le référentiel
  rend cette incohérence sans prétendre que l'écran fonctionne.
  Une correction côté contrôleur reste à traiter séparément.
  OK + LCD Operational ne vérifie que la présence au démarrage.
- Les diagnostics d'écoute, TTS et AIML sont des nouveaux référentiels
  de statut, pas des diagnostics physiques exécutés pendant le banc.
- Les messages destinés à être prononcés ne doivent pas être tous
  diffusés périodiquement. Le choix de notification restera au SBE.

## Validation

Tests dédiés : 13/13 localement ; banc déterministe : 707/707.
Aucune activation de registre ni modification de données sur Qbo.
Le banc ne nécessite aucun GPU ni modèle.

Depuis le répertoire source `~/qbo_ws/src/qbo_driver` :

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.diagnostic_knowledge_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2/diagnostics" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d4c.json"
```

La phase doit être validée sur Qbo avant fusion. Les messages réels
capturés en fonctionnement pourront compléter le contrat. Les cas
dynamiques et composites ne sont pas déclarés couverts à ce stade.

## Validation finale sur Qbo — 21 décembre 2026

159/159 tests unitaires réussis (confirmation Sylvain), 707/707 cas du rapport
`aiml_phase3d4c.json` : 162 correspondances valides, 468 événements inconnus
rejetés, 77 variantes invalides rejetées. Les 231 changements de sévérité
comprennent 229 rejets et deux correspondances LCD légitimes. Migration :
41/92 variantes rattachées, 51 en quarantaine. Aucun faux positif ni faux
négatif sur le banc. Validation expérimentale, sans activation ROS/SBE.
Les messages dynamiques et composites restent le périmètre de 3D.4D.
