# AIML — Phase 3D.5A : synthèse déterministe de diagnostics multiples

Base : PR #22 (3D.4E), `c768b675acf8422450034c52515b814a0cc9fb9d`.

## Objectif et limites

Le module candidat `diagnostic_synthesis.py` compose une annonce à
partir d'un lot structuré de diagnostics, sans modifier la logique de
production. Il utilise exclusivement les contrats statiques et dynamiques
validés en 3D.4C/D. Il ne consulte pas ROS, ne lance pas TTS, ne charge
ni LLM, ni embedding, ni FAISS. Le SBE reste inchangé.

Le SBE sélectionnera à terme le lot, les priorités, la fenêtre temporelle,
la politique de répétition/rétablissement et le moment de la parole.
Le candidat n'a pas d'horloge, ne vérifie pas la fraîcheur ni l'authenticité
des publications, ne mémorise aucun événement et ne déclenche aucune action.
La sélection de lots homogènes dans le temps est à garantir côté appelant.
Ne pas transmettre tout le flux /diagnostics périodique directement.

## Contrat candidat

`DiagnosticSynthesis(knowledge_dir).synthesize(batch)` reçoit au plus
16 observations, une par couple matériel/statut, avec répétitions exactes
autorisées. Liste ou tuple, chaque observation contient exclusivement
`key` (hardware_id|status.name), `severity` (niveau ROS normalisé ou
entier/octet ROS), `message` (message source intact). Les champs
supplémentaires, données malformées, lots trop volumineux sont rejetés
entièrement, sans troncature ni sélection implicite. Ne pas fournir une
phrase libre ou un diagnostic déjà reformulé. La limite 16 est un choix
de contrat candidat, pas une contrainte matérielle.

Exemple de lot (simulé, pas de publication de diagnostics ROS) :

```json
[
  {"key":"Qboard_3|battery_ctrl: Battery Status","severity":"warn",
   "message":"Battery Controller: Low battery"},
  {"key":"qbo_dynamixel|qbo_dynamixel: head_pan_joint","severity":"error",
   "message":"Register read failed"}
]
```

Annonce déterministe :

> J’ai reçu 1 état au niveau avertissement et 1 état au niveau erreur.
> Mon contrôleur de batterie me signale que ma batterie est faible.
> Mon servomoteur de tête horizontal présente une erreur de lecture de registre.

L'ordre des éléments reconnus suit le lot fourni, pas une priorité
inventée par l'AIML. Les nombres annoncés comptent les statuts uniques,
pas les pannes ni les sous-événements d'un statut composite. Les niveaux
`ok`, `warn`, `error` et `stale` restent distincts. Les états OK
avec restriction (ex. acquisition arrière désactivée) ne sont pas
supprimés. La réponse ne prétend jamais que tout le robot est opérationnel.

## Agrégation, fidélité, incertitude

- Répétitions exactes d'un même statut (clé normalisée, même niveau,
  même message) : une seule interprétation, conservation de tous les
  indices d'entrée.
- Deux observations différentes du même statut (valeur, message ou
  niveau) : `conflicting_status`, aucune réponse ni résultat partiel.
  Les indices en conflit sont retournés ; l'appelant doit sélectionner
  les observations pertinentes, pas laisser l'AIML deviner la plus récente.
- États jtop exacts waiting/expired/disconnected identiques pour le même
  matériel : une seule formulation avec plusieurs références sources.
  Aucun rapprochement sur le seul texte, aucune fusion des deux axes
  Dynamixel, mesures distinctes ou erreurs opaques. Le décompte des
  statuts sources reste inchangé. Si les indications jtop diffèrent,
  toutes sont conservées et la divergence est annoncée.
- Diagnostics inconnus, sévérités incompatibles ou composites invalides :
  pas de paraphrase du message libre. Une annonce explicite indique le
  nombre de statuts non interprétés par niveau, sans masquer les
  observations correctement reconnues. Leur clé, niveau et raison sont
  conservés dans le résultat structuré.
- Les valeurs exactes, unités et niveaux possibles sont conservés.
  L'incertitude d'un niveau individuel dans un composite (arrondi
  au seuil) est aussi indiquée oralement. Un arrêt non confirmé reste
  non confirmé. Pas de détails stderr, d'identifiants Pulse libres,
  de deux-points dans les réponses des contrats actuels.
- Les formulations sont composées exclusivement à partir des réponses
  auditées. Ce n'est pas encore une synthèse générative : plusieurs
  événements différents gardent chacun leur phrase pour ne pas perdre
  de sens. Pas de résumé compressif, réécriture LLM, ou arbitrage
  automatique basé sur la gravité.

Sortie : `reason` matched/partial/unrecognized ou erreur de contrat
(empty_batch, invalid_batch, batch_too_large, invalid_status,
conflicting_status), `response` chaîne ou None, `statuses` avec
indices initiaux, niveau agrégé, raison du parser et indices des
événements, `events` avec ID canonique, niveaux possibles, valeur,
unité, phrase et références aux statuts. Compteurs de réception,
déduplication, fusion, inconnus, niveaux, incertitude. Une réponse
partielle ne constitue pas un succès complet ; aucune sortie ne
déclenche la parole sans décision du SBE. Si un statut est invalide
ou contradictoire, l'appelant doit traiter explicitement l'erreur
de contrat avant une nouvelle tentative.

## Validation

- 91 cas de synthèse : cas indépendants, 54 paires ordonnées de
  diagnostics, conflits, inconnus, doublons, composites, données
  périmées, valeurs et incertitude, non-divulgation du message libre.
- Vérification des empreintes et témoins des sources 3D.4C/D avant
  le benchmark. Contrats diagnostics inchangés.
- 18 nouveaux tests unitaires. Total local : 212 exécutés,
  210 réussis, deux ignorés (ROS Humble/FAISS indisponibles).
- 91/91 essais de synthèse. Non-régression : 707/707 statiques,
  630/630 wrapper, 329/329 dynamiques, 835/835 actions et 105/105
  formulations couvertes. En attente de validation Qbo.
- Aucun changement des contrôleurs, packages d'environnement, index,
  SBE ou interfaces ROS. Pas de compilation ni de vectorisation.

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2/diagnostics" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d5a.json"
```

Lors de l'intégration (phase ultérieure), définir le contrat SBE
d'enveloppe temporelle, la sélection des événements, les retours
partiels, la limite de durée de parole et le traitement des défauts
TTS/Listen. Ne pas confondre le texte synthétisé et la décision de le dire.
