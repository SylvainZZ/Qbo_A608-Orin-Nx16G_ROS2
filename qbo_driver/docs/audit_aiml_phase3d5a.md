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

> Mon contrôleur de batterie me signale que ma batterie est faible.
> Mon servomoteur de tête horizontal présente une erreur de lecture de registre.

L'ordre des éléments techniques suit le lot fourni, pas une priorité
inventée par l'AIML. Les compteurs structurés comptent les statuts
uniques, pas les pannes ni les sous-événements d'un statut composite.
Le décompte global n'est plus prononcé systématiquement. Les niveaux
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
  pas de paraphrase du message libre. Une annonce naturelle distingue
  le niveau publié (OK, avertissement, erreur, données non à jour)
  de la signification inconnue du message. Les pluriels comptent les
  statuts distincts, sans masquer les observations reconnues. Leur clé, niveau et raison sont
  conservés dans le résultat structuré.
- Les valeurs exactes, unités et niveaux possibles sont conservés.
  L'incertitude d'un niveau individuel dans un composite (arrondi
  au seuil) est aussi indiquée oralement. Un arrêt non confirmé reste
  non confirmé. Pas de détails stderr, d'identifiants Pulse libres,
  de deux-points dans les réponses des contrats actuels.
- Les formulations sont composées à partir des réponses auditées et
  de règles de présentation déterministes. Pas de réécriture LLM ni
  d'arbitrage automatique basé sur la gravité.

## Révision de la formulation vocale (avant fusion)

Trois corrections suite à la validation Qbo :

1. Les quatre niveaux des diagnostics inconnus disposent de formulations
   singulier/pluriel propres. Un niveau OK inconnu indique seulement
   un état normal publié, pas une interprétation certaine du message.
   Le résultat reste unrecognized ou partial.
2. Les compteurs globaux sont conservés dans les données structurées,
   mais n'ouvrent plus systématiquement la réponse vocale.
3. Le rendu peut regrouper des événements de même matériel, même ID,
   même niveau possible, même valeur/unité et même phrase. Le premier
   emplacement vocal porte le regroupement ; aucun événement technique
   ni référence source n'est effacé. Des erreurs jtop opaques identiques
   en parole sont annoncées comme des signalements dans plusieurs
   diagnostics, pas comme autant de pannes indépendantes. Les niveaux
   différents et les mesures distinctes ne sont pas regroupés.
   Les deux erreurs de lecture de registre pan/tilt adjacentes
   peuvent aussi partager la phrase « Mes deux servomoteurs de tête
   présentent une erreur de lecture de registre ». Si une autre alerte
   les sépare ou si la nature du défaut diffère, les phrases restent
   distinctes afin de ne pas réordonner les alertes.

La sortie additive `speech_segments` donne pour chaque segment son
texte, son type (event, unknown, uncertainty, jtop_disagreement), ses
indices d'événements et de statuts. Les segments de note peuvent
référencer des événements déjà annoncés. Les segments event couvrent
chaque événement exactement une fois ; unknown couvre tous les
statuts non interprétés. L'entrée, le reason, les événements, les
compteurs et leurs références sources ne changent pas.
Le SBE reste libre de décider si et quand une information doit être
prononcée.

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
- Validation Qbo confirmée par Sylvain : 212/212 tests (17,995 s)
  et 91/91 essais du rapport aiml_phase3d5a.json avant révision vocale.
- Révision vocale : 14 scénarios et 8 tests unitaires supplémentaires.
  105/105 essais ; 220 tests locaux, 218 réussis et 2 ignorés.
  Comparaison des 91 sorties techniques Qbo originales et locales
  révisées : égalité complète hors response et nouveau speech_segments.
  Validation finale Qbo confirmée par Sylvain : 220/220 tests et
  105/105 scénarios (aiml_phase3d5a_final.json). Comparaison directe
  des deux rapports Qbo par cas et lot : 91/91 résultats techniques
  identiques, 72 réponses vocales modifiées, 14 nouveaux cas validés.
- Non-régression : 707/707 statiques,
  630/630 wrapper, 329/329 dynamiques, 835/835 actions et 105/105
  formulations couvertes.
- Aucun changement des contrôleurs, packages d'environnement, index,
  SBE ou interfaces ROS. Pas de compilation ni de vectorisation.

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.diagnostic_synthesis_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2/diagnostics" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d5a_final.json"
```

Lors de l'intégration (phase ultérieure), définir le contrat SBE
d'enveloppe temporelle, la sélection des événements, les retours
partiels, la limite de durée de parole et le traitement des défauts
TTS/Listen. Ne pas confondre le texte synthétisé et la décision de le dire.
