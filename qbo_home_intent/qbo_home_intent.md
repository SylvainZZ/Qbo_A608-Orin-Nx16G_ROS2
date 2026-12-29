# qbo_home_intent — Guide de référence complet

> **Bilan de qualification B4.5 (29/12/2026).** Référentiel privé validé
> à 9/9 ; chaîne ROS/HA à 17/29 (5 lectures sur 5 tentées, 5 simulations,
> 7 refus). La qualification des 29 scénarios reste incomplète ;
> les commandes réelles, l'intégration vocale et le SBE restent hors
> qualification. Voir le [bilan et les écarts restants](docs/audit_home_assistant_b4.md#b45--bilan-de-clôture-de-la-qualification-initiale-29-décembre-2026).

> **Qualification B4.2 — commandes désactivées.** Les lectures d'états et
> mesures validées par Home Intent sont qualifiées en lot avec le runner YAML,
> bridge READY et accord opérateur. Les contrôles restent exclusivement
> simulés ou refusés ; une lecture inconnue/indisponible échoue explicitement.
> Le dry-run ne fait aucune requête HA, même en lecture.
> Toute intention nécessitant confirmation reste bloquée ; il n'existe pas
> encore de service de confirmation. `/execute` recalcule et compare
> l'intention à partir du texte original. Les statuts supplémentaires
> `NOT_EXECUTED=5` et `SIMULATED=6` distinguent analyse et simulation.
> Le mode `runner_tests --live` est volontairement désactivé.
> Voir [audit B1](docs/audit_home_assistant_b1.md), [audit B3](docs/audit_home_assistant_b3.md)
> et [audit B4.1](docs/audit_home_assistant_b4.md).

## 1. Ordre d'exécution dans le nœud `/home_intent`

### 1.1 Vue d'ensemble

```text
ros2 service call /home_intent/parse  {text, session_id, resolve, execute}
              │
              ▼
      HomeIntentNode._handle_parse()
              │
              ├─► _parse()          ← toujours exécuté
              │       │
              │       ├─ normalizer.normalize()
              │       └─ slot_extractor.extract()
              │       └─► HomeIntent(status=PARSED | NEEDS_CLARIFICATION | REJECTED)
              │
              ├─► _resolve()        ← si resolve=true ou execute=true
              │       │
              │       ├─ heuristique action → device_class (si vide)
              │       ├─ resolver.resolve()
              │       ├─ validator.validate_action()
              │       └─ validator.get_risk()
              │       └─► HomeIntent(status=RESOLVED | NEEDS_CLARIFICATION | REJECTED)
              │
              ├─► _execute()        ← si execute=true ET status=RESOLVED
              │       │
              │       └─ executor.execute()
              │               │
              │               └─► /ha_bridge/get_entity_state (lecture seule)
              │               └─► IntentResult(status=SUCCESS | FAILED | TIMEOUT)
              │
              └─► _build_status_result()  ← si execute=false OU status≠RESOLVED
                      │
                      └─► spoken_response via response_builder
```

---

### 1.2 Étape par étape : exemple fictif

Exemple pédagogique, **aucune entité réelle** : « allume la lampe de la
pièce exemple ». L'opérateur doit définir les vrais alias, objets et
règles de sécurité dans sa configuration privée.

1. `_handle_parse` reçoit le texte et les indicateurs `resolve`/`execute`.
2. `_parse()` normalise la phrase, classe l'intention et extrait l'action,
   la zone, la classe de périphérique et les éventuels paramètres.
3. `_resolve()` recherche les objets de la base privée. Une entité
   explicitement nommée doit être trouvée exactement ; une ambiguïté
   demande une clarification.
4. Le validateur contrôle les capacités et les règles de sécurité
   privées. Le risque et la confirmation requise sont rattachés à l'intention.
5. Avec `execute=false`, le service renvoie le résultat sans appeler une
   action HA. En B4.2, le mode de qualification par lot autorise les
   lectures validées ; aucune commande d’écriture HA ne peut être émise.

Pour une qualification sans commande réelle, toujours utiliser
`execute=false` ou le runner de scénarios YAML (hors mode `--live`).

### 1.3 Transitions de statut possibles

```text
PARSED ──(resolve)──► RESOLVED          → execute possible
                  └─► NEEDS_CLARIFICATION → spoken_response = question
                  └─► REJECTED           → spoken_response = message d'erreur

RESOLVED ──(execute, lecture)──► SUCCESS  → spoken_response = information
                    └─► FAILED           → spoken_response = erreur HA
                    └─► NEEDS_CONFIRMATION → spoken_response = avertissement
                                             pending_action stocké en session
```

---

## 2. Fichiers de configuration privés

Voir le [guide de construction des référentiels](docs/reference_configuration.md)
pour les schémas, exemples génériques et règles de qualification.

Les ressources nominales sont lues exclusivement depuis
`~/qbo_private/home_intent/` (répertoire opérateur 0700).
Aucun fallback vers `src`, `install/share` ou les exemples publics.
Un fichier requis manquant provoque un échec explicite de chargement.

Les installations existantes doivent préserver leurs YAML actuels, sans
remplacer les règles qualifiées par des exemples. Les nouveaux opérateurs
peuvent copier et adapter les fichiers `*.example.yaml` depuis le package
share ou le dépôt ; retirer le suffixe `.example` dans le répertoire privé.

```text
~/qbo_private/home_intent/
├── config/
│   ├── actions.yaml
│   ├── areas.yaml
│   ├── aliases.yaml
│   ├── capabilities.yaml
│   └── safety.yaml
├── knowledge/
│   ├── home_objects.yaml
│   ├── virtual_objects.yaml
│   └── ha_entities.json
└── tests/
    └── *.yaml
```

| Fichier | Structure / utilisation |
| --- | --- |
| actions.yaml | `control`, `query` ; verbes normalisés, actions, cibles documentaires, paramètres. |
| areas.yaml | `areas` ; identifiant de zone → alias associés. |
| aliases.yaml | `devices`, `sensors` ; alias, classe de périphérique, éventuel identifiant HA. |
| capabilities.yaml | `capabilities` ; actions autorisées, lecture seule, plages et listes canoniques. |
| safety.yaml | `risk_levels`, `rules` ; toutes les règles applicables, critères d'entité/domaine/action/condition, avertissement et confirmation. |

Le modèle de sécurité public est non opérationnel et ne remplace jamais
les règles de sécurité qualifiées du domicile. Les chemins explicites des
constructeurs restent disponibles pour les tests unitaires. Les clés YAML
dupliquées, fusions et références invalides sont refusées. Avant lancement,
faire le contrôle B3 séparé : `python3 -B qbo_home_intent/scripts/probe_b3.py --private-check`.
Ne jamais écraser les ressources privées avec les exemples publics.

## 3. Connaissances privées

- `home_objects.yaml` : `objects`, liste d'objets avec `entity_id`,
  `area`, `device_class`, `label`, `aliases` et attributs associés.
  `label_is_alias: false` (facultatif) conserve le libellé pour affichage
  sans en faire un alias implicite ; les alias explicites restent actifs.
  La section facultative `pending_read_groups` est un brouillon privé
  de futures lectures multi-sources, non utilisé par le moteur actuel.
  La section facultative `opening_bindings` associe des actionneurs
  et des capteurs de retour déjà référencés, avec sémantique métier
  vérifiée (pas-à-pas, ouverture dédiée, sens physique du contact).
  Elle ne crée aucune permission et ne déduit jamais une position
  à partir de l'état du switch. Voir le guide B4.4D.
- `virtual_objects.yaml` : liste `virtual_objects`, même principe
  pour les abstractions et associations.
- `ha_entities.json` : export en lecture des entités HA, états,
  attributs et zones, contenant des informations propres à l'habitation.
  Cet inventaire n'est pas nécessaire à l'ouverture des YAML par le
  résolveur. Il ne doit pas être publié.

Exemple de forme fictive pour un objet :

```yaml
objects:
  - entity_id: light.exemple
    area: piece_exemple
    device_class: light
    label: lampe exemple
    aliases: [lampe exemple]
```

Les exports du synchroniseur sont limités à des fichiers JSON dans
`~/qbo_private/home_intent/knowledge/`, avec écriture atomique et
permissions 0600. Il n'y a plus de copie automatique vers Git ou
`install/share`. Le terminal peut afficher les données réelles : ne
pas diffuser ce résultat ou le journaliser dans le dépôt.

## 4. Scénarios de qualification

Les suites de qualification spécifiques à une habitation sont stockées
dans `~/qbo_private/home_intent/tests/`. Les quatre suites historiques
ont été préservées par copie opérateur lors de la migration. Les tests
automatisés génériques sont dans `test/`.

Le runner appelle le service de parse/résolution avec `execute=false`
pour chaque scénario YAML. Une suite manquante ou vide de fichiers n'est
pas considérée comme une réussite. Le mode `--live` est désactivé.

Exemple de schéma générique non opérationnel :

```yaml
tests:
  - text: "allume la lampe"
    expected:
      intent_type: control
```

Les résultats attendus doivent être adaptés à la configuration privée
de l'opérateur. Ne pas remplacer les tests réels par ce seul exemple.

## 5. Résolution et capacités B3

Le moteur ne choisit plus lumière par défaut pour allumer/éteindre : il
demande un type ou un équipement explicite. Les actions spécialisées
peuvent inférer une classe (par exemple position → cover, température
mesurée → temperature), mais jamais une cible absente. La résolution
combine l'identifiant, la zone, la classe et le nom sans fallback
permissif. Les actions, paramètres, unités et capacités sont validés ;
les ambiguïtés et rejets possèdent un `reason_code`.
Voir [le contrat B3](docs/audit_home_assistant_b3.md).

---

## 6. Concurrence et gestion des timeouts

### Problème

`rclpy.spin_until_future_complete()` depuis un callback de service bloque
l'unique thread de l'exécuteur → la réponse du client ha_bridge n'est jamais
traitée → timeout systématique (la lumière s'allume quand même car HA reçoit
la commande via WebSocket avant que le timeout ne soit détecté).

### Solution implémentée

```
main.py
  └─ MultiThreadedExecutor.spin()
       ├─ Thread 1 : callback _handle_parse  (ReentrantCallbackGroup)
       │    └─ executor._wait(future)  ← polling 10 ms
       │                                  (ne bloque pas d'autres threads)
       └─ Thread 2 : callback réponse ha_bridge
            └─ future.set_result()  ← Thread 1 sort du polling
```

`ReentrantCallbackGroup` est nécessaire sur les services **et** les clients
pour que leurs callbacks puissent s'exécuter en parallèle dans le même
`MultiThreadedExecutor`.

---

## 7. Récapitulatif des statuts

### `HomeIntent.status` (après `_resolve`)

| Valeur | Constante                  | Que faire côté appelant                        |
|--------|----------------------------|------------------------------------------------|
| 0      | `STATUS_PARSED`            | Slots extraits, pas encore résolu              |
| 1      | `STATUS_RESOLVED`          | Prêt pour `_execute`                           |
| 2      | `STATUS_NEEDS_CLARIFICATION`| Vocaliser `result.spoken_response` (question) |
| 3      | `STATUS_REJECTED`          | Vocaliser `result.spoken_response` (erreur)    |

### `IntentResult.status` (après `_execute` ou `_build_status_result`)

| Valeur | Constante                   | Exemple de `spoken_response`                     |
|--------|-----------------------------|--------------------------------------------------|
| 0      | `STATUS_SUCCESS`            | « Mesure : 21 °C. »                  |
| 1      | `STATUS_FAILED`             | « Je ne peux pas accéder à la maison... »        |
| 2      | `STATUS_CANCELLED`          | (annulation en cours de confirmation)            |
| 3      | `STATUS_NEEDS_CONFIRMATION` | « Confirmez-vous cette action ? »  |
| 4      | `STATUS_NEEDS_CLARIFICATION`| « Dans quelle pièce ? »                          |
| 5      | `STATUS_NOT_EXECUTED` | Analyse sans exécution |
| 6      | `STATUS_SIMULATED` | Simulation locale sans HA |

---

## 8. Commandes de lancement et qualification

### Nœud principal

```bash
ros2 launch qbo_home_intent home_intent.launch.py
```

Avant lancement, vérifier que les sept YAML nominaux sont disponibles dans
le répertoire privé et que les règles de sécurité sont celles qualifiées.
Le bridge HA utilise son propre fichier de paramètres privé.

### Tests et scénarios en lecture seule

```bash
# Tests génériques hors ROS et sans action HA, depuis qbo_ws/src
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" \
  python3 -m unittest discover -s qbo_home_intent/test -v

# Scénarios spécifiques à la maison (service de parse déjà démarré)
ros2 run qbo_home_intent runner_tests

# Sélection explicite d'une suite privée
ros2 run qbo_home_intent runner_tests \
    "$HOME/qbo_private/home_intent/tests/safety_commands.yaml"
```

Le runner YAML est parse-only par défaut : aucune lecture ni écriture HA.
Le mode `--diagnose` (B4.3) compare les scénarios aux références privées
actuelles avec les méthodes de production, sans instancier un nœud ROS,
un exécuteur ou un client HA. Il fournit un rapport anonyme détaillant
les écarts de parsing, les critères et nombres de candidats, et les
indices d'archives inactives. Aucun état HA réel ni fichier n'est modifié.
Le mode `--reference-plan` (B4.4A) prépare les compléments d'inventaire
des scénarios non résolus à partir du dernier export HA privé (< 24 h).
Il distingue les ID exacts des choix à valider localement, sans aucun
appel HA ni modification de fichier. `--local-details` affiche les
repères et les valeurs privées pour la sélection sur Qbo uniquement.
Le mode vocal historique `--live` est désactivé durant la qualification.
`--read-only` teste toute la chaîne en une passe : les questions positives
des YAML existants sont lues si l'entité attendue (ou zone et classe) est
vérifiée ; commandes en dry-run et demandes ambiguës/sensibles refusées.
La clé facultative `read` précise un code de lecture attendu. Aucune
écriture HA. Le compte rendu est anonymisé par défaut.
Voir [guide B4](docs/audit_home_assistant_b4.md) et
[exemples fictifs](test/scenarios.example.yaml). Les détails d'échec
peuvent être affichés avec `--local-details` (ne pas partager ce rapport).

### Synchronisation Home Assistant

La synchronisation nécessite le bridge HA connecté. Elle lit les états
et écrit l'inventaire dans le répertoire privé ; elle ne commande pas
d'appareil. Un export filtré écrit aussi un résultat : choisir un nom
séparé afin de ne pas remplacer l'inventaire complet.

```bash
ros2 run qbo_home_intent ha_entities_sync

ros2 run qbo_home_intent ha_entities_sync -d light \
    -o "$HOME/qbo_private/home_intent/knowledge/ha_entities_filtered.json"
```

### Inspection ROS 2

```bash
ros2 node list
ros2 service list
ros2 topic list
```

B3 ajoute `reason_code` à HomeIntent : recompiler qbo_home_interfaces et
qbo_home_intent. Le SBE reste inchangé et désactivé. Si le build précédent a conservé
des copies personnelles sous `install/share`, les examiner après
qualification avant un nettoyage local ciblé.
