# qbo_home_intent — Guide de référence complet

> **Qualification B1 — commandes désactivées.** Les lectures ne peuvent
> être effectuées que si un bridge est disponible ; aucun bridge réel ne doit
> être lancé pendant B. Le dry-run ne fait aucune requête HA, même en lecture.
> Toute intention nécessitant confirmation reste bloquée ; il n'existe pas
> encore de service de confirmation. `/execute` recalcule et compare
> l'intention à partir du texte original. Les statuts supplémentaires
> `NOT_EXECUTED=5` et `SIMULATED=6` distinguent analyse et simulation.
> Le mode `runner_tests --live` est volontairement désactivé.
> Voir [audit B1](docs/audit_home_assistant_b1.md).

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
              │       ├─ classifier.classify()
              │       └─ slot_extractor.extract()
              │       └─► HomeIntent(status=PARSED)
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
              │               └─► /ha_bridge/call_service  →  Home Assistant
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
   action HA. Avec exécution explicitement autorisée, l'exécuteur utilise
   le service HA adapté et le résultat est converti en réponse.

Pour une qualification sans commande réelle, toujours utiliser
`execute=false` ou le runner de scénarios YAML (hors mode `--live`).

### 1.3 Transitions de statut possibles

```text
PARSED ──(resolve)──► RESOLVED          → execute possible
                  └─► NEEDS_CLARIFICATION → spoken_response = question
                  └─► REJECTED           → spoken_response = message d'erreur

RESOLVED ──(execute)──► SUCCESS          → spoken_response = confirmation
                    └─► FAILED           → spoken_response = erreur HA
                    └─► NEEDS_CONFIRMATION → spoken_response = avertissement
                                             pending_action stocké en session
```

---

## 2. Fichiers de configuration privés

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
| capabilities.yaml | `capabilities` ; actions autorisées, lecture seule. |
| safety.yaml | `risk_levels`, `rules` ; règles ordonnées, critères d'entité/domaine/action/condition, avertissement et confirmation. |

Le modèle de sécurité public est non opérationnel et ne remplace jamais
les règles de sécurité qualifiées du domicile. Les chemins explicites des
constructeurs restent disponibles pour les tests unitaires.

## 3. Connaissances privées

- `home_objects.yaml` : `objects`, liste d'objets avec `entity_id`,
  `area`, `device_class`, `label`, `aliases` et attributs associés.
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
pas considérée comme une réussite. Le mode `--live` reste distinct et
peut exécuter des commandes réelles.

Exemple de schéma générique non opérationnel :

```yaml
tests:
  - text: "allume la lampe"
    expected:
      intent_type: control
```

Les résultats attendus doivent être adaptés à la configuration privée
de l'opérateur. Ne pas remplacer les tests réels par ce seul exemple.

## 5. Heuristique action → device_class

Quand `device_class` est vide après l'extraction de slots (l'utilisateur n'a
pas nommé le type d'appareil), le nœud infère le type depuis l'action :

```python
_ACTION_DEFAULT_CLASS = {
    "turn_on"        : "light",   # "allume le bureau" → cherche light dans bureau
    "turn_off"       : "light",   # "éteins le salon"  → cherche light dans salon
    "set_brightness" : "light",
    "set_color"      : "light",
    "open"           : "cover",   # "ouvre dans le bureau" → cherche cover dans bureau
    "close"          : "cover",
    "stop"           : "cover",
    "set_position"   : "cover",
    "set_temperature": "climate",
    "select_option"  : "select",
    "read_temperature": "sensor",
    "read_power"     : "sensor",
    "read_energy"    : "sensor",
}
```

> Si l'utilisateur dit "allume le bureau" → `device_class=light` → resolver
> filtre sur `(area=bureau, device_class=light)` → `light.exemple_1`.
>
> Si l'utilisateur dit "ouvre le salon" → `device_class=cover` → resolver
> filtre sur `(area=salon, device_class=cover)` → `cover.exemple_1`.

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
| 0      | `STATUS_SUCCESS`            | « J'ai allumé lumiere bureau. »                  |
| 1      | `STATUS_FAILED`             | « Je ne peux pas accéder à la maison... »        |
| 2      | `STATUS_CANCELLED`          | (annulation en cours de confirmation)            |
| 3      | `STATUS_NEEDS_CONFIRMATION` | « Je vais ouvrir le portail. Confirmez-vous ? »  |
| 4      | `STATUS_NEEDS_CLARIFICATION`| « Dans quelle pièce ? »                          |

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

Le runner YAML ne déclenche pas d'action réelle. Le mode vocal historique
`--live` active au contraire l'exécution des intentions ; ne l'utiliser
que volontairement dans un environnement qualifié.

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

Le nettoyage de la configuration ne modifie ni les types ROS, ni les
services de parse/exécution, ni le SBE. Si le build précédent a conservé
des copies personnelles sous `install/share`, les examiner après
qualification avant un nettoyage local ciblé.
