# qbo_home_assistant — Documentation

> **Bilan B4.5 :** bridge observé READY sur Qbo ; cinq lectures de la
> chaîne Home Intent validées sur cinq tentées. Douze scénarios
> fonctionnels restent en écart (17/29). La reconnexion sur réseau
> réel et les commandes ne sont pas qualifiées. Le verrou READ_ONLY
> reste obligatoire, y compris via ROS direct. Voir le
> [bilan de qualification](../qbo_home_intent/docs/audit_home_assistant_b4.md).

> **Qualification B1 — lecture seule obligatoire.** Le service
> `/ha_bridge/call_service` reste découvert par ROS 2, mais renvoie toujours
> `success=false`, `READ_ONLY` et aucun résultat. Il n'envoie aucune
> requête d'écriture. Les exemples historiques de commandes ci-dessous
> illustrent le contrat, pas des commandes à exécuter. Ne pas démarrer le
> bridge réel pendant la phase B. Voir le [rapport B1](../qbo_home_intent/docs/audit_home_assistant_b1.md).

> **B2 — transport fiabilisé.** Voir le [rapport B2](docs/audit_home_assistant_b2.md)
> pour les délais, la reconnexion, les statuts et le probe localhost.
> Les exemples de lectures réelles ci-dessous ne sont à utiliser qu'en phase C.
> Toutes les commandes restent interdites, jusque dans le transport.

## Principe de fonctionnement

### Architecture générale

```text
┌─────────────────────────────────────────────────────────────────┐
│  Environnement ROS2 (Qbo)                                       │
│                                                                 │
│   ┌──────────────────────┐    topics       ┌──────────────────┐ │
│   │  Nœuds Qbo           │◄──────────────  │  ha_bridge node  │ │
│   │  (NLP / AIML / TTS)  │                 │                  │ │
│   │                      │───services───►  │  ha_websocket.py │ │
│   └──────────────────────┘                 │  ha_client.py    │ │
│                                            └────────┬─────────┘ │
└─────────────────────────────────────────────────────┼───────────┘
                                                      │ WebSocket
                                                      │ ws://IP:8123
                                            ┌─────────▼─────────┐
                                            │   Home Assistant  │
                                            │   (KNX / capteurs │
                                            │    / volets…)     │
                                            └───────────────────┘
```

### Flux de données

#### États → topics (push temps réel)

Le superviseur s'abonne à `state_changed` avant la récupération initiale
des états. Les événements reçus pendant la synchronisation sont fusionnés
avec le snapshot selon les dates HA ; aucun état READY n'est publié avant
la fin de cette opération. Après READY, les événements sont publiés sur
`~/entity_state`, avec filtrage des mises à jour antérieures ou égales
au dernier horodatage connu. Un `new_state=null` est signalé par le
marqueur local `state=removed`. Le cache métier, la péremption et
l'horodatage HA dans les messages ROS restent à traiter en B4.

#### Services ROS 2 (lecture seule)

| Service ROS2 | Usage |
|---|---|
| `~/call_service` | Toujours refusé : READ_ONLY |
| `~/get_entity_state` | Lecture d'une entité lorsque READY |
| `~/get_all_states` | Lecture des états, avec filtre optionnel |

Une lecture HA est bornée à 8 s, à l'intérieur d'une attente ROS de 12 s.
Les erreurs de transport et refus HA ne deviennent pas des lectures vides
réussies. Aucun rejeu automatique d'une requête.

#### Reconnexion automatique

`~/connection` est latched. Le champ `connected` vaut true uniquement
en READY (authentification, souscription et snapshot terminés).
Le champ `message` contient un état stable éventuellement suivi d'un
code (DISCONNECTED, CONNECTING, AUTHENTICATING, SYNCHRONIZING, READY,
DEGRADED, AUTH_ERROR). Le champ historique `ha_url` reste vide.

Nouvelle session, souscription et snapshot à chaque reconnexion.
Les échecs consécutifs augmentent le délai (base `reconnect_delay_s`,
plafond 60 s au moins égal à la base) ; le délai reprend sa valeur
initiale après READY. AUTH_ERROR signale un refus explicite du jeton :
aucune tentative automatique supplémentaire avant correction et
redémarrage par l'opérateur. Le snapshot périodique optionnel
(`all_states_period_s` ≤ 0 le désactive) ne se superpose pas à un autre.

### Modèle de concurrence

- `AsyncRuntime` possède une boucle asyncio sur un thread indépendant.
- `ConnectionSupervisor` possède la session et contrôle la disponibilité.
- `HaClient` et `HAWebSocket` fournissent les opérations bornées et une
  seule boucle de réception multiplexant les réponses par ID.
- Les futures expirées ou annulées sont retirées ; la fin du transport
  libère les requêtes en attente. L'arrêt annule le superviseur, ferme
  le transport et attend la fin du thread.

---

## Mise en œuvre

### Prérequis

- ROS2 Humble (ou supérieur) installé sur la machine Qbo
- Python ≥ 3.10
- Package `websockets` : `pip install websockets`
- Token d'accès longue durée Home Assistant (voir ci-dessous)

### Obtenir le token Home Assistant

1. Se connecter à l'interface web HA (`http://IP:8123`)
2. Cliquer sur le profil utilisateur (icône en bas à gauche)
3. Descendre jusqu'à **Jetons d'accès longue durée** → **Créer un jeton**
4. Nommer le jeton `qbo` et copier la valeur (visible une seule fois)

### Structure du workspace ROS2

```text
ros2_ws/
└── src/
    ├── qbo_ha_interfaces/     ← interfaces (msgs / srvs) — build ament_cmake
    │   ├── CMakeLists.txt
    │   ├── package.xml
    │   ├── msg/
    │   │   ├── EntityState.msg
    │   │   └── HaConnectionStatus.msg
    │   └── srv/
    │       ├── CallHaService.srv
    │       ├── GetEntityState.srv
    │       └── GetAllStates.srv
    └── qbo_home_assistant/    ← nœud Python — build ament_python
        ├── package.xml
        ├── setup.py
        ├── config/
        │   └── ha_bridge_params.yaml
        ├── launch/
        │   └── ha_bridge.launch.py
        └── qbo_home_assistant/
            ├── ha_websocket.py     # client WS bas niveau
            ├── ha_client.py        # helpers haut niveau
            ├── ha_bridge_node.py   # nœud ROS2
            └── main.py
```

### Compilation

```bash
cd ~/ros2_ws

# Installer les dépendances système
rosdep install --from-paths src --ignore-src -r -y

# Compiler dans l'ordre (interfaces d'abord)
colcon build --packages-select qbo_ha_interfaces
colcon build --packages-select qbo_home_assistant

# Sourcer l'environnement
source install/setup.bash
```

### Configuration privée

Le fichier `config/ha_bridge_params.yaml` est uniquement un modèle public
sans adresse ni jeton réels. Ne pas modifier ce modèle avec des données
personnelles.

Copier le modèle hors dépôt (ne pas écraser un fichier privé existant) :

```bash
install -d -m 700 ~/.config/qbo_home_assistant
if [ ! -e ~/.config/qbo_home_assistant/ha_bridge_params.yaml ]; then
    install -m 600 src/qbo_home_assistant/config/ha_bridge_params.yaml \
        ~/.config/qbo_home_assistant/ha_bridge_params.yaml
fi
```

Éditer uniquement le fichier privé avec l'adresse WebSocket réelle et un
jeton Home Assistant actif, créé séparément par l'opérateur. Ne pas transmettre
le jeton par la ligne de commande, dans Git, les journaux ou la discussion.
L'ancien jeton révoqué ne doit pas être réutilisé. Ne pas lancer le bridge
avec une configuration incomplète.

### Lancement

#### Charge automatique du fichier privé

```bash
ros2 launch qbo_home_assistant ha_bridge.launch.py
```

Le launch recherche `~/.config/qbo_home_assistant/ha_bridge_params.yaml`.
Un autre fichier privé peut être explicitement sélectionné :

```bash
ros2 launch qbo_home_assistant ha_bridge.launch.py \
    params_file:="$HOME/.config/qbo_home_assistant/ha_bridge_params.yaml"
```

Les arguments historiques `ha_ws_url`, `ha_token`, `reconnect_delay_s`
et `all_states_period_s` sont conservés comme overrides explicites. Leurs
valeurs par défaut vides ne masquent pas le contenu du YAML. Préférer le
fichier privé aux arguments de connexion, particulièrement pour le jeton.

#### Via le fichier YAML directement

```bash
ros2 run qbo_home_assistant ha_bridge \
  --ros-args --params-file "$HOME/.config/qbo_home_assistant/ha_bridge_params.yaml"
```


---

## Tests

### 1. Vérifier que le nœud tourne et qu'il est connecté

```bash
# Dans un terminal
ros2 topic echo /ha_bridge/connection
```

Sortie attendue (connexion établie) :

```yaml
stamp: {sec: 1753920000, nanosec: 0}
connected: true
ha_url: ''
message: READY
```

### 2. Surveiller les changements d'état en temps réel

```bash
ros2 topic echo /ha_bridge/entity_state
```

Appuyer sur un interrupteur KNX depuis le bâtiment ; la sortie doit afficher
immédiatement l'événement correspondant :

```yaml
stamp: {sec: 1753920145, nanosec: 320000000}
entity_id: light.exemple_01
domain: light
friendly_name: Chambre 1
state: 'on'
attributes: '{"friendly_name": "Équipement exemple"}'
area_id: ''
---
stamp: {sec: 1753920147, nanosec: 80000000}
entity_id: sensor.exemple_01
domain: sensor
friendly_name: Température extérieure
state: '18.4'
attributes: '{"unit_of_measurement": "°C", "device_class": "temperature",
              "state_class": "measurement"}'
area_id: ''
```

---

## Exemples de service — installation réelle

Les `entity_id` sont dérivés des noms définis dans `knx.yaml` par slugification
(minuscules, accents supprimés, espaces → `_`).

---

### Éclairage (`light`)

#### Allumer le Salon

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'light', service: 'turn_on', entity_id: 'light.exemple_02', service_data: ''}"
```

```yaml
success: true
result: '{"id": 12, "type": "result", "success": true, "result": {"context": {"id": "abc123"}}}'
error_message: ''
```

#### Allumer le Salon avec dimmer à 40 %

(Le Salon dispose d'une adresse `brightness_address` — le dimmer est supporté.)

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'light', service: 'turn_on', entity_id: 'light.exemple_02', \
    service_data: '{\"brightness_pct\": 40}'}"
```

```yaml
success: true
result: '{"id": 13, "type": "result", "success": true, "result": {"context": {"id": "def456"}}}'
error_message: ''
```

#### Éteindre la lumière du Bureau

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'light', service: 'turn_off', entity_id: 'light.exemple_03', service_data: ''}"
```

```yaml
success: true
result: '{"id": 14, "type": "result", "success": true, "result": {"context": {"id": "ghi789"}}}'
error_message: ''
```

#### Éteindre toutes les lumières

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'light', service: 'turn_off', entity_id: '', service_data: ''}"
```

> Sans `entity_id`, HA éteint toutes les entités du domaine `light`.
> Pour ne cibler qu'une pièce, fournir l'`area_id` dans `service_data` :
> `service_data: '{"area_id": "salon"}'`

#### Lister toutes les lumières et leur état

```bash
ros2 service call /ha_bridge/get_all_states qbo_ha_interfaces/srv/GetAllStates \
  "{domain_filter: 'light'}"
```

```yaml
success: true
states:
  - entity_id: light.exemple_04
    friendly_name: Atelier
    state: 'off'
    attributes: '{"friendly_name": "Équipement exemple"}'
  - entity_id: light.exemple_03
    friendly_name: Bureau
    state: 'on'
    attributes: '{"friendly_name": "Équipement exemple"}'
  - entity_id: light.exemple_02
    friendly_name: Salon
    state: 'on'
    attributes: '{"brightness": 102, "friendly_name": "Équipement exemple"}'
  # … 23 autres lumières
error_message: ''
```

---

### Volets roulants (`cover`)

#### Fermer le volet du Salon

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'cover', service: 'close_cover', \
    entity_id: 'cover.exemple_01', service_data: ''}"
```

```yaml
success: true
result: '{"id": 15, "type": "result", "success": true, "result": {"context": {"id": "jkl012"}}}'
error_message: ''
```

#### Ouvrir le volet du Bureau

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'cover', service: 'open_cover', \
    entity_id: 'cover.exemple_02', service_data: ''}"
```

```yaml
success: true
result: '{"id": 16, "type": "result", "success": true, "result": {"context": {"id": "mno345"}}}'
error_message: ''
```

#### Positionner le volet de Cuisine à 30 % (protection solaire)

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'cover', service: 'set_cover_position', \
    entity_id: 'cover.exemple_03', \
    service_data: '{\"position\": 30}'}"
```

```yaml
success: true
result: '{"id": 17, "type": "result", "success": true, "result": {"context": {"id": "pqr678"}}}'
error_message: ''
```

#### Arrêter le volet de la Salle à manger A

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'cover', service: 'stop_cover', \
    entity_id: 'cover.exemple_04', service_data: ''}"
```

#### Lister tous les volets et leurs positions

```bash
ros2 service call /ha_bridge/get_all_states qbo_ha_interfaces/srv/GetAllStates \
  "{domain_filter: 'cover'}"
```

```yaml
success: true
states:
  - entity_id: cover.exemple_01
    friendly_name: Volet roulant_SW Salon
    state: closed
    attributes: '{"current_position": 0, "device_class": "shutter"}'
  - entity_id: cover.exemple_03
    friendly_name: Volet roulant_SE Cuisine
    state: open
    attributes: '{"current_position": 70, "device_class": "shutter"}'
  - entity_id: cover.exemple_05
    friendly_name: Volet roulant_NW Chambre 2
    state: open
    attributes: '{"current_position": 100, "device_class": "shutter"}'
  # … 9 autres volets
error_message: ''
```

---

### Commutateurs (`switch`)

#### Ouvrir le Portail

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'switch', service: 'turn_on', entity_id: 'switch.exemple_01', service_data: ''}"
```

```yaml
success: true
result: '{"id": 18, "type": "result", "success": true, "result": {"context": {"id": "stu901"}}}'
error_message: ''
```

#### Ouvrir la Porte Garage

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'switch', service: 'turn_on', entity_id: 'switch.exemple_02', service_data: ''}"
```

#### Activer / désactiver le Cumulus

```bash
# Activer
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'switch', service: 'turn_on', entity_id: 'switch.exemple_03', service_data: ''}"

# Désactiver
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'switch', service: 'turn_off', entity_id: 'switch.exemple_03', service_data: ''}"
```

---

### Chauffage — mode fil pilote (`select`)

Modes disponibles : `Off` / `Confort` / `Eco` / `Hors gel`

#### Passer le Chauffage Bureau en mode Eco

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'select', service: 'select_option', \
    entity_id: 'select.exemple', \
    service_data: '{\"option\": \"Eco\"}'}"
```

```yaml
success: true
result: '{"id": 19, "type": "result", "success": true, "result": {"context": {"id": "vwx234"}}}'
error_message: ''
```

#### Mettre Chambre 1 en Confort

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'select', service: 'select_option', \
    entity_id: 'select.exemple', \
    service_data: '{\"option\": \"Confort\"}'}"
```

#### Hors gel pour toute la maison (Chambre 1, 2, Bureau, Atelier)

```bash
for entity in chauffage_chambre_1 chauffage_chambre_2 chauffage_bureau chauffage_atelier; do
  ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
    "{domain: 'select', service: 'select_option', entity_id: 'select.${entity}', service_data: '{\"option\": \"Hors gel\"}'}" 
done
```

> La payload YAML est sur une seule ligne pour que `${entity}` s'expande
> correctement dans la chaîne double-quotée du shell.

---

### Chauffage — clim / plancher chauffant (`climate`)

#### Régler la consigne de Chauffage Zone 3 à 21 °C

```bash
ros2 service call /ha_bridge/call_service qbo_ha_interfaces/srv/CallHaService \
  "{domain: 'climate', service: 'set_temperature', \
    entity_id: 'climate.exemple_01', \
    service_data: '{\"temperature\": 21.0}'}"
```

```yaml
success: true
result: '{"id": 20, "type": "result", "success": true, "result": {"context": {"id": "yza567"}}}'
error_message: ''
```

#### Lire la consigne et la température mesurée de Zone 3

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'climate.exemple_01'}"
```

```yaml
success: true
entity_state:
  entity_id: climate.exemple_01
  domain: climate
  friendly_name: Chauffage Zone 3
  state: heat
  attributes: '{"temperature": 21.0,
                "current_temperature": 19.5,
                "hvac_modes": ["off", "heat", "cool", "heat_cool"],
                "fan_mode": "auto",
                "friendly_name": "Équipement exemple"}'
  area_id: ''
error_message: ''
```

---

### Capteurs — météo et environnement (`sensor`)

#### Lire la température extérieure

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'sensor.exemple_01'}"
```

```yaml
success: true
entity_state:
  entity_id: sensor.exemple_01
  domain: sensor
  friendly_name: Température extérieure
  state: '18.4'
  attributes: '{"unit_of_measurement": "°C", "device_class": "temperature",
                "state_class": "measurement"}'
  area_id: ''
error_message: ''
```

#### Lire la luminosité extérieure (pilotage volets)

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'sensor.exemple_02'}"
```

```yaml
success: true
entity_state:
  entity_id: sensor.exemple_02
  state: '34500'
  attributes: '{"unit_of_measurement": "lx", "device_class": "illuminance",
                "state_class": "measurement"}'
```

#### Lire la température du Salon

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'sensor.exemple_03'}"
```

```yaml
success: true
entity_state:
  entity_id: sensor.exemple_03
  state: '20.1'
  attributes: '{"unit_of_measurement": "°C", "device_class": "temperature"}'
```

#### Lire tous les capteurs (température, énergie, eau…)

```bash
ros2 service call /ha_bridge/get_all_states qbo_ha_interfaces/srv/GetAllStates \
  "{domain_filter: 'sensor'}"
```

---

### Capteurs binaires — alarmes et sécurité (`binary_sensor`)

#### Vérifier l'état de l'alarme intrusion

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'binary_sensor.exemple_01'}"
```

Réponse si pas d'alarme :

```yaml
success: true
entity_state:
  entity_id: binary_sensor.exemple_01
  domain: binary_sensor
  friendly_name: Intrusion
  state: 'off'
  attributes: '{"device_class": "motion", "friendly_name": "Équipement exemple"}'
  area_id: ''
error_message: ''
```

Réponse si alarme déclenchée :

```yaml
success: true
entity_state:
  entity_id: binary_sensor.exemple_01
  domain: binary_sensor
  friendly_name: Intrusion
  state: 'on'
  attributes: '{"device_class": "motion", "friendly_name": "Équipement exemple"}'
  area_id: ''
error_message: ''
```

#### Vérifier si le portail est ouvert

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'binary_sensor.exemple_02'}"
```

```yaml
entity_state:
  entity_id: binary_sensor.exemple_02
  state: 'on'      # on = ouvert  (invert: true dans knx.yaml)
  attributes: '{"device_class": "opening"}'
```

#### Vérifier l'alarme gel (protection installation)

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'binary_sensor.exemple_03'}"
```

```yaml
entity_state:
  entity_id: binary_sensor.exemple_03
  state: 'off'
  attributes: '{"device_class": "cold", "friendly_name": "Équipement exemple"}'
```

---

### Cas d'erreur

#### Entité inconnue

```bash
ros2 service call /ha_bridge/get_entity_state qbo_ha_interfaces/srv/GetEntityState \
  "{entity_id: 'light.exemple_05'}"
```

```yaml
success: false
entity_state:
  entity_id: ''
  state: ''
error_message: "ENTITY_NOT_FOUND"
```

#### Home Assistant non joignable

```yaml
success: false
result: ''
error_message: 'NOT_READY'
```

#### Timeout HA (8 s sans réponse)

```yaml
success: false
result: ''
error_message: 'REQUEST_TIMEOUT'
```

---

## Intégration dans un nœud Qbo (Python)

Exemple minimal d'un nœud Qbo qui écoute un état et appelle un service :

```python
import rclpy
from rclpy.node import Node
from qbo_ha_interfaces.msg import EntityState
from qbo_ha_interfaces.srv import CallHaService


class QboDecisionNode(Node):
    def __init__(self):
        super().__init__("qbo_decision")
        self._sub = self.create_subscription(
            EntityState, "/ha_bridge/entity_state", self._on_state, 50
        )
        self._cli = self.create_client(CallHaService, "/ha_bridge/call_service")

    def _on_state(self, msg: EntityState) -> None:
        # Exemple : éteindre le salon quand la luminosité dépasse 50 000 lx
        if msg.entity_id == "sensor.exemple_02" and float(msg.state) > 50000:
            self._send_command("cover", "set_cover_position",
                               "cover.exemple_01", '{"position": 20}')

    def _send_command(self, domain, service, entity_id, service_data=""):
        req = CallHaService.Request()
        req.domain = domain
        req.service = service
        req.entity_id = entity_id
        req.service_data = service_data
        self._cli.call_async(req)  # fire-and-forget depuis un callback
```
