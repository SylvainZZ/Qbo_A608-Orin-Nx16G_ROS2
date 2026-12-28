# Construire le référentiel Home Intent

Le langage de Qbo décrit des demandes, puis les relie à des objets connus.
Le référentiel privé ne doit contenir ni identifiants de connexion ni jeton
Home Assistant ; ceux du bridge restent dans sa propre configuration privée.
HA reste la source de vérité pour les états et les mesures. Les YAML locaux
ne constituent ni un inventaire de l'état réel ni une autorisation d'écriture.

## Emplacement et rôle

```text
~/qbo_private/home_intent/  (0700)
  config/
    actions.yaml
    areas.yaml
    aliases.yaml
    capabilities.yaml
    safety.yaml
  knowledge/
    home_objects.yaml
    virtual_objects.yaml
  tests/
    *.yaml
```

| Fichier | Question à laquelle il répond |
| --- | --- |
| actions.yaml | Que souhaite faire ou connaître l'utilisateur ? |
| areas.yaml | Dans quelle zone ? Comment est-elle nommée ? |
| aliases.yaml | De quel type d'équipement ou de quel objet parle-t-il ? |
| home_objects.yaml | Quel est l'identifiant HA concret associé ? |
| capabilities.yaml | Cette classe accepte-t-elle cette action et cette valeur ? |
| safety.yaml | Cette demande nécessite-t-elle une confirmation ? |
| virtual_objects.yaml | Quels objets supplémentaires représentent réellement une entité HA ? |

Les fichiers `*.example.yaml` du dépôt sont des modèles génériques, jamais
les ressources de production. Pour une installation neuve, partir d'une copie
privée de ces modèles, puis renseigner les identifiants et règles autorisés.
Pour une installation existante, **ne pas remplacer les ressources privées**
par les exemples. Conserver les commentaires et réaliser une sauvegarde avant
toute modification. Les clés YAML répétées et les fusions YAML sont refusées.

Dans les exemples de cette page, les identifiants sont fictifs ;
aucun n'est un équipement réel.

## 1. Actions : séparer question et commande

```yaml
control:
  turn_on:
    verbs: [allume, allumer, active]
  set_brightness:
    verbs: [règle la luminosité, mets à]
  set_position:
    verbs: [positionne à, mets à]
query:
  read_temperature:
    verbs: [quelle température, combien de degrés]
  read_state:
    verbs: [quel état, est allumé, est fermé]
```

Les clés d'action sont des identifiants internes, pas des noms de services
HA. Le moteur connaît les lectures `read_state`, `read_temperature`,
`read_power`, `read_energy` et les contrôles `turn_on`, `turn_off`,
`open`, `close`, `stop`, `set_position`, `set_brightness`,
`set_temperature`, `set_color`, `select_option`.

Les expressions en français sont normalisées par le moteur (accents, casse,
apostrophes). Un verbe partagé par deux contrôles peut être départagé à
partir d'une classe ou d'un équipement explicite. Ne jamais partager
une expression exacte entre une lecture et une action de contrôle.
Les champs historiques `targets` et `parameters` de ce fichier ont une
valeur documentaire ; ils ne déterminent pas seuls la capacité ni la sécurité.
Une modification du dictionnaire nécessite des scénarios de test pour vérifier
les cas positifs et les ambiguïtés.

## 2. Zones : identifiants stables et langage naturel

```yaml
areas:
  zone_exemple:
    aliases: [pièce exemple, local exemple]
```

L'identifiant de zone doit être celui repris par `home_objects.yaml`.
Les alias sont des expressions de langue naturelle, pas des chemins ni
des identifiants techniques HA. Plusieurs zones candidates sans autre
critère conduisent à une clarification. D'autres champs descriptifs
peuvent servir à l'opérateur, mais B3 utilise l'identifiant et les alias.

## 3. Alias : classe générique ou cible précise

```yaml
devices:
  eclairage:
    device_class: light
    aliases: [lampe, lumière]
  luminaire_exemple:
    device_class: light
    entity_id: light.example
    aliases: [lampe de démonstration]
sensors:
  thermometre_exemple:
    entity_id: sensor.example_temperature
    aliases: [thermomètre]
```

Un alias générique décrit une classe et laisse le résolveur déterminer
l'objet à partir de la zone. Un alias direct pointe vers un identifiant
HA qui doit exister dans les connaissances privées. Les deux critères,
quand ils sont présents, doivent être cohérents. Les alias identiques
entre plusieurs objets ne doivent jamais sélectionner arbitrairement un
objet. La liste des classes reconnues comprend `light`, `switch`, `cover`,
`climate`, `select`, `binary_sensor`, `sensor`, `temperature`, `power`,
`energy` et `battery`. Les dernières classes de mesure correspondent
au domaine HA `sensor`.

## 4. Connaissances : un objet, une entité HA concrète

```yaml
objects:
  - entity_id: light.example
    device_class: light
    area: zone_exemple
    label: lampe de démonstration
    aliases: [lampe exemple]
  - entity_id: sensor.example_temperature
    device_class: temperature
    area: zone_exemple
    label: température de démonstration
    aliases: [thermomètre exemple]
```

Chaque `entity_id` doit être unique, respecter le format HA et avoir
un domaine compatible avec la classe. L'aire doit être connue si elle
n'est pas vide. Le label est utilisé dans les formulations locales ; il
ne doit pas être publié dans des journaux partagés. Une température doit
être identifiée par la classe sémantique `temperature` et non par un
`sensor` générique si elle est destinée à `read_temperature`.

Pour les objets virtuels, le schéma B3 exige également un identifiant
d'entité HA concret. Un groupe ou une mesure composite sans identifiant
ne peut pas être exécuté par le moteur actuel. Conserver ces définitions
dans une archive privée en attente de qualification ; le fichier actif
peut alors être `virtual_objects: []`. Ne pas inventer d'identifiants
et ne pas rediriger automatiquement une demande vers plusieurs équipements.

## 5. Capacités : limites déclarées

```yaml
capabilities:
  light:
    actions: [turn_on, turn_off, set_brightness, read_state]
    supports_dimmer: true
    brightness_range: [0, 100]
  cover:
    actions: [open, close, stop, set_position, read_state]
    position_range: [0, 100]
  climate:
    actions: [set_temperature, read_state]
    temperature_range: [5, 30]
  select:
    actions: [select_option, read_state]
    options: ["Off", Eco, Confort]
  sensor:
    actions: []
    read_only: true
```

Les clés `actions`, `supports_dimmer`, `read_only`, les plages et les
options sont des contraintes. Pour `set_color`, une liste `colors`
de noms canoniques HA est indispensable ; ne pas inventer ces noms.
Pour les modes, les chaînes doivent correspondre aux valeurs HA.
En YAML, écrire `"Off"` et `"On"` entre guillemets : sinon PyYAML peut
les lire comme des booléens. Les unités canoniques sont `%` pour
luminosité/position et `°C` pour la consigne.

Les capacités sont décrites par classe, elles ne prouvent pas qu'un
équipement particulier sait réellement exécuter chaque commande.
Avant une écriture, la cohérence avec les capacités HA et les droits
du bridge devra être vérifiée. Aucune écriture n'est autorisée à ce stade.

## 6. Sécurité : règles de confirmation

```yaml
risk_levels:
  0:
    requires_confirmation: false
  2:
    requires_confirmation: true
rules:
  - id: confirmation_ouverture_exemple
    entity_id: cover.example
    action: open
    risk_level: 2
    warning: "Confirmez-vous cette demande ?"
  - id: confirmation_consigne_exemple
    domain: climate
    action: set_temperature
    condition:
      parameter: temperature
      operator: ">"
      value: 25
    risk_level: 2
    warning: "Confirmez-vous cette consigne ?"
```

Les niveaux 0 à 255 sont déclarés dans `risk_levels` ; le niveau 0 doit
être présent. `requires_confirmation` est toujours un booléen. Une règle
peut préciser `entity_id`, `domain`, `action` ou une condition numérique
sur `position`, `brightness_pct` ou `temperature`. Le domaine est celui
de HA, non une classe de mesure. Chaque critère absent ne restreint pas
la règle ; les conditions non évaluables restent conservatrices.
Le moteur évalue toutes les règles applicables ; une règle requérant
confirmation prime sur une règle qui ne la requiert pas. Les opérateurs
acceptés sont `>`, `>=`, `<`, `<=`, `==`, `!=`.

Le champ facultatif `id` identifie une règle pour sa maintenance. Il
doit être une chaîne imprimable non vide, sans espaces périphériques,
de 128 caractères au maximum, unique dans le fichier (comparaison
insensible à la casse). C'est uniquement une métadonnée : elle ne
change ni le risque ni la confirmation, et n'est pas encore publiée
dans les diagnostics. Les champs inconnus restent refusés. Les anciens
identifiants de règle sont donc conservés lors de la migration B3.1.

Cette couche ne constitue pas un contrôle d'accès complet : le bridge
doit aussi refuser les commandes non autorisées, et l'envoi ne vaut pas
preuve de réalisation. Portails, garages, alarmes, serrures et autres
équipements sensibles restent hors de la qualification de commande.

## 7. Validation hors ligne

Depuis `~/qbo_ws/src`, sans lancer ROS ni Home Assistant :

```bash
python3 -B qbo_home_intent/scripts/probe_b3.py --private-check
```

Si le résultat échoue, l'analyse détaillée donne les lignes concernées
sans afficher le contenu :

```bash
python3 -B qbo_home_intent/scripts/probe_b3_private_detail.py
python3 -B qbo_home_intent/scripts/probe_b3_private_migration.py --dry-run
```

Le mode dry-run simule en mémoire un référentiel corrigé ; il ne valide
pas le référentiel réellement installé et n'écrit aucun fichier. Le
mode apply exige le token exact de ce dry-run, sauvegarde les sept
fichiers dans un dossier privé et vérifie la migration. Ne pas lancer
l'application tant que les corrections et les anomalies restantes
n'ont pas été approuvées. Voir le [protocole B3.1](audit_home_assistant_b3.md).
Une fois les corrections autorisées et appliquées localement, relancer
le préflight strict et les scénarios privés.
Ne partager que les codes et décomptes.

La prochaine qualification des données HA (B4) vérifiera états,
horodatages, unités et formulations, et non uniquement les structures YAML.
