# B4.1 — Lecture de l'état d'un éclairage (premier essai C)

Prérequis validés sur Qbo : B1 28/28, B2 35/35, B3 56/56 et
référentiel privé B3 9/9 (validation opérateur au commit 08ed4c0).
Le bridge réel a déjà été observé READY et a exporté un inventaire récent
en lecture seule. La qualification de bout en bout commence avec un seul
éclairage déclaré dans les fichiers privés.

## Contrat de lecture

`/home_intent/parse` (resolve, sans execute) doit produire une intention
QUERY, RESOLVED, read_state, device_class=light, sans paramètre ni
confirmation. L'identifiant de l'éclairage provient de la résolution
de cette unique question et est affiché localement pour contrôle opérateur. `/home_intent/execute` recalcule et valide cette intention
selon B1/B3. HomeExecutor envoie une seule demande
`/ha_bridge/get_entity_state`, sans réessai ni repli sur un export.
Le bridge B2 interroge HA sur la session READY et vérifie son identité.
L'exécuteur contrôle aussi l'identité et le domaine de l'entité retournée.

| État HA | Résultat | Formulation |
|---|---|---|
| on | SUCCESS / HA_LIGHT_ON | D'après Home Assistant, la lumière est allumée. |
| off | SUCCESS / HA_LIGHT_OFF | D'après Home Assistant, la lumière est éteinte. |
| unknown | FAILED / STATE_UNKNOWN | Home Assistant ne connaît pas l'état de cette lumière. |
| unavailable | FAILED / STATE_UNAVAILABLE | Cette lumière est actuellement indisponible dans Home Assistant. |
| autre, vide | FAILED / STATE_INVALID | Je n'ai pas reçu d'état valide pour cette lumière. |

Perte de connexion, session remplacée, entité absente, réponse
incohérente, timeout ou erreur interne : échec explicite, jamais
une affirmation d'état. Le délai local est de 2 s pour découvrir
le service et de 15 s pour sa réponse ; un dépassement ne déclenche
aucun réessai. Les codes techniques publics sont filtrés ; aucun
message d'erreur arbitraire du bridge ni attribut HA n'est recopié
dans la formulation. `affected_entities` reste vide.

Une interrogation à la demande ne prouve pas l'actualité physique
du retour KNX ou d'un équipement : `EntityState.stamp` correspond
à l'horodatage de conversion ROS, pas au dernier changement HA.
La formulation attribue donc l'information à HA. La qualité et
l'ancienneté des mesures, les unités, les autres familles de lecture
et le référentiel de formulations personnalisables seront traités
progressivement. Jusqu'à leur qualification, HOME INTENT refuse leurs
lectures réelles avec READ_NOT_QUALIFIED ; analyse/résolution/dry-run
restent possibles. Les services de lecture du bridge restent disponibles.
Aucune écriture HA ni activation SBE, AIML, Listen ou TTS n'est ajoutée.

## Probe versionné

Sur Qbo, après reconstruction de qbo_home_intent (messages inchangés)
et chargement de l'environnement ROS :

```bash
cd ~/qbo_ws/src
python3 -B qbo_home_intent/scripts/probe_b4_light.py
```

Attendu : `B4 LIGHT PASS: 20/20`. Hors ligne par défaut : données
fictives, doubles de service, aucun nœud ROS actif, réseau ou fichier
privé de la maison. `--stub-ros` emploie des doubles d'interfaces
Python sur un hôte sans ROS ; ne remplace pas l'essai sur Qbo.

Ensuite, avec accord de l'opérateur et un seul bridge réel déjà READY
(sinon le démarrer explicitement), lancer Home Intent :

```bash
ros2 launch qbo_home_intent home_intent.launch.py
```

Puis, dans un autre terminal :

```bash
cd ~/qbo_ws/src
python3 -B qbo_home_intent/scripts/probe_b4_light.py --live-light
```

Saisir une seule question naturelle au clavier, par exemple « Quel est
l'état de l'éclairage du salon ? » en utilisant un alias déclaré.
Il n'est pas nécessaire de connaître l'identifiant HA. Le probe s'arrête
avant toute exécution si la demande n'est pas une lecture résolue et
non ambiguë d'un éclairage. L'identifiant résolu est affiché localement
pour que l'opérateur vérifie la cible ; il n'est pas à partager. Il
n'envoie qu'une seule requête execute après validation de la demande
d'information et contrôle la même cible dans le résultat. PASS si la
réponse et son code on/off concordent, sans entités affectées ; STOP
avec un code générique si ambiguïté, erreur ou état non exploitable.
L'opérateur compare la réponse avec l'état déjà visible dans HA,
sans modifier l'équipement. Le texte saisi et l'ID résolu restent locaux ; ne partager que
les lignes PARSE/B4 et la formulation générique. Aucun changement de configuration privée nécessaire.

Validation locale (doubles ROS) : B4.1 20/20, B1 28/28, B3 56/56 ;
11 tests de données privées fictives OK. Compilation sans erreur et probe B4.1 20/20 sur les interfaces ROS
installées confirmés par l'opérateur au commit 92e5759. Simplification
du probe ensuite : une seule question, sans ID à saisir. La lecture
réelle reste à confirmer ; cette adaptation du script ne nécessite
pas de recompilation.
