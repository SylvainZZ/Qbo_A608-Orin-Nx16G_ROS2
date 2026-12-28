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

## B4.1 validation opérateur et passage aux suites YAML

Sur `e54a959`, l'opérateur a confirmé la résolution de l'entité choisie
et la concordance de l'état lu avec Home Assistant. Un autre énoncé
naturel a cependant été refusé et Ctrl-C a provoqué une trace
KeyboardInterrupt. L'analyse a reproduit la différence entre les
élisions typographiées et les anciennes formes YAML séparées par une
espace (par exemple `l'état` et `l etat`). Le normaliseur les rapproche
sans réécrire les fichiers privés et sans transformer les identifiants
HA. Une autre ambiguïté éventuelle doit toujours être traitée comme telle.
`main.py` traite KeyboardInterrupt/ExternalShutdownException comme des
arrêts normaux, ferme l'exécuteur puis le nœud et le contexte ROS. Les
autres exceptions ne sont pas assimilées à un arrêt normal.

On abandonne la multiplication des essais interactifs par domaine.
Le runner YAML historique devient l'outil commun, réutilisant les suites
`tests: [{text, expected}, ...]` déjà présentes dans le répertoire privé.
Les scénarios sont validés avant tout appel ROS ; les clés dupliquées et
attentes inconnues/vides sont refusées. Les résultats par défaut ne
contiennent ni nom de fichier privé, ni phrase, ni identifiant ou valeur.
Les détails peuvent être consultés localement (`--local-details`), sans
les partager. Les paramètres attendus sont comparés intégralement si le
champ est présent (même un mapping vide). Chaque demande est indépendante,
sans contexte conversationnel partagé.

Depuis un environnement ROS chargé, après recompilation de qbo_home_intent :

```bash
ros2 run qbo_home_intent runner_tests
```

Tous les YAML de `~/qbo_private/home_intent/tests/` sont testés via
`/home_intent/parse` avec resolve=true, execute=false. Même les intentions
de contrôle sont seulement analysées. Le bridge n'est pas nécessaire.
Un seul fichier peut être sélectionné en argument. Les anciens scénarios
peuvent rester inchangés, sauf correction d'attentes historiquement
incomplètes ou erronées signalées par le rapport.

Pour une lecture réelle, ajouter **uniquement à un scénario de lecture
choisi** une clé `read` à côté de `text` et `expected` (cf.
[scénarios génériques](../test/scenarios.example.yaml)) :

```yaml
tests:
  - text: "Quel est l'état de la lampe de démonstration ?"
    expected:
      intent_type: query
      status: resolved
      action: read_state
      device_class: light
      entity_id: light.example
      parameters: {}
      confirmation_required: false
    read:
      success: true
      codes: [HA_LIGHT_ON, HA_LIGHT_OFF]
```

L'identifiant fictif doit être remplacé dans le fichier privé par
l'attente indépendante de l'opérateur ; aucune saisie interactive. Les
deux codes signifient qu'un état valide on ou off suffit au test,
pas que la valeur réelle est connue d'avance. Pour tester une abstention
délibérée, un scénario peut attendre `success: false` et un code d'échec
autorisé (p. ex. STATE_UNKNOWN). Une vérification indépendante de la valeur
affichée dans HA reste utile ; le runner vérifie le contrat de réponse,
pas l'état physique de l'équipement.

Avec bridge READY et accord opérateur :

```bash
ros2 run qbo_home_intent runner_tests --read-only
```

Ce mode parcourt les mêmes suites ; les seuls appels execute sont ceux
dont la clé read est déclarée et dont la résolution correspond aux
attentes query/resolved/action/classe/ID, sans paramètre ni confirmation.
Il vérifie le résultat, la cible, la formulation lumineuse et le code.
Aucun contrôle réel, aucune confirmation, aucun réessai. Un timeout ROS
interrompt la suite. Les cas non marqués restent parse-only. Toute
absence de scénario read en mode read-only est un échec explicite.
`--live` (ancien mode vocal) reste interdit.

La limitation B4.1 aux lectures réelles de lumières reste en place ;
l'étape suivante étendra les contrats de lecture aux autres familles,
sans multiplier les probes interactifs. Les scénarios YAML pourront
les couvrir dans le même runner. Pas de modification de données privées.

Non-régression locale avec doubles ROS : B4 RUNNER 24/24,
B1 28/28, B3 56/56, B4 LIGHT 20/20. Les tests de données privées
fictives restent conformes. La compilation Humble et l'arrêt réel sur
Qbo restent à vérifier.
