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

## B4.2 — Qualification en lot des suites existantes (remplace le mode B4.1)

Les quatre suites historiques fournies par l'opérateur représentent
29 cas actifs : 8 questions, 10 contrôles nominaux, 5 ambiguïtés et
6 cas de sécurité. Les anciens commentaires LIVE ne constituent pas
une mesure du résultat physique : 4 SUCCESS, 7 FAILED et 4
NEEDS_CLARIFICATION sur 15 essais historiques commentés.

L'opérateur veut utiliser **le runner existant**, sans ressaisir les IDs,
réécrire ses tests ou lancer un probe interactif par domaine. Les 29 cas
chargent désormais sans changement de leur YAML. Compatibilités explicites :
`expected.warning` compare l'avertissement réellement retourné par le
nœud, même sans session ; `parameters.value` est traduit en `position`
uniquement pour set_position ; `device_class: sensor` est interprété comme
la classe générique du domaine sensor, sans effacer les classes spécialisées.
`note` reste documentaire. Les autres assertions demeurent exactes.
Tous les exemples et tests versionnés sont fictifs.

**Un seul essai, après compilation, bridge READY et Home Intent actif :**

```bash
ros2 run qbo_home_intent runner_tests --read-only
```

Le runner charge les suites dans le répertoire privé ou les fichiers
explicitement sélectionnés. Il appelle parse sans exécution, vérifie les
attentes, puis :

- Question positive résolue avec un ID attendu, ou une zone ET une classe
  attendues : un seul execute réel de lecture, sans retry, contrôle du
  résultat, de la cible et de son code. Les huit questions historiques ont
  déjà ces attentes indépendantes. La clé read est facultative ; elle
  permet de préciser un résultat ou un refus attendu. Aucun ID à ressaisir.
- Contrôle résolu et non soumis à confirmation : execute dry_run=true ;
  résultat SIMULATED obligatoire, aucune entité affectée.
- Clarification, rejet ou confirmation explicitement attendus : execute
  dry_run=true et contrôle du refus par la frontière d'exécution.
- Cas nominal non résolu ou attente divergente : FAIL, pas d'exécution
  réelle. Une intention positive du YAML sans champ status doit être
  résolue en mode chaîne complète, pas seulement classée.

Les lignes PASS/FAIL publiques sont anonymisées. `--local-details` affiche
les phrases, valeurs et réponses sur le robot, à ne pas partager.
`runner_tests` seul reste parse-only. L'ancien `--live` reste interdit.
Aucun service d'écriture HA n'est créé ou appelé ; l'exécuteur et le
bridge conservent leurs interlocks indépendants.

### Réponses de lecture

read_state couvre les états exacts de light, switch, binary_sensor, cover,
climate, select ainsi que les mesures de sensor et classes numériques.
Les actions read_temperature/power/energy gardent leurs contraintes
de classe. Analyse des états numériques finis et des unités HA
autorisées ; aucune conversion ni unité par défaut. Un capteur générique
sans unité peut fournir une valeur adimensionnelle. Pour une classe
spécialisée, unité requise ; une classe HA contradictoire, des attributs
invalides, une unité inconnue ou un état non valide produisent un échec.
Un select doit annoncer une option figurant exactement dans le catalogue
HA. Les états unknown/unavailable restent des abstentions. Un état
binaire actif ne signifie pas automatiquement ouvert ou fermé.
Toutes les formulations attribuent explicitement la donnée à HA. La
fraîcheur physique du retour des équipements reste à qualifier ; le
bridge ne réutilise pas d'export local.

Adaptation ciblée des questions historiques : formes interrogatives de
température rapprochées des lectures déclarées, wrapper interrogatif
distinct d'une seconde action, question générique avec alias direct
connu et type de mesure déterminé par l'objet. Aux questions d'état
d'une zone avec une prédication allumé/éteint, seule une lumière
univoque est proposée par résolution. Aucun élargissement de commande :
les contrôles de groupe, les cibles ambiguës et les incohérences entre
action et domaine continuent à être refusés, même si d'anciens tests
les attendaient comme résolus. Il faut examiner les écarts et non
modifier les résultats attendus pour obtenir artificiellement 29/29.

Validation locale : chargement des 29 scénarios historiques sans
écriture ni HA ; B4 RUNNER 34/34 (dont un lot mixte vérifiant lecture
réelle simulée, dry-run, confirmation et clarification), B1 28/28,
B3 56/56, B4 LIGHT 20/20, 11 tests de ressources fictives. Les états HA
de ce test sont simulés : la qualification réelle des 29 cas et des
éventuels écarts du référentiel actuel reste à effectuer sur Qbo.

## B4.3 — Diagnostic des écarts sur le référentiel privé actuel

Premier retour Qbo au commit ce0dab2 : 8/29 cas conformes en chaîne complète,
dont 1/8 lectures réelles (une seule tentative, réussie). Les 21 autres cas
ont échoué en amont de l'exécution, sans nouvelle lecture HA ni commande.
Les deux refus de commandes groupées sont attendus par la politique B1,
mais en écart avec les anciennes attentes. Une cible différente de celle
attendue et des ambigüités historiques résolues doivent être examinées
avant toute correction de grammaire.

Ajout de `--diagnose` au runner existant. Ce mode utilise exactement les
méthodes de parsing, résolution, validation et construction du statut du
nœud de production avec un adaptateur local stateless. Il n'instancie
aucun nœud ROS, exécuteur, client HA ni client d'exécution. Les interfaces
ROS installées sont utilisées uniquement comme classes de messages.
Il ne change pas le moteur, ses règles, les protections ou les YAML.
Le référentiel privé actif est relu ; un résultat différent de celui du
nœud précédemment lancé peut signaler une configuration modifiée entre
les deux essais.

Après récupération du commit, depuis le dépôt sur Qbo :

```bash
source ~/qbo_ws/install/setup.bash
cd ~/qbo_ws/src
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B -m qbo_home_intent.runner_tests --diagnose
```

Cette commande utilise le runner du dépôt et les interfaces ROS déjà
installées, sans compilation ni démarrage de Home Intent ou HA. Après
compilation habituelle, la forme équivalente est
`ros2 run qbo_home_intent runner_tests --diagnose`. Même sélection de
suites YAML et même ordre que le runner standard.

Pour chaque scénario, MATCH signifie que les attentes de parsing et de
résolution correspondent (y compris statut implicitement RESOLVED pour
un cas nominal). GAP précise les champs divergents, code stable et
étape PARSE / RESOLVE / EXPECTATION. Les cas concordants sont résumés ;
les écarts détaillent :

- `lex` : nombre de correspondances du dictionnaire avant les décisions
  du parseur ; verbes connus, cibles directes, classes génériques, zones et
  indices d'alias archivés. Une correspondance lexicale brute ne suffit
  pas à conclure à une résolution.
- `parsed` et `result` : famille, action, classe, présence d'une zone/ID,
  statut, slot manquant, confirmation et niveau de risque seulement
  lorsqu'il a été évalué. Aucune valeur ni phrase n'est affichée.
- `filters independent/cumulative` : critère effectivement transmis
  au résolveur, nombre de candidats indépendamment puis après
  intersection successive, et nombre final. SKIPPED signifie qu'aucune
  résolution n'a été tentée. Un domaine seul est compté comme une
  statistique d'inventaire, jamais comme une cible.
- `expected_id` : présence dans l'inventaire privé, nombre d'alias directs
  actifs associés, archive parmi les sauvegardes B3, relation entre
  alias reconnu/ID parsé/ID résolu et ID attendu ; classe de l'objet,
  zone assignée ou pas et relation avec la zone parsée. Les critères
  attendus ont leur propre comptage indépendant (`expected_candidates`).
  Ils ne sont jamais injectés dans le parseur ni utilisés pour l'aider
  à choisir une cible. Une archive manquante ou partielle ne prouve
  pas l'absence de l'alias.

Le rapport ne contient jamais de phrase utilisateur, ID, nom de zone,
nom de fichier privé, avertissement ni valeur mesurée. Il est donc
partageable tel quel. Aucun accès à une capture HA ni à HA réel ; une
absence d'objet dans le référentiel n'établit pas son absence de HA.
`--diagnose` est incompatible avec `--read-only`, `--live` et
`--local-details`. COMPLETE signifie que tous les scénarios ont été
diagnostiqués, même avec des écarts ; ce n'est pas une qualification
fonctionnelle. Une erreur interne ou un audit incomplet retourne un
code d'échec. Ne pas modifier automatiquement les attentes ou les
alias pour augmenter le score.

Les méthodes de production sont conservées sans changement ; seul le
runner de test comporte le nouvel adaptateur. Tests fictifs : B4 RUNNER
41/41, dont 7 nouveaux tests de diagnostic (zone non assignée, cible
erronée, archive, intersection du domaine, absence d'exécuteur, mode
incompatible et audit incomplet), B1 28/28, B3 56/56, B4 LIGHT 20/20 et
11 tests de ressources. Les 29 cas privés attendent leur diagnostic
sur le robot.

## B4.4A — Préparer les compléments du référentiel privé

Retour Qbo de B4.3 (3e1ca66) : 29/29 scénarios diagnostiqués, 8
conformes et 21 écarts. Parmi eux, six écarts primaires concernent le
référentiel (S02/T003, T005, T006 et S03/T001, T003, T004). Les
autres concernent des attentes historiques, les alias archivés, la
grammaire, la clarification et la distinction commande/retour d'état.
Ils sont différés : aucune modification des attentes ni de la politique
de sécurité dans cette étape.

L'option `--reference-plan` du runner existant opère exclusivement en
local, à partir des mêmes suites et de
`~/qbo_private/home_intent/knowledge/ha_entities.json`. Elle exige le
précontrôle privé 9/9 et un export horodaté de moins de 24 h. Le lecteur
JSON strict des outils B3 est désormais partagé ; la couverture de
l'export ne peut pas être garantie et aucun état actuel n'est déduit.

```bash
cd ~/qbo_ws/src
source ~/qbo_ws/install/setup.bash
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B -m qbo_home_intent.runner_tests --reference-plan
```

Pas de compilation nécessaire avec les interfaces ROS déjà installées ;
pas de nœud ROS, de connexion HA, de service d'exécution ou d'écriture
de fichier. Si l'export est ancien, le renouveler une seule fois
avec l'outil d'inventaire existant, en lecture seule, lorsque le bridge
est disponible. Ne pas partager les états bruts.

- Seuls les échecs de résolution de cas positifs avec une action
  reconnue et compatible sont examinés pour les classes light, cover,
  temperature et climate. Les cas sensibles, confirmations attendues,
  divergences d'action, alias archivés, cibles en conflit et grammaire
  sont traités séparément. Un ID attendu ou directement reconnu ne peut
  pas être remplacé par un autre.
- Les groupes Gxx rassemblent uniquement des scénarios aux mêmes
  critères et résultats de candidature. EXACT signifie qu'un ID précis
  est déjà connu ; OPERATOR_CHOICE signifie que l'opérateur doit choisir
  lui-même. Aucune correspondance par ressemblance de nom, aucun
  import de masse. La zone connue du YAML n'est pas une preuve de
  localisation physique.
- ZONE_ASSIGN_REVIEW : objet existant sans zone ; ADD_OBJECT_REVIEW :
  objet absent du référentiel mais présent dans l'export avec les
  métadonnées compatibles. CHOOSE_ZONE : aucune zone explicite.
  COVER_TYPE_REVIEW : type du volet non vérifié, confirmation
  manuelle indispensable. Un cover HA de type garage, gate ou door
  est exclu. Une règle de confirmation active exclut la candidature de
  cette étape. L'état enregistré doit être exploitable ; une
  température exige une classe et une unité déclarées compatibles.
  Les conflits de zone/classification et absences d'export sont
  dénombrés, jamais corrigés automatiquement.
- Le rapport par défaut reste partageable (cas, groupes, classes,
  décomptes, codes et REVIEW_ID). Pour identifier les candidats sur Qbo
  seulement, la même commande accepte `--local-details` : les lignes
  LOCAL contiennent ID, label et zone privés, plus un repère Gxx/Cxxx.
  Ne partager que le rapport anonymisé et éventuellement ces repères
  de sélection, sans les lignes LOCAL. REVIEW_ID identifie les groupes
  et la correspondance des repères de ce plan ; ce n'est pas un jeton
  d'application ou d'autorisation.
- COMPLETE signifie que l'analyse du plan est terminée, pas que les
  29 tests sont qualifiés ni qu'une entité est réellement disponible.
  Aucune modification du référentiel à ce stade. Une application
  ultérieure devra être explicitement validée, vérifier de nouveau
  les choix exacts et les données de départ, sauvegarder les originaux
  et préserver le contrôle 9/9. Ne pas modifier les alias ou ajouter
  des droits d'action pour obtenir un score artificiel.

Tests locaux fictifs : B4 RUNNER 48/48 (7 nouveaux cas dont plan
anonymisé/local, regroupement, zones contradictoires, archive,
couverture sensible, confirmation et export périmé, absence de ROS) ;
B1 28/28, B3 56/56, B4 LIGHT 20/20, inventaire B3 14/14,
réconciliation B3 13/13, ressources 11/11. L'analyse des références
réelles reste à réaliser sur Qbo. AIML V2, qbo_social, bringup et les
protections d'exécution n'ont pas été modifiés.

### Sélection de la capture B3.1 récente

Le premier essai B4.4A sur Qbo a relu `ha_entities.json`, l'ancien
export historique (âge annoncé 2729 h). En B3.1, la capture fraîche
avait été enregistrée sous un nom distinct et sélectionnée avec
`--snapshot`. Le runner accepte désormais le même paramètre :

```bash
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B -m qbo_home_intent.runner_tests \
    --reference-plan --snapshot "$SNAPSHOT"
```

Utiliser le nom exact du JSON validé lors de B3.1 (pas son chemin).
Sans argument, le fichier historique par défaut reste
`ha_entities.json`. Le rapport indique DEFAULT ou SELECTED, sans
divulguer le nom privé. Aucune sélection automatique du fichier le
plus récent : un export filtré pourrait être choisi par erreur.
Le seuil de 24 h et l'accès en lecture seule restent inchangés.
Deux tests supplémentaires vérifient la sélection explicite d'une
capture fraîche malgré un défaut périmé et le refus des chemins ou
options incompatibles : B4 RUNNER 50/50.

### B4.4A — Dry-run des sélections opérateur

Le script `scripts/migrate_reference_plan.py` reprend le calcul des
groupes du runner, la capture privée contrôlée et les repères sélectionnés
localement. Il ne contient aucun identifiant, zone ou sélection réelle.
Il accepte plusieurs candidats d'un même groupe : ils restent des
objets distincts, jamais un groupe HA implicite. Un doublon d'entité
entre deux choix, un candidat exclu ou un conflit de zone arrête le
plan. Une climatisation sans zone connue reste non assignée (un
système de chauffage peut desservir plusieurs pièces) ; aucun nom
de pièce n'est inventé. Un type d'ouvrant à revoir est explicitement
signalé et ne vaut pas une autorisation de commande.

Exemple fictif, depuis le dépôt, avec les interfaces ROS déjà sourcées :

```bash
python3 -B qbo_home_intent/scripts/migrate_reference_plan.py --dry-run \
  --snapshot "$SNAPSHOT" --select G01/C001 G02/C003 --local-details
```

La commande ne montre que les candidats choisis avec leurs IDs et
zones dans les lignes LOCAL, à ne pas partager. Le REVIEW_ID peut
être vérifié explicitement avec `--expect-review` s'il a été conservé.
Sinon l'opérateur doit vérifier ces lignes privées avant toute
application. Les propositions d'ajout ou d'affectation de zone
portent seulement sur home_objects.yaml, avec conservation du texte
et des commentaires hors des zones ajoutées/remplacées. Les autres
YAML, alias, capacités, sécurité et tests ne changent pas.

Les références candidates sont contrôlées à 9/9 puis les mêmes
scénarios YAML sont rejoués en mémoire. GAINED/LOST désignent les
cas dont la conformité de parsing change, pas des lectures HA ni
des actions réalisées. Deux équipements dans une même zone peuvent
légitimement nécessiter une clarification : ne pas masquer les
ambiguïtés historiques pour augmenter le score. PROPOSAL_ID identifie
la proposition, les YAML, la capture et les choix ; aucune
écriture ni sauvegarde n'est créée en dry-run. L'application
ultérieure devra contrôler de nouveau les sources, préserver les
originaux dans une sauvegarde privée et être validée par l'opérateur.

Tests locaux B4 RUNNER 54/54 : ajout, affectation de zone, plusieurs
candidats conservés, climatisations sans zone inventée, conflit de
choix, archives, rejeu et contrôle des fichiers inchangés.

### Perspective : référentiel topologique externe (BMML/KNX)

Un catalogue de bâtiment privé peut compléter la connaissance de Qbo
avec zones, relations de voisinage, équipements et distinctions
commande/retour d'état. Ce catalogue ne constitue ni une preuve de
correspondance avec un entity_id HA, ni une source d'état actuelle,
ni une politique de sécurité. Le rapprochement devra être explicite
et validé (registre HA, association KNX/objet, rôle de l'information),
sans accès KNX direct depuis Qbo et sans import de masse. Les noms de
pièces, adresses de groupe, topologie et paramètres privés restent
hors du dépôt. Le BMML est une source partielle KNX ; les autres
intégrations restent représentées par HA. Le moteur Home Intent
demeure indépendant de MariaLite ; qbo_social orchestrera la
conversation et la décision à terme.

### B4.4A — Une zone n'est pas un alias d'équipement

Le dry-run avec plusieurs équipements révèle qu'un libellé HA peut
être identique au nom ou à un alias de zone. L'utiliser comme alias
implicite d'un appareil détourne alors une question de mesure ou une
commande concernant une autre classe ; un PASS obtenu par cette
sélection accidentelle ne qualifie pas la compréhension.

Correction générique dans SlotExtractor : un libellé d'affichage
qui correspond exactement, après normalisation, à un alias de zone
reste un libellé et n'entre pas dans l'index implicite des cibles.
Les autres libellés et les alias explicites distincts restent utilisables.
Une occurrence de cible explicite située entièrement dans une
occurrence de zone ne peut pas suffire à déterminer une cible
concrète : sans autre indice indépendant, clarification plutôt
que choix arbitraire. Une cible ou classe distincte de la zone
continue à être traitée normalement. Les identifiants HA, libellés
d'origine et YAML privés ne sont pas renommés.

Les questions historiques restent légitimes et ne sont pas effacées :
une demande concernant tous les éclairages d'une zone pourra à terme
obtenir une synthèse de leurs états sans les confondre avec un seul
équipement. L'étape actuelle reste à cible unique et, si plusieurs
objets sont possibles, s'abstient ou clarifie. Aucun changement de
droits ni d'appel HA. Les tests fictifs B4 RUNNER passent à 57/57,
dont trois régressions dédiées (mesure/ouvrant dans une zone portant
aussi un libellé d'éclairage, absence de choix implicite parmi deux
lumières, alias explicite recouvrant la zone). B1 et B3 inchangés.

Le dry-run de migration doit être rejoué avec le nouveau moteur :
vérifier les repères et les valeurs LOCAL sélectionnées avant
d'autoriser une future application avec sauvegarde. Des cas
historiques encore en écart ne justifient pas de modifier leur
formulation sans analyse fonctionnelle.

### Perspective : associer plusieurs sources de connaissance

Le bridge dispose déjà de méthodes de lecture des registres HA des
entités, zones et étages dans HAClient/HAWebSocket. Cependant
`_raw_to_entity_state` initialise actuellement `area_id` à une
chaîne vide ; l'export des états ne peut donc pas refléter
l'organisation des pièces de HA. Une prochaine étape en lecture seule
devra qualifier les registres nécessaires, les associations
entité/appareil/zone et les cas non assignés, avec données fictives
et respect de l'allowlist WebSocket. Aucune découverte de commande
ne doit être transformée en permission.

Proposition de séparation logique (schemas à valider avant
implémentation, pas de nouveau fichier privé obligatoire à ce stade) :

- HA : inventaire exact, topologie des entités et états actuels.
- BMML optionnel : zones, voisinage, participants KNX, rôle
  commande/retour, groupe de régulation physique ou logique.
  Ne pas inventer d'association HA d'après une simple ressemblance.
- Connaissance Home Intent : objets et alias conversationnels
  validés, liens de composition (pièce / zone fonctionnelle /
  groupe / mesure / actionneur / retour), règles métier explicites.
  Les groupes de régulation peuvent desservir plusieurs pièces ;
  le modèle à une seule zone par objet reste insuffisant pour eux.
- Politique indépendante : capacités et safety validées par
  l'opérateur, refus par défaut, confirmation et contrôle au bridge.
  Les registres ou le catalogue ne sont pas des autorisations.
- Qbo Social : orchestration exclusive et demandes de précision,
  récupération des résultats et verbalisation de faits vérifiés.

La connaissance professionnelle est recueillie progressivement sous
forme de fiches métier : fonction physique, type de mesure et unité,
rôle de la commande et du retour, portée (individuelle/collective),
conditions de validité, limites, refus et cas de clarification. Une
fiche se traduit ensuite en données privées déclaratives, règles
validées, réponses naturelles et tests positifs/négatifs sur données
fictives. Elle ne modifie pas automatiquement les politiques ni
n'active une commande réelle.

### B4.4A — Application sécurisée du plan sélectionné

Le script de migration accepte maintenant `--apply --expect-plan`.
La sélection reste locale et explicitement autorisée par le
PROPOSAL_ID complet du dry-run **avec le moteur corrigé**. Le jeton
v2 lie les sept YAML sources, la capture sélectionnée, les tests,
les archives d'alias, les choix exacts, la proposition et les
résultats du rejeu. Toute divergence impose un nouveau dry-run ;
la capture doit toujours être récente. Les valeurs privées ne
sont pas imprimées par défaut.

Le profil de régulation est une condition d'intégration :
le simple domaine climate ne prouve pas qu'une consigne est
pilotable. Les nouveaux climate sont donc différés du référentiel
actif jusqu'à qualification par profil métier. De même, un
ouvrant dont le type ordinaire n'a pas été vérifié ne peut pas
être intégré via ce mode. Le dry-run signale ces blocages par
APPLY_ELIGIBLE: NO et l'application les refuse même avec un
jeton correct. Les entités différées restent disponibles dans
l'inventaire HA privé ; elles ne sont ni supprimées de HA ni
ajoutées à des permissions.

Exemple fictif, avec les mêmes choix dans les deux commandes :

```bash
SELECTION=(G01/C001 G03/C002)
python3 -B qbo_home_intent/scripts/migrate_reference_plan.py --dry-run \
  --snapshot "$SNAPSHOT" --select "${SELECTION[@]}" --local-details
# Vérifier localement les choix, PREDICTED B3 PRIVATE: PASS 9/9,
# APPLY_ELIGIBLE: YES puis copier le PROPOSAL_ID complet.
read -r -p "PROPOSAL_ID : " PLAN
python3 -B qbo_home_intent/scripts/migrate_reference_plan.py --apply \
  --snapshot "$SNAPSHOT" --select "${SELECTION[@]}" --expect-plan "$PLAN"
```

Sous le même verrou local que B3, le script recalcule la
proposition puis sauvegarde les sept YAML d'origine dans
`migration_backups/b4_<horodatage>_<suffixe>/` (0700, fichiers
0600), avec vérification octet par octet. Toute modification
intervenue depuis la revue est contrôlée avant remplacement.
Seul `knowledge/home_objects.yaml` est remplacé atomiquement,
avec mode 0600. Les autres fichiers, les tests et la capture
restent intacts. Le contrôle final exige les neuf PASS et la
conformité octet par octet à la proposition. En cas d'échec
après remplacement, retour arrière depuis la sauvegarde, sauf
modification externe contradictoire (récupération manuelle).
Une interruption brutale peut laisser le verrou et la sauvegarde ;
ne pas supprimer aveuglément le verrou. Aucun nœud ROS, HA,
commande ou nouvelle permission. Recompiler Home Intent avant
une qualification de la version installée, pas pour cette
migration à partir des sources.

Qualification fictive B4 RUNNER 62/62 : sauvegarde vérifiée,
fichier unique remplacé, refus du plan périmé, verrou,
rollback, blocage climate et ouvrant à revoir. Les B1, B3,
B4 LIGHT et tests de ressources/migrations B3 restent verts.

## B4.4B — Revue des questions historiques aux alias archivés

B4.4A est validée par l'opérateur (application, sauvegarde,
précontrôle privé 9/9). Les réglages de chauffage à profil non
qualifié restent différés et ne sont pas habilités par l'audit.

Les anciennes questions restent un corpus utile : un alias absent
de l'inventaire ne rend pas sa formulation illégitime. On doit
identifier la grandeur demandée et une source HA actuelle, plutôt
que réactiver automatiquement une ancienne association ou
modifier un test uniquement pour améliorer le score.

Le runner propose `--alias-review` : même ordre des suites,
lecture des archives B3, précontrôle privé à 9/9, export HA local
récent (< 24 h). Sont retenues uniquement les questions nominales
avec ID sensor attendu absent du référentiel actif et retrouvé
dans l'archive, si la phrase correspond à son ancien alias.
Les autres archives ne sont pas réactivées. Une divergence
entre un actionneur et un capteur de retour reste à examiner
séparément ; pas de remappage global.

L'opérateur déclare les grandeurs qu'il souhaite examiner pour
les cas concernés (`--measure CAS=GRANDEUR[,GRANDEUR]`, répétable).
battery, power et energy distinguent classe et unité HA ; un
capteur à unité compatible sans classe reste à revoir. volume
et level listent des unités compatibles mais ne prouvent pas
qu'une mesure concerne une réserve, ni la différence entre un
volume instantané et un compteur cumulatif. Une grandeur
non renseignée n'est pas inventée. Plusieurs profils peuvent
être examinés sans sélectionner un par défaut.

Exemple fictif, depuis le dépôt et avec les interfaces ROS
installées :

```bash
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B \
  -m qbo_home_intent.runner_tests --alias-review --snapshot "$SNAPSHOT" \
  --measure S01/T001=battery --measure S02/T002=power,energy --local-details
```

Le rapport anonymisé indique classes/unités, nombre de candidats,
validité du *seul état enregistré* et indices lexicaux. Le détail
LOCAL affiche les repères, ID et labels privés : ne pas partager.
Les mots communs entre l'ancien alias et les ID/libellés ne
servent qu'à ordonner la revue, pas à exclure des candidats,
choisir une entité ou prouver une correspondance physique. Des
unités identiques ne prouvent pas une mesure de la même grandeur
métier (production ou consommation, puissance ou énergie, stock
ou débit, pourcentage d'une autre fonction). Une capture filtrée
ou un état non valide reste explicitement insuffisant ; aucune
lecture HA réelle. Le REVIEW_ID identifie les choix visibles ;
ce n'est pas un jeton d'application.

Aucune modification de source privée ou des tests historiques ;
la sélection des cibles et des formulations compatibles devra
être approuvée avant une migration avec sauvegarde. Pas de
commande, pas de ROS init, pas de changement dans les permissions.
Qualification locale fictive B4 RUNNER 66/66, dont détection
des questions archivées, choix explicite de grandeur, distinctions
classe/unité, confidentialité, capture périmée et CLI sans ROS.

### B4.4B — Migration après revue opérateur

Le script `scripts/migrate_archived_queries.py` reprend exactement les
repères du rapport `--alias-review` et le même export privé récent.
Il ne choisit jamais un capteur à la place de l'opérateur. Les nouvelles
sources sont référencées dans `home_objects.yaml` avec une zone
non renseignée et `label_is_alias: false` : leur libellé HA sert à
l'affichage, pas à l'identification vocale implicite. Les alias explicites
restent possibles. Les objets préexistants compatibles sont conservés.

Pour une question à source unique, seuls les termes historiques effectivement
présents et non ambigus sont réintroduits dans `aliases.yaml`. L'ID obsolète
attendu du test est remplacé par l'ID explicitement sélectionné ; le texte,
les autres assertions et les commentaires du test sont conservés.

Pour une question à plusieurs sources, le choix explicite `--group CAS=list`
(batteries distinctes, sans moyenne inventée) ou `--group CAS=sum` (puissances
instantanées indépendantes confirmées par l'opérateur, future somme en W)
est enregistré dans la section privée `pending_read_groups` de
`knowledge/home_objects.yaml`. Chaque brouillon contient les membres et
leurs unités relevées dans l'export, les anciens termes, et la règle
`requires_all_valid`. Ce champ est une exigence pour la future qualification,
pas une capacité existante. Les brouillons ne sont ni des objets HA virtuels,
ni des autorisations, ni une source de réponses active. Un résultat complet
exigera une lecture HA valide de tous les membres ; un état manquant ne
sera pas remplacé par zéro. Les tests historiques de ces groupes restent
inchangés et ne doivent pas réussir par sélection arbitraire d'un membre.

Exemple entièrement fictif (repères de la revue locale, pas d'identifiants HA) :

```bash
python3 -B qbo_home_intent/scripts/migrate_archived_queries.py --dry-run \
  --snapshot "$SNAPSHOT" --select S01/T001/battery/C001 S01/T001/battery/C002 \
  S01/T002/volume/C001 --group S01/T001=list --local-details
```

Vérifier localement les ID, la nature physique et les unités des sources.
Le dry-run refuse un export périmé, les incohérences, les conflits
d'alias, la résolution d'une question de groupe vers une cible unique
ou une régression des scénarios qui passaient. La capture n'atteste pas
de la validité actuelle des mesures. Le rapport doit annoncer 9/9 et
`APPLY_ELIGIBLE: YES`. Reprendre ensuite les mêmes arguments, remplacer
`--dry-run` par `--apply --expect-plan PROPOSAL_ID_COMPLET`, ôter
`--local-details`, et garder Home Intent arrêté pendant la migration.

L'application recalcule et vérifie le jeton, prend le verrou B3, sauvegarde
les sept YAML et les suites privées (répertoire 0700, fichiers 0600),
puis remplace les seules sources concernées et rejoue les contrôles.
Chaque remplacement est atomique ; en cas d'échec intercepté, la restauration
est contrôlée à partir de la sauvegarde. En cas d'arrêt brutal pendant
plusieurs remplacements, conserver la sauvegarde et vérifier les fichiers
avant de redémarrer. Les archives B3, l'export HA, les règles de sécurité et
les autres questions ne sont pas modifiés. Aucun accès ROS/HA.

## B4.4C — Compréhension des formulations et clarification

B4.4B est validée sur Qbo : cinq sources vérifiées et intégrées,
sauvegarde effectuée, contrôle privé 9/9. Le rejeu du dry-run prédit
13/29 cas conformes (12 auparavant, un gain, aucune perte). Les deux
lectures multisources restent des brouillons inactifs. Cette étape
corrige la compréhension, pas les capacités physiques de la maison.

Trois cas de grammaire et de contexte sont traités dans le moteur
existant :

- Une propriété incluse dans une formulation explicite de réglage
  (p. ex. « règle la luminosité ») peut aussi être le nom d'un capteur.
  Seule l'occurrence entièrement contenue dans une phrase déclarée
  de réglage, et identifiée exclusivement comme capteur, est écartée
  de la recherche d'actionneur. Un alias indépendant, un autre sens
  ou un recouvrement partiel restent des indices à vérifier, jamais
  des cibles à ignorer. Les lectures de ce capteur restent possibles.
- « Positionne <volet identifié> à <valeur> » reconnaît une variante
  discontinue du verbe déclaré « positionne à ». Le verbe, la cible,
  la zone facultative et le connecteur numérique gardent chacun leur
  portée ; aucun mot inconnu, seconde action, cible ou valeur
  supplémentaire n'est absorbé par le motif. Une demande explicite
  « règle <cible climate> à <valeur en degrés> » est traitée de la
  même manière uniquement si « règle la température » est déclaré.
  Les bornes, unités, capacités et confirmations continuent à être
  évaluées par les mécanismes existants ; aucune permission nouvelle.
- « Règle <cible connue> » sans opération ni valeur explicite exprime
  une demande de contrôle incomplète. Elle retourne
  ACTION_UNSPECIFIED / NEEDS_CLARIFICATION, slot action. Il n'est
  pas légitime d'inventer une consigne de température à partir du
  seul mot chauffage, notamment pour un pilotage par modes.
  Par ailleurs, une commande générique sans zone ni cible concrète
  ne peut plus se résoudre simplement parce qu'un seul appareil
  figure dans le référentiel : TARGET_SCOPE_REQUIRED, slot area.
  Les cas sans aucun candidat restent examinables par le plan B4.4A.

Conséquences pour le corpus historique : on conserve les phrases et
les assertions privées intactes. Un réglage de luminosité à l'échelle
d'une pièce peut aboutir à une clarification si plusieurs lumières
sont compatibles ; aucune préférence de variateur n'est inventée.
Un arrêt sans zone n'est pas assimilé à une commande globale ou à
l'unique volet inscrit. Une demande de consigne peut être comprise
sans être résolue ; aucun climate non qualifié ni équipement sensible
n'est ajouté. Le risque effectif n'est pas annoncé avant détermination
de la cible et de ses capacités. Les commandes de groupe, les lectures
de groupe et la réconciliation actionneur/retour d'état restent
différées. Le slot attendu « value » d'une demande de réglage qui ne
dit pas quelle opération effectuer est à revoir avec l'opérateur, pas
à remplacer automatiquement pour augmenter le score.

La grammaire reste centralisée dans SlotExtractor. Le diagnostic
`lex` compte les correspondances brutes des dictionnaires ; une
variante discontinue peut donc avoir action_hits=0 mais une action
correctement reconnue dans `parsed`. De même, un indice de capteur
brut peut être éliminé en tant que propriété d'une action explicite.
Le classificateur lexical de compatibilité n'est pas un second moteur
de routage. AIML V2, qbo_social, le bridge et les droits restent
strictement inchangés.

Qualification locale fictive B4 RUNNER 78/78 (huit tests de
régression : propriété et alias indépendants, cibles et ambiguïtés,
variantes discontinues, unités et bornes, catalogue privé explicite,
demande incomplète, portée d'une commande). Le rejeu des 29 scénarios
privés sur Qbo reste à réaliser en utilisant une seule commande
existante, sans compilation ni démarrage du bridge :

```bash
cd ~/qbo_ws/src
source ~/qbo_ws/install/setup.bash
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B \
  -m qbo_home_intent.runner_tests --diagnose
```

Critères : diagnostic COMPLETE 29/29 et HA_READS=0 ; les corrections
doivent se voir dans les slots réellement produits. Tout changement
de concordance avec une attente historique doit être expliqué avant
la qualification de la chaîne. Aucun fichier privé modifié.

## B4.4D — Distinction actionneur et retour de position

La qualification B4.4C sur Qbo a diagnostiqué 29/29 scénarios,
14 concordants et 15 écarts. Les trois corrections grammaticales
sont observées. Un état attendu d'un binary_sensor est cependant
résolu vers un switch, et deux demandes d'ouverture ciblent un switch
au lieu d'un cover. Le domaine HA seul ne prouve pas une fonction
physique. Le runner ne doit pas lire un ID différent de l'ID attendu.

### Modèle métier local (aucune permission nouvelle)

Une section facultative `opening_bindings` de
`knowledge/home_objects.yaml` permet d'associer deux objets physiques
déjà référencés, un actionneur switch et un retour binary_sensor.
Exemple fictif, uniquement après confirmation par l'opérateur :

```yaml
opening_bindings:
  - command_entity_id: switch.example_impulse
    area: ""
    command_mode: step_by_step
    feedback_entity_id: binary_sensor.example_contact
    feedback_states:
      "on": not_closed
      "off": closed
    feedback_device_class: opening
```

Le choix des états dans cet exemple est fictif : aucune polarité
ne peut être déduite d'un label, d'un domaine HA ou d'un seul état
instantané. Les deux valeurs sont à confirmer physiquement.
Un contact de butée fermée prouve « fermé » ou « non fermé », jamais
« entièrement ouvert » par déduction. Un contact de butée ouverte
prouve « ouvert » ou « non ouvert ». Une vraie information ouverte /
fermée confirmée par l'installation peut utiliser les deux valeurs
correspondantes. Un retour inconnu, indisponible ou incohérent ne
donne pas une position. Si une classe HA a été consignée, une
divergence de métadonnée est refusée.

Les modes sont `unverified`, `step_by_step` et
`dedicated_open`. Un pas-à-pas peut ouvrir, arrêter ou fermer ;
il est **refusé** pour les demandes directionnelles et n'est pas
remappé sur turn_on (OPENING_STEP_BY_STEP). Même un retour fermé
ne prouve pas à lui seul qu'une impulsion quelconque garantira
l'ouverture. Une ouverture dédiée, hypothétique et expressément
qualifiée dans un autre équipement, peut seulement résoudre open
vers turn_on si la politique et les capacités déjà déclarées
exigent effectivement une confirmation et un avertissement.
Aucun autre remappage, aucune commande exécutable. Les deux
interverrouillages B1 restent en place, le bridge n'est pas modifié.

Les liens sont uniques, les cibles réelles déjà présentes,
les classes et la zone sont vérifiées dans le précontrôle B3.
Un retour peut être non identifié (pas de feedback_entity_id)
ou non qualifié (pas de feedback_states) ; la lecture de position
est alors refusée sans lire le switch. La zone fonctionnelle
peut être explicite alors que l'entité HA sous-jacente est
non assignée, mais ne peut pas contredire une zone existante.

Le résolveur n'utilise la relation qu'à partir d'un alias/cible
concrète déjà résolue lexicalement. Une question d'état portant sur
l'objet logique est orientée vers le retour physique qualifié. Un
ID de switch explicitement demandé en lecture est refusé pour ces
objets, plutôt que silencieusement interprété comme une position.
Les alias restent dans leurs YAML privés existants. Une commande
générique ne peut pas récupérer un actionneur lié par accident.
Le client d'exécution actualise uniquement l'état du binary_sensor
désigné et formule le sens approuvé, avec des codes HA_OPENING_*
distincts. Le mode dry-run n'interroge aucun équipement. Aucun
nouvel objet virtuel ni aucune permission de commande n'est créé.

### Revue locale des relations

```bash
cd ~/qbo_ws/src
source ~/qbo_ws/install/setup.bash
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B \
  -m qbo_home_intent.runner_tests --opening-review --local-details
```

La revue utilise uniquement les suites privées et le référentiel
actif ; pas de capture HA à renouveler. Seules les demandes
historiques d'ouverture vers un switch concret dont le test
attend turn_on et une confirmation sont examinées ; un cas nominal
de lecture du même switch dont le test attend un binary_sensor
référencé constitue une proposition de lien à vérifier. L'absence
de cas associé ne prouve pas l'absence de retour dans HA.
Les repères Oxx/Fxxx et les décomptes sont partageables ;
les lignes LOCAL restent sur le robot. Le mode de la commande,
le rôle physique du capteur, la polarité et la zone restent des
décisions de l'opérateur, pas des inférences du moteur. La revue
ne modifie aucun fichier et ne lance pas ROS ni HA.

Les tests historiques sont conservés sans changement. Une ancienne
attente qui considère le pas-à-pas équivalent à une ouverture
confirmable reste un écart légitime à revoir. La nouvelle logique
est qualifiée hors ligne sur des équipements fictifs, sans accès
au robot réel. Pour un équipement non encore lié, le moteur
ancien reste inchangé : ne pas lancer la chaîne vocale ou essayer
une commande réelle avant validation du référentiel.

Qualification fictive : B4 RUNNER 85/85 (sept tests supplémentaires,
dont retour unique, états fermé/non fermé, capteur absent, pas-à-pas,
confirmation indépendante, schéma et revue sans ROS), B1 28/28,
B3 56/56, B4 LIGHT 20/20 et 11 tests de ressources. La qualification
des liaisons privées et des codes de lecture attendus reste à faire
avec l'opérateur. Aucun changement de fichier privé.

### B4.4D — Application des relations à impulsion et indication brute

L'opérateur confirme le pilotage par impulsion pas-à-pas et le sens des
contacts. Un signal brut susceptible d'alterner pendant un déplacement
utilise les valeurs `indication_open` / `indication_closed`, et les codes
`HA_OPENING_INDICATION_OPEN` / `HA_OPENING_INDICATION_CLOSED` : la réponse
précise qu'il s'agit de l'indication instantanée du retour et ne déduit
pas une position physique certaine. Le décodage temporel (fréquences,
stabilité et pertes d'événements) est différé. Pour un contact de fin de
course fermé, les valeurs restent `closed` / `not_closed`.

Le script `scripts/migrate_opening_bindings.py` accepte des choix explicites
de la revue Oxx/Fxxx ou un ID exact de binary_sensor confirmé par
l'opérateur. Un capteur absent du référentiel peut ainsi être ajouté
avec libellé générique non conversationnel ; son existence et son
état actuel restent à vérifier en lecture seule. La zone candidate
doit être vérifiée localement. Toute contradiction est refusée.
Les modes disponibles sont raw_on_closed/raw_on_open (indication
instantanée) et contact_on_closed/contact_on_open (fin de course fermé).
Aucun import ni lecture HA, aucune commande.

Exemple fictif :

```bash
BINDINGS=(--bind O01=F001,raw_on_closed --bind O02=binary_sensor.example_contact,contact_on_closed)
python3 -B qbo_home_intent/scripts/migrate_opening_bindings.py --dry-run "${BINDINGS[@]}" --local-details
# Vérifier les lignes LOCAL, le précontrôle 9/9 et APPLY_ELIGIBLE: YES
read -r -p "PROPOSAL_ID : " PLAN
python3 -B qbo_home_intent/scripts/migrate_opening_bindings.py --apply "${BINDINGS[@]}" --expect-plan "$PLAN"
```

Le dry-run conserve les phrases et cible explicitement les seules
anciennes assertions d'ouverture qui exigeaient turn_on et confirmation.
Après qualification d'un pas-à-pas, le contrat correct est une intention
open, refusée avec OPENING_STEP_BY_STEP. La simulation ne doit pas
présenter une impulsion comme ouverture confirmable. Le test de lecture
de retour reçoit des codes de réponse explicites. Le rapport sépare
le score à contrat historique inchangé et le score après correction
des seules attentes obsolètes. Aucune autre phrase ou assertion modifiée.
Le jeton lie les fichiers et les choix ; application avec Home Intent
arrêté, verrou B3, sauvegarde vérifiée des sept YAML et des tests,
remplacements atomiques par fichier, contrôle 9/9 et rollback vérifié
sur erreur interceptée. B4 RUNNER 89/89 (quatre nouveaux tests fictifs
de migration, sauvegarde, retour arrière et indication instantanée).

## B4.5 — Bilan de clôture de la qualification initiale (29 décembre 2026)

Référence de code qualifiée par l'opérateur : `76f4ad8`.
Compilation ciblée OK, migration B4.4D effectivement appliquée avec
sauvegarde, contrôle du référentiel privé 9/9. Une exécution précédente
(14/29) utilisait encore les assertions historiques d'ouverture : le
diagnostic source et installé concordait, puis l'application effective
de la migration a levé les trois écarts concernés. Ne pas confondre
préflight B3, dry-run et succès effectif de la migration.

### Résultats rapportés sur Qbo

| Qualification | Résultat | Portée |
|---|---:|---|
| B1 | 28/28 | Interfaces ROS installées, verrou lecture seule |
| Lancement privé du bridge | 5/5 | Tests de configuration |
| B2 | 35/35 | Transport HA simulé, délais et reconnexion |
| B3 | 56/56 | Validation YAML et contrats ROS |
| B3 privé | 9/9 | Structure, schémas et références croisées |
| B4.1 | 20/20 | Probe éclairage hors ligne ; lecture réelle comparée par l'opérateur |
| B4.4D | APPLY PASS | Migration privée et sauvegarde |
| B4.5 | 17/29 | Chaîne réelle ROS : lectures, simulations et refus |

Le dernier probe B4 RUNNER, exécuté en environnement d'audit avec
doubles ROS, est à 89/89 (pas un résultat revendiqué sur les interfaces
installées du robot). Le runner fonctionnel sur le robot, distinct du
probe, fournit le bilan suivant :

| Suite | PASS / total | Nature des PASS |
|---|---:|---|
| 01 | 4/5 | 4 refus |
| 02 | 5/10 | 5 simulations |
| 03 | 5/8 | 5 lectures |
| 04 | 3/6 | 3 refus |
| Total | 17/29 | 5 lectures, 5 simulations, 7 refus |

`YAML FAIL: 17/29`, `READS: 5/8 passed; attempted=5`.
Toutes les lectures effectivement tentées ont satisfait le contrat de
résultat du runner. Trois lectures sont bloquées avant interrogation HA ;
aucune panne de transport n'apparaît dans ce dernier retour. Les
résultats ne sont pas une mesure indépendante de la valeur physique
des cinq états ou mesures. La comparaison avec HA a été explicitement
confirmée pour l'éclairage lors du premier essai réel.

Les trois cas B4.4D (deux refus de commande et une lecture du contact)
sont PASS ; aucune ouverture n'a été exécutée. Le second contact a
été déclaré, mais sa lecture réelle n'est pas couverte par ces trois cas.
La qualification globale reste **FAIL** : 12/29 scénarios ne satisfont
pas encore les attentes. Ne pas transformer les échecs en succès en
affaiblissant les assertions.

### Écarts et suite de travail

| Cas | Constat | Suite de qualification |
|---|---|---|
| S01/T003 | ACTION_UNSPECIFIED, slot action au lieu de l'ancien slot valeur | Revoir la clarification attendue, ne jamais présumer une consigne |
| S02/T001 | TARGET_TYPE_MISSING | Clarifier ou déclarer une cible univoque, sans sélection implicite |
| S02/T005, S02/T008, S03/T004 | TARGET_AMBIGUOUS | Affiner la résolution, les alias et les limites des groupes |
| S02/T007, S04/T003 | COMPOUND_OR_CONDITIONAL | Définir les groupes explicites et leur politique ; pas de diffusion automatique |
| S02/T006, S04/T005-006 | TARGET_NOT_FOUND_OR_CONFLICT | Modèle métier chauffage, zones, capacités et politiques réelles |
| S03/T005 | UNRECOGNIZED_WORDS | Lecture de groupe avec résultats individuels, pas de valeur substituée |
| S03/T006 | ACTION_UNKNOWN | Lecture de groupe agrégée, unités compatibles et complétude contrôlée |

Priorité avant évolution des capacités : maintenir l'interverrouillage
lecture seule, la distinction refus/simulation/exécution et la
séparation entre information et action. Les demandes ambiguës ou
incomplètes doivent rester abstentions/clarifications. Les cas à
sémantique métier non implémentée restent dans la suite historique
comme objectifs de régression ; les brouillons de groupes privés
restent inactifs.

### Périmètre clos et périmètre à reprendre

- A : cartographie et constats établis ; corrections prioritaires
  du transport, des frontières de sécurité et du référentiel documentées.
- B : qualification initiale hors ligne et migration du référentiel
  réalisées. Couverture fonctionnelle partielle (17/29 en B4.5).
- C : connexion READY, inventaire en lecture seule et cinq résultats de
  lecture validés par le runner ; les essais de coupure/reprise HA réelle,
  de fraîcheur physique et de couverture des différents équipements
  restent à compléter. Le transport et ses erreurs sont qualifiés en B2
  sur serveur simulé, pas sur tous les incidents du réseau réel.
- D : non démarrée ; aucune commande réelle autorisée. Un futur essai
  limité à un éclairage réversible exigera une autorisation explicite,
  un contrôle indépendant au bridge/transport, une confirmation
  non contournable, une exécution unique et une preuve d'état après
  commande. En timeout, résultat incertain, pas de rejeu automatique.
  Les équipements sensibles sont exclus.
- E : non démarrée ; aucune intégration vocale ou SBE activée par cet
  audit. Les diagnostics ROS du bridge sont documentés en B2, mais leur
  présentation finale dans l'interface web et leur routage social ne
  sont pas qualifiés sur cette branche.

Les lectures interrogent HA ; une valeur enregistrée dans un inventaire
ne vaut jamais preuve d'un état actuel. L'horodatage ROS ne démontre
pas la fraîcheur physique d'une mesure HA/KNX. Le suivi de péremption
et de la disponibilité de chaque source reste une amélioration à
qualifier avant d'élargir les réponses.

### Préparer le référentiel métier et Qbo Social

Le futur import BMML (description des équipements KNX, et non des
automatisations HA) pourra proposer un référentiel privé en croisant
structure des lieux et équipements, fonctions, capacités et retours
déclarés, puis inventaire HA récent. L'import devra présenter les
correspondances exactes et les conflits pour validation explicite,
sans autoriser un nouvel équipement par simple similarité de nom.
Les fiches métier décriront par exemple impulsion vs état maintenu,
contact de position vs état de commande, modes de chauffage vs
consigne réglable, et modalités d'agrégation des mesures. Les
paramètres propres à l'installation restent privés.

Le SBE doit rester l'orchestrateur unique : Listen fournit le texte,
qbo_social l'oriente une seule fois vers AIML V2 ou Home Intent,
et décide de la réponse à transmettre à TTS. Home Intent fournit
l'intention structurée (`/home_intent/parse` avec execute=false)
et un résultat corrélé (`/home_intent/execute` après validation).
AIML conserve ses fonctions conversationnelles et ses diagnostics
qualifiés ; éviter toute double interprétation ou relance implicite.
Les confirmations, réponses personnalisables, diagnostics et
formulations de clarification devront être conçus en préservant
ces responsabilités. Le SBE ne doit jamais annoncer un succès
d'action depuis une simulation, NOT_EXECUTED ou un accusé HA seul.
Pas de modification de ces packages dans la clôture actuelle.

### Reprise reproductible

Le point de reprise reste le runner YAML existant, sans nouveau
script métier ni lancement automatique. Avec l'environnement ROS
chargé, bridge READY et Home Intent démarré manuellement :

```bash
ros2 run qbo_home_intent runner_tests --read-only
```

Hors connexion, `runner_tests --diagnose` permet le diagnostic des
mêmes scénarios. Après toute évolution du référentiel privé :
`python3 -B qbo_home_intent/scripts/probe_b3.py --private-check`.
Les programmes, exemples fictifs et comptes rendus anonymisés
restent versionnés ; les configurations et inventaires réels, textes
de tests privés, sauvegardes et lignes LOCAL restent hors Git.

**Décision de clôture proposée :** conserver cette base sécurisée en
lecture seule comme jalon d'audit, non comme qualification à 100 % ni
autorisation de commande. Fusion sur main après accord opérateur,
avec verrou d'écriture inchangé et liste des travaux restants.
