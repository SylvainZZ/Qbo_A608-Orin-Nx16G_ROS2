# Audit Home Assistant — B3 : référentiel, parsing et résolution

Date : 28 décembre 2026  
Branche : `feat/home-assistant-reliability`, référence B2 `63129d3`.

B2 validée sur Qbo par l'opérateur : compilation sans erreur,
probe 35/35 en 2,079 s avec les quatre contrôles ROS. B3 conserve
les interverrouillages B1 et le transport B2 ; aucune commande HA réelle.

## Constats corrigés

- Les clés YAML répétées dans les anciens exemples pouvaient écraser sans
  avertissement une famille d'actions ou une capacité. Le chargement
  strict refuse les doublons, les fusions YAML et les structures invalides.
- L'ancien classificateur et l'extracteur pouvaient se contredire ;
  les dictionnaires d'alias et de verbes écrasaient leurs homonymes.
  La chaîne ROS utilise désormais un seul résultat de parsing.
- La suppression de ponctuation transformait une température décimale ou
  signée ; les pourcentages étaient systématiquement assimilés à la
  luminosité. Les valeurs sont extraites après retrait des alias reconnus.
- La résolution directe pouvait ignorer une zone contradictoire ; une
  recherche nominale infructueuse pouvait conserver tous les candidats.
  La résolution impose l'intersection des critères explicites.
- Certaines capacités n'étaient que documentaires, les options étaient
  acceptées sans référentiel, et la première règle de risque masquait les
  règles plus restrictives. Toutes les règles applicables sont évaluées ;
  une confirmation requise prime sur les règles sans confirmation.

## Contrat B3

`normalize → SlotExtractor.extract → HomeResolver.resolve →
IntentValidator → HomeIntent`. `IntentClassifier` reste disponible pour
compatibilité Python, mais n'est plus appelé séparément dans le nœud.

- Correspondance des expressions sur mots entiers, normalisation
  accents/casse/apostrophes, virgule décimale et signe conservés.
- Expressions communes à plusieurs actions de contrôle (p. ex. « mets à »)
  conservées ; une classe ou un domaine explicite est requis pour choisir.
  Collision contrôle/lecture dans le référentiel : rejet au chargement.
- Plusieurs verbes, plusieurs cibles explicites, zones contradictoires,
  négation, demande conditionnelle ou hors périmètre : clarification ou
  rejet. Les qualificatifs inconnus ne sont pas ignorés. Une question
  contenant un verbe de contrôle non couvert par une expression de lecture
  est refusée ; le point d'interrogation explicite ne déclenche pas d'action.
- Un alias nominal commun à plusieurs équipements peut être départagé
  par une zone connue ; un alias générique ne devient pas automatiquement
  le nom d'un équipement spécifique. Un alias inconnu ne sélectionne
  jamais le premier équipement disponible.
- Une action de mesure implique la classe sémantique correspondante.
  B3 ne considère pas l'état brut d'un thermostat comme une température.
- L'annulation n'est pas l'arrêt d'un volet ; « oui » seul ne confirme
  aucune action. Le dialogue de confirmation actif reste à qualifier en B5.
- Paramètres d'intention : clés strictes `brightness_pct`, `position`,
  `temperature`, `color_name`, `option`. Unités ROS canoniques `%`,
  `°C` ou chaîne vide pour les valeurs textuelles. L'ancien champ
  générique `value` n'est plus accepté ; les unités erronées, valeurs
  multiples ou non finies sont refusées.
- La luminosité nécessite `supports_dimmer: true`, échelle 0–100 %
  (ou plage configurée plus restrictive). Position et température
  nécessitent une plage explicite. Pour couleur et mode, listes privées
  `colors` et `options` requises, correspondance normalisée exacte et
  restitution de la valeur canonique HA. En YAML, entourer notamment
  "Off" de guillemets pour éviter sa conversion en booléen.
- Le référentiel est de niveau classe de périphérique ; ce n'est pas
  encore une preuve de capacité d'un équipement particulier. La
  vérification des capacités et du résultat réels reste à qualifier
  avec HA avant d'autoriser une écriture.
- `HomeIntent.reason_code` indique l'origine de l'abstention et fait
  partie de l'empreinte comparée en /execute. Les codes historiques
  d'IntentResult et statuts B1 restent stables. La confiance 0/1 indique
  seulement un résultat de grammaire, pas une probabilité statistique.

Exemples **fictifs** : `mets à 40 % spot` → `set_brightness`,
`mets à 40 % volet` → `set_position` ; sans type explicite,
`mets à 40 %` → clarification. `chauffe à 21,5 °C thermostat`
→ `temperature=21.5, unit=°C`. Les valeurs en toutes lettres et
les phrases complexes ne sont pas encore interprétées : abstention
délibérée plutôt que devinette.

## Contrôle local des ressources privées

**Ne jamais remplacer les YAML privés par les exemples publics.**
Les fichiers hérités peuvent contenir les doublons historiques,
des alias obsolètes, des classes non conformes ou des options booléennes.
Le nouveau chargement peut donc refuser un référentiel précédemment
chargé. Il faudra corriger ces fichiers localement avant le lancement
nominal ; aucun fichier privé n'est modifié en B3.

Depuis `~/qbo_ws/src`, sans lancer ROS ni HA :

```bash
python3 -B qbo_home_intent/scripts/probe_b3.py --private-check
```

Le contrôle lit uniquement les sept YAML nominaux, vérifie les schémas
et la cohérence croisée (alias vers entité connue, zones, classes,
inventaire unique, capacité connue). Il affiche seulement les noms
fixes des ressources, PASS/FAIL, codes et éventuellement numéros de
ligne. Les chemins privés, noms des entités, alias, valeurs et règles
ne sont pas imprimés. Résultat attendu : **9/9** ; un résultat FAIL
impose une revue locale et bloque la qualification de la configuration
privée, sans remettre en cause le corpus fictif. Le test ne valide pas
le contenu métier de la maison ni les scénarios privés.

Les règles de risque exigent un niveau 0 explicite, des niveaux
référencés valides, des booléens de confirmation et des conditions
numériques à opérateur connu. Les règles évaluent le domaine HA
(ex. sensor), pas la classe sémantique (ex. temperature). Une condition
non évaluable reste conservatrice. `domain` / `action` / `entity_id`
vides désignent un critère non renseigné.

## Qualification

Depuis le workspace Qbo, reconstruire l'interface et le package
puis sourcer l'overlay. Aucun démarrage de profil ni de SBE.

```bash
cd ~/qbo_ws
colcon build --packages-select qbo_home_interfaces qbo_home_intent
source install/setup.bash
cd src
python3 -B qbo_home_intent/scripts/probe_b3.py
PYTHONPATH="$PWD/qbo_home_intent:$PYTHONPATH" python3 -B -m unittest discover -s qbo_home_intent/test -v
python3 -B qbo_home_intent/scripts/probe_b3.py --private-check
```

Le probe principal utilise exclusivement des fichiers fictifs temporaires,
les exemples publics et les types ROS installés ; aucun nœud ni socket
HA. Le mode `--stub-ros` sert uniquement aux validations Python hors ROS.
Le contrôle privé est une opération distincte, sans composant ROS.

PASS : **56/56** B3, **11/11** tests de la configuration privée fictive,
**9/9** préflight des fichiers privés (à qualifier sur Qbo).
Préparation locale : B3 56/56 avec doubles ROS ; B1 28/28 avec doubles ;
B2 31/31 hors ROS (transport inchangé) ; tests privés génériques 11/11.
ROS Humble et les vrais fichiers privés ne sont pas accessibles dans
l'environnement de préparation. La compilation et le probe avec types
installés restent à faire sur le robot.

## Suites

B4 : mesures et unités remontées par HA, états inconnus/indisponibles,
fraîcheur et formulations fiables. B5 : simulation de commandes et
confirmation vérifiée. B6 : diagnostics et confidentialité à l'exécution.
AIML V2, Talk & Listen, Bringup, interface web et SBE restent inchangés.

## Revue des ressources privées héritées — contrôle détaillé

Validation opérateur du commit `f1b6235` : compilation réussie avec
le mode d’installation habituel (sans `--symlink-install`), champ
`reason_code` présent, probe B3 avec interfaces ROS installées 56/56.
Le contrôle privé n’est pas encore validé : doublons YAML et objets
virtuels sans identifiant HA conforme. Ne pas lancer le moteur réel.

Le diagnostic complémentaire est exclusivement en lecture :

```bash
cd ~/qbo_ws/src
python3 -B qbo_home_intent/scripts/probe_b3_private_detail.py
```

Il recense toutes les occurrences dupliquées, y compris les doublons
imbriqués, avec les lignes de l’occurrence précédente et de sa répétition.
`IDENTICAL_STRUCTURE` signifie que les deux arbres YAML ont une
structure identique (ordre compris), pas que la suppression a été
autorisée. `DIFFERENT_OR_REORDERED` impose une revue locale. Les objets
virtuels non conformes sont classés par forme (identifiant absent, vide,
liste, format invalide, etc.) sans présenter de valeurs ni de clés
personnalisées. Ce diagnostic ne remplace pas le contrôle strict 9/9.
Il ne crée ni sauvegarde, ni fichier, et n’effectue aucune réparation.
Son code de sortie est 1 lorsqu’il détecte des anomalies.
Ne rien supprimer, notamment dans les règles de sécurité et les objets
virtuels, avant d’avoir compris le rôle de chaque définition.

## B3.1 — aperçu de migration privée

La commande suivante simule les corrections **exclusivement en mémoire**,
sans créer de sauvegarde ni toucher aux ressources privées :

```bash
python3 -B qbo_home_intent/scripts/probe_b3_private_migration.py --dry-run
```

Le script compare les valeurs YAML avec leurs types : la dernière
occurrence équivalente est conservée. Dans les cas connus, un bloc
query antérieur contenant des contrôles déjà présents à l'identique
dans control ne nécessite pas de fusion ; les alias historiques masqués
ne sont pas réactivés. Un conflit non démontré comme équivalent bloque
le candidat. Les modes historiques On/Off lus comme booléens font
l'objet d'une proposition explicite avec orthographe conservée.
Les abstractions sans identifiant HA sont seulement proposées pour
archivage, et les identifiants documentaires des règles sont préservés.
La vérification compare les données effectives en conservant l'ordre
des listes, sans dépendre de l'ordre des clés. Les commentaires source
ne sont pas réécrits car aucune sortie YAML n'est enregistrée.

Les contrôles prévus portent sur les candidats en mémoire et ne sont
pas une validation des ressources actives. Les schémas de capacités
et sécurité sont également vérifiés séparément. À cette première étape, aucun mode d'application
n'était disponible. La suite ci-dessous décrit son introduction après
validation de l'aperçu, avec sauvegarde et contrôle des règles actives.

Guide de construction : [Référentiel Home Intent](reference_configuration.md).


## B3.1 — migration autorisée, sauvegarde et contrôle

L'opérateur a autorisé le nettoyage des doublons, la conservation de
l'ensemble des règles de sécurité (y compris les identifiants), l'archivage
des objets virtuels sans entité concrète et le maintien des alias actifs
dont la cible manque à l'inventaire. Aucun alias historique n'est réactivé.
Le validateur accepte désormais `id` comme métadonnée facultative,
imprimable, non vide, unique sans distinction de casse ; le calcul du
risque et les protections B1 restent strictement inchangés.

Le mode `--dry-run` prévisualise aussi les modifications ciblées du
texte original. Les commentaires et les octets hors des blocs supprimés
ou des valeurs explicitement corrigées sont conservés. Les mises en
forme non prises en charge (p. ex. doublons dans une mapping en forme
flow) bloquent l'application : aucun reformatage intégral automatique.
Les sept originaux, commentaires compris, sont sauvegardés octet
pour octet, y compris les ressources inchangées.

Avant d'appliquer, reconstruire uniquement `qbo_home_intent` avec le
mode de compilation habituel, sourcer l'overlay et effectuer un **nouveau**
dry-run pour obtenir `APPLY_PLAN_TOKEN`. Ce token lie le contenu de tous
les fichiers et des candidats. Ne jamais fabriquer le token ni
l'extraire d'un nouveau dry-run automatiquement dans la commande apply :
c'est le plan relu par l'opérateur qui doit être appliqué.

```bash
cd ~/qbo_ws
colcon build --packages-select qbo_home_intent
source install/setup.bash
cd src
python3 -B qbo_home_intent/scripts/probe_b3_private_migration.py --dry-run
# Copier le token du rapport lu.
read -r -p "Token du dry-run : " PLAN_TOKEN
python3 -B qbo_home_intent/scripts/probe_b3_private_migration.py --apply \
  --expect-plan "$PLAN_TOKEN" --allow-unresolved-active-aliases 10
```

La valeur 10 est l'exception explicitement validée pour le nombre d'alias
actifs sans cible dans l'inventaire de cette installation ; à adapter
seulement avec une nouvelle validation opérateur. Par défaut, zéro
est exigé. Si le nombre diffère ou si une autre incohérence apparaît,
l'application est refusée avant écriture. Le préflight attendu est
8/9 avec cette exception (`cross references: FAIL ALIAS_ENTITY_UNKNOWN`),
ou 9/9 pour une installation sans référence manquante. Ce n'est pas un
PASS complet et aucun démarrage nominal ne doit être effectué tant que
le strict préflight n'est pas validé.

La sauvegarde est créée sous `~/qbo_private/home_intent/migration_backups/`
avec répertoires 0700 et les sept fichiers originaux 0600. Elle est
vérifiée avant remplacement. Les fichiers corrigés sont remplacés
atomiquement un par un et vérifiés ; les fichiers inchangés ne sont
pas réécrits. Un verrou exclut les autres migrations concurrentes,
mais ne verrouille pas les éditeurs : arrêter Home Intent et ne pas
éditer les ressources pendant l'application. Toute divergence détectée
fait échouer la migration ; le script restaure les fichiers qu'il a
modifiés lors d'une erreur récupérable ou d'un Ctrl-C. Il ne remplace
pas un fichier modifié simultanément par un processus externe.
Une coupure d'alimentation ou un arrêt forcé peut interrompre cette
transaction entre deux fichiers : en cas de doute, garder le moteur
arrêté, retrouver la sauvegarde annoncée et rétablir les originaux
avant de poursuivre. Ne pas supprimer un verrou restant sans vérifier
qu'aucune migration n'est en cours. Aucun accès ROS/HA ni commande réelle.

Qualification locale : 24/24 auto-tests de migration, incluant la
préservation des commentaires et données, la vérification du jeton
de plan, la sauvegarde, le refus d'une exception non validée et le
rollback simulé ; B1 28/28 et B3 56/56 avec doubles ROS.


## B3.1 — vérification locale des alias non résolus

Validation opérateur du commit `8f1c97f` : compilation réussie,
migration et sauvegarde validées, contrôle privé strict 8/9.
Seule la cohérence des références croisées reste à qualifier
(`ALIAS_ENTITY_UNKNOWN`). Les alias actifs non résolus restent en place.

Le premier rapprochement utilise exclusivement l'export JSON privé
déjà existant sous `~/qbo_private/home_intent/knowledge/ha_entities.json`.
Il ne démarre aucun nœud ROS, ne lance pas le synchroniseur HA,
n'écrit rien et ne crée aucun objet :

```bash
cd ~/qbo_ws/src
python3 -B qbo_home_intent/scripts/probe_b3_alias_inventory.py
```

Le probe contrôle les comptes, le schéma, l'unicité des identifiants et
la cohérence des domaines du JSON exporté. Il distingue le nombre
d'alias manquants de celui de leurs cibles uniques et recherche les
identifiants **exacts** dans la capture. L'état, le label, les alias,
les identifiants et les valeurs ne sont pas affichés : le repère Axx
et la ligne du YAML permettent la revue locale.

Pour chaque correspondance, les attributs HA éventuellement présents
donnent un indice de classe sémantique et d'unité. Une classe spécialisée
n'est pas déduite d'un nom ou d'une unité seule. Une classe générique
ou l'absence de métadonnée appelle une vérification complémentaire.
L'indication d'unité ne valide pas la mesure ; cette qualification est
prévue en B4. Le bridge n'alimente pas encore le champ `area_id`
(registre d'entités à traiter ultérieurement) : une zone vide ne doit
en aucun cas être inventée.

La date de l'export et son âge sont indiqués si disponibles. Le format
de l'export historique ne garantit ni l'exhaustivité (les filtres étaient
possibles) ni la fraîcheur des états. Les résultats
`EXACT_SNAPSHOT_MATCH` et `ABSENT_FROM_SNAPSHOT` n'établissent donc pas
l'existence ou l'absence actuelle d'une entité dans HA. En l'absence
d'export fiable, `NOT_CHECKED` ne signifie pas une entité supprimée.
Ne jamais reconstituer ou réactiver automatiquement des alias ni créer
un objet à partir du seul rapprochement. Les zones, classes et droits
doivent rester validés par l'opérateur. Aucun objet ni alias n'est
modifié ; le préflight B3 restera à 8/9 jusqu'à la réconciliation
effective.

Un JSON alternatif existant dans le répertoire privé knowledge/
peut être choisi par son seul nom de fichier :
`--snapshot ha_entities_filtered.json`. Un export filtré ne permet
pas de conclure à l'absence d'une entité en dehors du périmètre exporté.
Si aucun export n'est disponible, reporter la vérification d'existence
à une lecture seule maîtrisée en phase C, après validation explicite.

Auto-tests fictifs : 14/14, y compris absence de capture, compte
incohérent, doublon d'identifiant, recherche exacte, métadonnées
insuffisantes, absence de fuite et invariance des fichiers.

## B3.1 — réconciliation validée par l'opérateur

La première connexion HA réelle en lecture seule est validée par
l'opérateur : READY, export privé depuis le nouveau bridge et
rapprochement sur capture récente. Il a approuvé six créations d'objets
à partir des correspondances exactes et l'archivage des quatre
définitions sans correspondance dans l'export actuel. Une absence dans
les états exportés n'est pas une preuve de suppression dans HA ; ces
définitions restent disponibles pour une revue future.

Le script de réconciliation est limité à cette forme approuvée
(6 correspondances et 4 absences parmi 10 cibles distinctes ; classes
et domaines approuvés, avec vérification des décisions A01–A10). Toute autre forme impose une nouvelle revue.
Il exige une capture de moins de 24 h, avec un horodatage cohérent ;
aucune mesure passée n'est considérée comme valide en temps réel.
Les six objets ont un identifiant exact, un libellé et une classe issue
des métadonnées HA / du domaine ; leurs zones restent vides, car
l'export ne les fournit pas. Aucune capacité, permission ou règle de
sécurité n'est ajoutée. Les propriétés optionnelles de l'ancien
référentiel et les autres objets restent inchangés.

Le mode dry-run projette exactement deux modifications, en préservant
les commentaires hors des blocs archivés :

- `knowledge/home_objects.yaml` : ajout en fin de liste des objets
  approuvés, sans doublons ; pas de réécriture des objets historiques.
- `config/aliases.yaml` : retrait des quatre seules définitions
  approuvées pour l'archivage. Les autres alias restent actifs.

L'application exige un token lié aux sept YAML, au contenu de l'export
sélectionné, à l'archive et aux deux propositions. Elle ne s'effectue
que si le préflight des candidats en mémoire donne strictement 9/9.

Depuis `~/qbo_ws/src`, avec le nom exact de la capture récente exportée
(la variable `SNAPSHOT` utilisée lors de l'export est réutilisable
dans le même terminal) :

```bash
python3 -B qbo_home_intent/scripts/probe_b3_alias_reconcile.py --dry-run --snapshot "$SNAPSHOT"
# Après vérification du rapport et du token issu de celui-ci :
read -r -p "Token du dry-run : " PLAN_TOKEN
python3 -B qbo_home_intent/scripts/probe_b3_alias_reconcile.py --apply \
  --snapshot "$SNAPSHOT" --expect-plan "$PLAN_TOKEN"
python3 -B qbo_home_intent/scripts/probe_b3.py --private-check
```

Le backup sous `~/qbo_private/home_intent/migration_backups/`
contient les sept originaux octet par octet et
`archived_aliases.yaml` (les quatre définitions séparées, non lues
par le moteur). Il est vérifié avant écriture. Les remplacements sont
atomiques par fichier ; contrôle d'intégrité et préflight 9/9 après
écriture, restauration en cas d'erreur récupérable ou Ctrl-C. Comme
pour la migration précédente, garder le moteur arrêté, ne pas éditer
les fichiers pendant l'application, et conserver la sauvegarde en
cas d'interruption forcée. Aucun appel réseau, ROS ni HA pendant
cette réconciliation et aucun contenu privé affiché.

Auto-tests : 13/13 avec données fictives, dont génération sans
écriture, vérification de la limite de fraîcheur, refus de plan périmé,
sauvegarde, archivage, conservation de zones non devinées, contrôles
9/9 et restaurations simulées. Les probes existants de migration
24/24, de rapprochement 14/14 et B3 56/56 (doubles ROS) restent conformes.
La validation effective des fichiers privés reste sous le contrôle
de l'opérateur sur Qbo.

### Validation finale opérateur

Sur le commit `08ed4c0`, le bridge a été vérifié READY en lecture seule,
un inventaire récent a permis de rapprocher six entités et d'archiver
quatre alias avec sauvegarde. L'opérateur a confirmé
`B3 PRIVATE PASS: 9/9`. Aucun identifiant d'entité ni contenu privé
n'est consigné ici. Le prochain essai est limité à la lecture
d'un éclairage ([B4.1](audit_home_assistant_b4.md)).
