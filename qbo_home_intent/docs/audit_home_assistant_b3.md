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
et sécurité sont également vérifiés séparément. Un mode d'application
n'est pas disponible à ce stade : il devra être qualifié après
validation de ce rapport, avec sauvegarde et vérification de
l'invariance des règles actives.

Guide de construction : [Référentiel Home Intent](reference_configuration.md).
