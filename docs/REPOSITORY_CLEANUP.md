# Repository cleanup — premier audit de propreté

Date de référence : 27 décembre 2026  
Branche : `chore/repository-cleanup`  
Base qualifiée : `b7a9a4763fcd280c4d613ef3cc5ad3b48cf17e03`

## Objectif et limites

Consolider le dépôt et l'environnement de Qbo sans modifier le comportement
des packages qualifiés. Ce chantier n'est ni une refonte du SBE ni une
évolution des interfaces ROS 2. Les firmwares, services systemd, modèles,
calibrations, configurations privées et sous-modules sont protégés.

Les suppressions Git, la documentation et le nettoyage du robot sont des
opérations distinctes. Ne jamais nettoyer globalement les fichiers ignorés,
les workspaces de compilation, les sous-modules ou les données privées.
Ne pas réécrire l'historique ni supprimer de branches sans validation
explicite de l'opérateur.

## État initial vérifié

- La branche `main` est sur la base qualifiée ci-dessus ; 41 branches de
  développement ont été comparées à cette base (aucun commit supplémentaire).
- Le dépôt comporte 657 fichiers suivis et une référence Git RealSense.
- Les services `qbo_bringup.service` et `qbo_interface.service` sont actifs
  et activés sur Qbo selon l'inventaire opérateur. Démarrage Bringup IDLE
  qualifié auparavant, dernier probe HTTPS : 22/22.
- Quatre caches Python sont suivis malgré les règles d'exclusion existantes.
  Un est modifié localement ; un ancien probe QBoard2 est non suivi.
- Deux CSV générés sont suivis sous `qbo_driver/logs/` ; ils ne sont pas
  des ressources de fonctionnement. Leur retrait et leur archivage éventuel
  seront traités dans un lot distinct.
- Les données privées de Vision ont été migrées hors dépôt. Des traces
  historiques de données privées et des configurations personnelles restent
  à traiter séparément. Ne pas recopier de secret ou donnée personnelle
  dans cette documentation. Un ancien jeton HA est déclaré révoqué par
  l'opérateur ; son retrait du contenu actuel reste à faire.
- `realsense-ros` est suivi comme gitlink, au commit
  `d7b549d324f31906cfc7da29d0db88ec32487f16` (4.56.3), sans
  `.gitmodules`. Le launch local est modifié ; préserver cette modification
  et le patch local confirmé par l'opérateur. Aucun changement de gitlink
  prévu au lot 1.
- L'overlay `usb_cam` reste indépendant dans `~/qbo_usb_cam_ws`.
  La version amont `0.8.1`, commit
  `cb2ae6bc0a312de629f84fef933fb3e07dac1ef8`, est corrigée à l'aide
  du patch versionné dans [qbo_vision/tools/usb_cam](../qbo_vision/tools/usb_cam).
  Le contrôle inverse du patch avec `git apply --reverse --check` a été
  effectué sur Qbo : PASS. Conserver le script de construction, le test
  déterministe d'horodatage et les unités systemd qui chargent l'overlay.

## Décisions du lot 1 — caches et prévention Git

Retirer du suivi Git uniquement ces quatre artefacts Python générés :

- `qbo_driver/qbo_driver/__pycache__/__init__.cpython-310.pyc`
- `qbo_driver/qbo_driver/__pycache__/listen.cpython-310.pyc`
- `qbo_rqt/qbo_rqt/__pycache__/__init__.cpython-310.pyc`
- `qbo_rqt/qbo_rqt/__pycache__/pan_tilt_plugin.cpython-310.pyc`

Conserver les exclusions existantes ; ajouter les caches d'outils de test,
fichiers d'éditeur, répertoire d'audit local et CSV générés de
`qbo_driver/logs/`. Une exclusion ne retire pas les fichiers déjà suivis.
Aucune exclusion globale des modèles, images, YAML, JSON ou certificats.

**Intégration locale :** vérifier l'état Git, sauvegarder si nécessaire les
modifications locales utiles, puis remettre uniquement le cache Python
suivi et modifié à sa version HEAD pour permettre le fast-forward.
Ne pas toucher au probe non suivi ni à RealSense. Contrôler ensuite que
les quatre caches ne sont plus suivis et que les services restent actifs.
Aucune compilation ou relance matérielle n'est justifiée par ce lot.

**Retour arrière :** ne pas réécrire les branches. Si nécessaire, annuler
le commit de nettoyage par un revert ciblé après revue ; les caches
peuvent aussi être régénérés par Python.

## Suite du chantier

| Lot | Périmètre | État |
| --- | --- | --- |
| 1 | Documentation, caches Python, exclusions Git | En cours ; validation sur Qbo à consigner |
| 2 | CSV générés et expérimentations obsolètes confirmées | À valider par fichier |
| 3 | Configurations personnelles et ancien jeton révoqué | À traiter sans divulguer de valeur |
| 4 | Consolidation des documents historiques et outils de qualification | À examiner ; conserver les tests |
| 5 | Résidus locaux validés par l'opérateur | Inventaire établi ; suppression séparée |
| 6 | Qualification groupée, bilan et fusion | En attente |

Les anciens journaux et sauvegardes locales confirmés par l'opérateur
peuvent être traités au lot local après inventaire exact. Les fichiers
dont le nom est tronqué doivent être identifiés ; ne pas utiliser de
suppression récursive non ciblée. Le patch local RealSense reste protégé.
Les répertoires Colcon éventuellement présents sous `src/` doivent être
distingués du workspace nominal avant toute décision.

Les probes ROS, tests automatisés, profils de banc et benchmarks qualifiés
restent à conserver. Les archives documentaires ne constituent pas des
instructions d'exploitation. La suppression de l'ancienne interface web
`qbo_social` relève d'un chantier séparé.

## Qualification finale à consigner

- État Git et liste des fichiers effectivement modifiés.
- Tests automatiques proportionnés aux changements ; compilation classique
  si nécessaire.
- Services systemd actifs, accès HTTPS, Bringup Manager IDLE, graphe ROS
  et ressources nécessaires vérifiés.
- Résultat des opérations locales, sauvegardes et retour arrière.
- Validation opérateur avant fusion sur `main`.
