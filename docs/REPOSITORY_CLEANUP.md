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

## Validation du lot 1

Retour opérateur : Qbo est sur `8613a33`, aucun fichier `.pyc` n'est
suivi et les deux services systemd sont actifs. Aucun rebuild ou
redémarrage nécessaire pour le lot 1.

## Lot 2 — journaux générés et ancienne implémentation Whisper

Périmètre exact du retrait Git :

- `qbo_driver/logs/11_06_2025.csv` (9 780 014 octets) :
  résultat historique généré, à copier hors dépôt avant intégration locale.
- `qbo_driver/logs/static_info.csv` (0 octet sur Git) :
  fichier de sortie de DiagnosticLogger, à copier également si présent
  localement afin de préserver une éventuelle mesure.
- `qbo_driver/qbo_driver/listen_whisper_old.py` :
  ancienne implémentation non désignée par les entry points ; le node
  `qbo_listen` utilise `qbo_driver.listen_whisper:main`.
  La recherche de références lors de l'audit n'a relevé aucun appel à
  l'ancienne implémentation. Le launch audio nominal et les tests restent
  inchangés.

Le logger conserve son chemin de sortie `qbo_driver/logs/` et crée
lui-même le répertoire si nécessaire. Les CSV restent ignorés par la
règle du lot 1 ; ils peuvent être régénérés localement sans être suivis.
Aucune modification de `setup.py`, des contrôleurs, des interfaces ou
des services. Les autres anciens moteurs audio, profils et outils de
qualification restent hors de ce lot.

Avant le fast-forward sur Qbo : vérifier la branche et les modifications
des fichiers concernés, copier les deux CSV hors dépôt dans un répertoire
privé et vérifier les copies avec `cmp`. Si l'un des fichiers a été
modifié localement ou est utilisé par le logger, ne pas forcer sa
restauration ni la mise à jour ; examiner l'état avec l'opérateur.
Les trois fichiers Git sont récupérables au commit `8613a33` ou par
revert du commit de retrait. Le retrait du journal du commit courant
ne supprime pas ses versions historiques.

Après intégration : vérifier que les trois chemins ne sont plus suivis,
que les deux services restent actifs, et que les autres modifications
locales sont préservées. Aucun rebuild immédiat requis pour le
fonctionnement en cours. Les résidus éventuels de l'ancien module
dans l'installation seront examinés lors de la qualification finale,
sans nettoyage global du workspace.

## Validation du lot 2

Retour opérateur : fast-forward vers `34f5b99`, CSV copiés hors dépôt et
copies vérifiées, trois chemins retirés du suivi, services systemd actifs.
La sauvegarde locale est temporaire ; traitement lors du nettoyage local.
Les modifications RealSense et le probe QBoard2 local restent préservés.

## Lot 3A — identifiants et configuration de connexion Home Assistant

Le jeton HA révoqué par l'opérateur était encore présent dans le YAML et
dans les valeurs de lancement ; l'adresse de connexion personnelle
apparaissait également dans les exemples. Aucun jeton ni adresse réelle
n'est reproduit ici.

- Le YAML versionné devient un modèle public vide pour la connexion.
  Le packaging installe uniquement ce modèle et non des YAML privés ajoutés
  accidentellement dans le répertoire de configuration.
- Le launch utilise le fichier privé
  `~/.config/qbo_home_assistant/ha_bridge_params.yaml`, ou un
  `params_file` explicite. Les arguments historiques restent disponibles
  comme overrides non vides ; privilégier le fichier privé et ne pas
  passer le jeton en ligne de commande.
- Le modèle n'est pas chargé automatiquement à la place du fichier privé.
  Sans fichier ni anciennes valeurs de connexion explicites, le launch
  refuse de démarrer. Ne pas démarrer avec un fichier privé incomplet ;
  conserver les paramètres de l'opérateur et utiliser un jeton actif
  uniquement lorsque la domotique sera remise en service.
- Conserver les données de connexion utiles dans un fichier privé
  (répertoire 0700, fichier 0600). Ne pas réinstaller ou réutiliser le
  jeton révoqué. Ne pas écraser un fichier privé existant.
- Les exemples HA sont rendus génériques et de nouvelles exclusions ciblent
  les deux noms de configuration locale HA. Le node et ses services ROS
  ne sont pas modifiés.
- Contrôle avant publication : syntaxe Python valide, 5/5 tests de sélection
  du fichier et de compatibilité des overrides réussis avec API launch
  simulée (ROS 2 indisponible dans cet environnement). Vérifier sur Qbo
  avec les véritables bibliothèques ROS, sans démarrage de la connexion HA
  si aucun jeton actif n'est configuré.

## Lot 3B — données domotiques fonctionnelles (en attente)

Le moteur Home Intent charge ses zones, alias, objets, règles de sécurité
et capacités depuis les ressources installées. L'outil de synchronisation
des entités peut écrire dans le package source. Ne pas retirer ou vider
ces fichiers sans copie privée vérifiée et adaptation ciblée de leur
chargement. Préserver également les corpus de tests propres à l'habitation.
Les données nominatives de conversation AIML seront examinées
séparément afin de ne pas invalider les réponses et leurs tests.

Le retrait du contenu actuel ne purge pas les versions historiques.
Aucune réécriture d'historique, suppression de branche ou rotation de
secret n'est effectuée par ce lot.

## Validation du lot 3A

Retour opérateur : commit `0049407`, configuration privée préparée,
5/5 tests avec les bibliothèques ROS de Qbo, compilation sans erreur
et services systemd actifs. Un nouveau jeton a été configuré par
l'opérateur dans le fichier privé ; ne pas le recopier ni le vérifier
dans Git. Pas d'essai de connexion HA revendiqué à ce stade.

## Réalisation du lot 3B — données Home Intent

L'opérateur confirme la copie privée des trois répertoires config,
knowledge et tests avant le retrait Git. Conserver cette copie telle
quelle (y compris les règles de sécurité et les anciens scénarios).
Le guide de référence historique est à sauvegarder également en privé
avant le fast-forward ; sa version originale reste accessible au commit
`0049407`.

- Les sept YAML nominaux sont lus par défaut dans
  `~/qbo_private/home_intent/{config,knowledge}` : aucune recherche
  dans les exemples publics ou le package share. Une ressource manquante
  ou une racine non privée provoque une erreur explicite. Les arguments
  de chemins explicites des constructeurs sont inchangés.
- Seuls les chemins de chargement des classes classifier, extractor,
  resolver et validator ont été adaptés. La logique métier, les règles
  privées, les interfaces ROS, le contrôle d'exécution et le SBE sont
  conservés.
- Les exemples publics portent le suffixe `.example.yaml`, sont
  installés par liste explicite et ne sont jamais utilisés par défaut.
  Les cinq anciennes configurations nominatives, quatre données de
  connaissance (dont l'inventaire HA) et quatre suites YAML historiques
  sont retirées du suivi Git. Les suites sont préservées dans le
  répertoire privé utilisé par le runner. Les exclusions sont ciblées.
- Le synchroniseur HA supprime la copie automatique vers le dépôt source
  et écrit désormais exclusivement des JSON sous le knowledge privé,
  atomiquement avec permissions 0600. Un filtre produit également un
  fichier ; utiliser un nom distinct si nécessaire. L'ancien affichage
  terminal reste disponible et doit rester local.
- Le guide public est actualisé avec des exemples génériques. Les
  ressources de conversation AIML avec références nominatives isolées
  restent à examiner séparément sans changer les contrats de réponse.
- Le build et l'installation précédents peuvent contenir des copies
  historiques de fichiers privés ; vérifier et traiter uniquement les
  résidus identifiés après qualification. Ne pas effacer l'installation
  active ou les répertoires de compilation globalement.
- Contrôles avant publication : syntaxe Python et lecture YAML conformes,
  11/11 tests hors ROS (chemins privés, absence de règle de sécurité,
  quatre composants de lecture, suite privée, restriction et écriture
  atomique des sorties JSON). Valider ensuite sur Qbo avec les fichiers
  réellement sauvegardés, sans émission de commande domotique.

L'historique public reste inchangé ; les suppressions de données actuelles
ne constituent pas une purge historique.

## Validation du lot 3B

Retour opérateur : les 13 fichiers copiés en privé sont identiques aux
originaux, 11/11 tests réussis, build ciblé sans erreur, quatre composants
Home Intent chargés, commit `f0dfb15`, deux services actifs. Cette validation
ne revendique ni connexion HA ni commande réelle. Les anciennes copies
installées et les quelques références nominatives AIML restent à examiner.

## Lot 4 — consolidation documentaire et archives

- Créer un index opérationnel à la racine (`README.md`) sans recopier
  les guides de chaque package.
- Conserver sans déplacer les 52 rapports `audit_*.md` des packages
  Arduqbo (5), Driver (31) et Vision (16). Les rapports restent des preuves
  de qualification, avec leur contexte et leurs chemins historiques.
- Actualiser les guides Bringup et Vision : démarrage systemd / interface
  HTTPS nominal qualifié le 27 décembre, profil VISION réutilisant le
  launch nominal sans follower ni debug, pas de restauration automatique.
- Guide Driver actuel : profils Listen / PicoTTS / AIML et références
  qualifiées. Conserver les trois textes historiques (`Readme.md`,
  `Setup_ListenTalk.md`, `AIML_ARCHITECTURE.md`) à l'identique dans
  `qbo_driver/docs/archive/` ; les deux anciennes entrées redirigent vers
  les guides actuels.
- Déplacer les deux anciens outils Bringup (`qbo_profile.sh` et
  `test_bringup_manager.py`) hors du package Python vers
  `qbo_bringup/docs/archive/legacy-tools/`, en fichiers texte non
  exécutables et avec contenu identique. Ils ne représentent pas des
  probes nominaux de la version actuelle (FULL obsolète ou ancien test
  actif). Aucun changement des tests/probes qualifiés, du manager,
  des contrôleurs, des launchs et des services.
- Reporter les anciens moteurs, configurations et launchs dont l'usage
  local n'est pas arbitré (notamment Talk/Piper, anciennes caméras).
- Aucun rebuild pour ce lot documentaire ; un ancien module de test
  installé peut subsister et sera recherché lors du nettoyage local ciblé.

Retour arrière : les cinq archives préservent les contenus complets ;
le commit de référence antérieur à ce lot est `f0dfb15`.

## Validation du lot 4

Retour opérateur : commit `ad05483`, cinq archives présentes et deux
services actifs. Les modifications locales préexistantes sont conservées.
Aucun rebuild demandé.

## Lot 5 — dépendances externes et probe local

- Déclarer le gitlink `realsense-ros` en tant que sous-module dans
  `.gitmodules`, avec le dépôt amont canonique
  `https://github.com/realsenseai/realsense-ros.git`. Le commit 4.56.3
  `d7b549d324f31906cfc7da29d0db88ec32487f16` a été vérifié en amont et
  reste strictement inchangé. Retirer seulement l'exclusion redondante
  `realsense-ros/` de `.gitignore`.
- Préserver la branche et le fichier launch modifié sur Qbo, ainsi que
  `~/qbo_realsense_4.56.3_local.patch`. Le contenu exact du patch doit être
  contrôlé localement avant une éventuelle intégration Git séparée. Ne pas
  mettre à jour le sous-module, déplacer son répertoire Git, ni réinitialiser
  son checkout. L'initialisation de la configuration du sous-module ne
  touche pas au checkout existant. Voir [D435_setup.md](../qbo_bringup/D435_setup.md).
- USB Cam : référence amont 0.8.1 vérifiée au commit
  `cb2ae6bc0a312de629f84fef933fb3e07dac1ef8`. Maintenir le patch PR #338,
  le script de construction et le test déterministe déjà versionnés, sans
  copier le code amont ni le workspace externe dans Git. Contrôle inverse
  du patch sur le robot et résolution de l'overlay à vérifier ; pas de rebuild
  requis pour cette seule consolidation. Voir [FaceVision_setup.md](../qbo_vision/FaceVision_setup.md).
- `qbo_arduqbo/src/qboard2_probe.py` est non suivi et inaccessible depuis
  GitHub. Examiner statiquement son contenu local avant toute décision ;
  ne pas l'exécuter, l'ignorer, le déplacer ou le supprimer à ce stade.
  Les probes qualifiés `qbo_arduqbo/tools/qboard2_ros_probe.py` et
  `qbo_arduqbo/src/qbo_head_probe.cpp` restent versionnés et inchangés.

Retour arrière Git : revert ciblé du lot 5 si nécessaire. Aucun changement
fonctionnel, de gitlink, de firmware, de service ou d'overlay ; aucune
modification locale du patch RealSense ou du probe demandée.

## Validation du lot 5 et complément — patchs et probe de référence

Retour opérateur : commit `cb7c226`, patch RealSense présent, patch USB Cam
présent, overlay USB Cam correctement résolu et deux services actifs. Les
modifications locales préexistantes sont conservées.

- Le diff exact du launch RealSense fourni par l'opérateur modifie seulement
  les valeurs par défaut de `camera_name` et `camera_namespace` en
  `camera_d435`. Versionner le patch dans
  [tools/realsense](../qbo_vision/tools/realsense/0001-camera-d435-defaults.patch),
  sans modifier le gitlink. Hors robot, application sur le blob amont
  `14f3139c`, résultat `5a482c08` identique au diff local, inversion OK.
  Le patch local `~/qbo_realsense_4.56.3_local.patch` reste protégé.
- Conserver le probe local Python indépendant, utilisé au banc firmware V3
  RC1 (rapport phase 1) : 204 lignes, 8 585 octets, SHA-256
  `315d29a2e02310e836790e879f73ca45f79ba5c7cdfc8bd225c4f5ee6fa12fa5`.
  Le placer à l'identique dans
  [qbo_arduqbo/tools/qboard2_serial_probe.py](../qbo_arduqbo/tools/qboard2_serial_probe.py)
  pour distinguer le banc série du probe ROS et des sources de production.
  Autotest hors matériel : PASS Python wire codec. Attribution d'origine
  à TheCorpora conservée ; le texte de licence firmware mentionné dans le
  script n'est pas inclus dans le dépôt et doit être conservé avec ses sources.
  Aucun essai matériel ni exécution de `--exercise`. Ne pas ouvrir le port série
  concurrent du contrôleur ni utiliser ce probe comme service. Les deux
  autres probes qualifiés restent inchangés.
- Sur Qbo, vérifier l'identité de la copie versionnée avec la copie locale
  `qbo_arduqbo/src/qboard2_probe.py` et réexécuter uniquement l'autotest.
  Si les deux copies sont identiques, la copie locale non suivie sera à
  retirer au lot 6 après accord de l'opérateur. Aucun changement dans le
  build ni dans l'installation en exploitation.

## Validation finale du lot 5 sur Qbo

Retour opérateur : commit `454ebd2`, probes local et versionné identiques,
autotest du codec PASS, patch RealSense versionné PASS, services actifs.
Le probe non suivi a ensuite été placé en quarantaine au lot 6.

## Lot 6 — nettoyage local réversible sur Qbo

- L'opérateur confirme la mise en quarantaine des résidus approuvés et
  du probe local en double dans `~/qbo_cleanup_lot6.AGoZrW` (56 Mo à
  l'issue de la première étape). Le dépôt ne présente plus que la
  modification RealSense volontaire. Les deux services restent actifs.
- Lot 6B : 16 derniers résidus d'audit, 1 005 entrées Colcon et 7 945 entrées
  ROS déplacées (8 966 au total). Les journaux du 19 décembre 2026 et
  suivants, les liens de référence et les fichiers ouverts détectés sont
  préservés. Deux anciens journaux encore ouverts, dont un daté de 1970,
  ne sont pas déplacés. La quarantaine atteint 477 Mo ; les journaux Colcon
  passent de 124 à 12 Mo et les journaux ROS de 284 à 3,8 Mo. Il ne s'agit
  pas encore d'une libération de l'espace disque.
- Lot 6C : l'ancien ensemble Colcon sous `~/qbo_ws/src/{build,install,log}`
  (environ 241 Mo, daté du 19 décembre) est déplacé ensemble dans
  `old_colcon_src/` après contrôles de références et de fichiers ouverts.
  L'opérateur confirme la résolution correcte des packages dans l'installation
  nominale, de USB Cam dans son overlay, et les services actifs. Les répertoires
  `~/qbo_ws/{build,install,log}` restent en place.
- Dernier inventaire : trois copies obsolètes de `test_bringup_manager.py`
  (dont un cache Python) dans le build/install Bringup ; neuf fichiers
  historiques Home Intent dans le share installé (les cinq YAML config,
  trois YAML knowledge et `ha_entities.json`). Les modèles publics restent
  intacts. Le modèle public HA installé est conforme à la source ; aucun
  `secret.yaml` ou `ha_bridge_params.local.yaml` trouvé dans les chemins
  inspectés. Ne pas recopier le contenu privé dans cette documentation.
- Le code Home Intent actuel charge les données privées, sans fallback
  dans le share installé. Après contrôle de présence des neuf copies privées,
  d'absence de fichiers ouverts et de graphe nominal IDLE, mettre en quarantaine
  seulement les douze chemins obsolètes identifiés, sans reconstruire ni
  supprimer l'installation nominale. Comparer les copies sans afficher leur
  contenu ; une différence éventuelle reste à arbitrer avant suppression.
- Les deux sauvegardes Phase 2B sont d'anciennes copies Colcon de Bringup/
  Interface (`qbo_phase2b_backup_NAopnHFQ` et `qbo_phase2b_failed_7m9rcexK`),
  sans usage nominal identifié ; conserver temporairement en quarantaine.
  Le manifeste enregistre les chemins exacts pour un retour arrière ciblé.

## Lot 7 — protocole de qualification groupée

Après la dernière mise en quarantaine, vérifier dans un graphe nominal IDLE
sans SBE ni autre contrôleur :

- 5 tests de sélection de configuration privée HA et 11 tests de ressources
  privées Home Intent ; charger les quatre composants Home Intent à partir
  des ressources privées réelles, sans envoyer de commande domotique.
- 42 tests Bringup (verrou, processus, politique et dépendances) ; 10 tests
  du contrôle HTTPS et des commandes Interface avec fixtures locales.
  Autotest du probe série QBoard2 sans ouverture du port.
- Vérifier le commit courant, l'absence de cache Python suivi, les préfixes
  ROS, les deux services actifs et activés, les patchs RealSense et USB Cam,
  et les ressources privées. Ne pas afficher les secrets.
- Probe HTTPS `qbo_interface/scripts/probe_phase3b2.py` sans `--exercise`,
  22 contrôles attendus, IDLE et accès autorisé/révoqué. Ce probe utilise
  une session de maintenance et vérifie les refus et STATUS ; ne déclenche
  pas de commande matérielle valide.
- Aucun rebuild général ni audit matériel répété pour les modifications
  documentaires et la mise en quarantaine ; les lots 3A/3B ont déjà été
  compilés sur Qbo. Examiner de façon ciblée tout échec avant intégration.

La suppression finale de la quarantaine et des sauvegardes doit attendre
la confirmation opérateur de cette qualification et l'arbitrage des
éventuelles copies privées divergentes. Aucun secret ni historique Git
réécrit ; les données personnelles historiques et les références AIML
nominatives restent des sujets séparés.

## Validation finale — 27 décembre 2026

Retour opérateur sur `dd4b10f` : dernière étape de nettoyage local et
qualification groupée confirmées. 68 tests logiciels réussis (5 HA,
11 Home Intent, 42 Bringup, 10 Interface) ; probe HTTPS réel sans
`--exercise` : **22/22**. Manager IDLE, cinq profils arrêtés, NAVIGATION
non disponible, interlocks prêts ; authentification, refus des commandes
invalides, consultation STATUS et révocation de session validés. Aucune
mutation matérielle valide envoyée par le probe. Les deux services
systemd sont actifs selon l'opérateur. Autorisation opérateur explicite
pour fusionner la branche sur `main` et purger les sauvegardes temporaires
approuvées. Aucun nouvel audit de fonctionnement matériel ou essai de
commande domotique réelle revendiqué.

La dernière mise en quarantaine des douze copies obsolètes et des deux
sauvegardes Phase 2B est rapportée conforme par l'opérateur ; le détail de
la comparaison des neuf fichiers privés n'a pas été retransmis. Avant
purge, vérifier à nouveau leur présence et identité par rapport aux copies
privées opérationnelles ; une différence ou un fichier manquant bloque
la purge jusqu'à arbitrage. Ne jamais afficher leurs contenus.

Revue finale GitHub par rapport à `b7a9a47` : aucun fichier Python compilé
suivi ; aucun changement de `qbo_social`, `qbo_msgs`, `qbo_interface`,
`qbo_respeaker`, des services systemd, des rapports d'audit ou de la référence
RealSense. Les outils de l'overlay USB Cam sont inchangés. La fusion conserve
l'historique et la branche de consolidation ; aucune suppression de branche ou
réécriture d'historique.

## Nettoyage local après qualification et traitement des sauvegardes

La qualification finale et l'accord de purge sont acquis. Deux répertoires
locaux exacts ont été identifiés et sont sélectionnés pour la suppression
sur Qbo, sous réserve du contrôle final de leur contenu privé, de leur
absence d'utilisation et de la confirmation de l'opérateur dans le terminal :

- `/home/qbo-v2/qbo_cleanup_lot2.Hyeylm` : archive des CSV du lot 2.
- `/home/qbo-v2/qbo_cleanup_lot6.AGoZrW` : quarantaine des audits,
  anciens journaux, de l'ancien workspace Colcon sous src, du probe local
  en double, des copies historiques installées et des sauvegardes Phase 2B.

Le manifeste et le plan local indiquent les chemins exacts déplacés.
La suppression est irréversible et n'est pas exécutée depuis GitHub ;
son résultat doit être confirmé par l'opérateur sur Qbo. Ne pas utiliser
de glob, ne pas suivre de lien symbolique et ne pas supprimer un point de
montage. Conserver toute copie privée divergente jusqu'à décision explicite.

Préserver les répertoires privés opérationnels (`qbo_private/home_intent`,
`qbo_private/vision`, configurations privées HA et interface), les
modèles, venvs, correctifs caméra, sources/archives firmware et les
sauvegardes nécessaires. Le guide Home Intent historique privé est une
archive documentaire, à distinguer du dataset opérationnel.

## Suite du chantier

| Lot | Périmètre | État |
| --- | --- | --- |
| 1 | Documentation, caches Python, exclusions Git | Validé sur Qbo (8613a33) |
| 2 | Deux CSV générés et ancienne implémentation Whisper | Validé sur Qbo (34f5b99), CSV archivés |
| 3 | Configurations personnelles et ancien jeton révoqué | 3A et 3B validés sur Qbo (f0dfb15) |
| 4 | Consolidation des documents historiques et outils de qualification | Validé sur Qbo (ad05483) |
| 5 | Sous-module RealSense, overlay USB Cam et probe QBoard2 local | Validé sur Qbo (454ebd2) |
| 6 | Résidus locaux validés par l'opérateur | Mise en quarantaine et vérifications confirmées ; purge autorisée et à exécuter sur Qbo après contrôles |
| 7 | Qualification groupée, bilan et fusion | 68/68 tests, HTTPS 22/22 en IDLE sur dd4b10f ; fusion autorisée |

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

## Sujets différés et contrôle après fusion

- Vérifier sur Qbo le passage sur `main`, le commit de fusion et la seule
  modification RealSense volontaire. Contrôler les deux services et le
  résultat de la purge locale ; pas de rebuild pour la seule fusion.
- L'ancienne interface de `qbo_social`, les références nominatives AIML,
  l'audit approfondi du SBE et les copies historiques de données dans Git
  relèvent de décisions séparées. La rotation de l'ancien jeton HA est
  rapportée par l'opérateur ; aucune réécriture d'historique autorisée.
- Si nécessaire, revenir sur une modification Git via un revert ciblé après
  validation, jamais par effacement global de branches ou du workspace.
