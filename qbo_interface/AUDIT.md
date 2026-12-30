# Audit qbo_interface

## 0 — Constat initial et décisions (2026-12-26)

Référence de l'audit en lecture seule : `0bed500` sur
`feat/bringup-reliability`. Base de migration approuvée : `6aa3a66` de
`main` (Bringup intégré, aucune modification de code depuis la qualification
matérielle `f5f05a6`). Branche dédiée : `feat/interface-independence`.

### Inventaire et constats

Le dashboard historique est dans `qbo_social/qbo_social/app_qbo.py`
(aiohttp, executor ROS 2 et boucle asyncio, HTTP + WebSocket, état complet
chaque seconde) et `static/{index.html,dashboard.js,style.css,img/*}`.
Il n'est pas un node lancé par social.launch.py et ne dépend pas directement
des classes Python du SBE. Les topics SBE et les chemins de commande
conditionnent toutefois son utilisation.

Interfaces historiques : `/diagnostics` (DiagnosticArray), `/qbo_social/world_state`
(WorldState), `/qbo_social/events` (SocialEvent), `/qbo_social/intent` et
`/qbo_social/intent_raw` (BehaviorIntent), `/qbo_social/decision_trace`
(DecisionTrace). Client GetParameters du SystemModeManager pour active_profile ;
publication des commandes sur events et intent.

| Constat avéré | Orientation |
|---|---|
| Intent direct vers Action Executor, contournant le filtre SBE | Supprimer le chemin générique de commande ; maintenance directe seulement après validation |
| Profil unique lu une fois, ancienne commande NAVIGATION | Utiliser le contrat ManageProfile sans modifier le manager (phase 3) |
| OK/WARN confondus, écrasement par hardware_id, absence de fraîcheur | Diagnostics natifs et états indépendants ; correction complète phase 2 |
| Mesures absentes converties en zéro, charge et autonomie non fiables | Pas de valeur inventée ; exploiter les diagnostics des producteurs |
| Succès à la publication, réponses WS traitées comme états | Messages typés, résultat réel, refus, non-répétition (phase 3/4) |
| Chemins statiques relatifs, pas d'exécutable installé | Installation ament et résolution via ament_index |
| État partagé, fermeture du serveur/executor incomplète | Propriétaire de l'état unique, snapshots et arrêt contrôlé |
| Écoute 0.0.0.0 sans auth ni contrôle d'origine, HTML construit depuis des données | Loopback initial ; sécurité réseau et commandes qualifiées avant exposition |
| VISION nominal sans follower ; carte 3D/actions historiques dépendent du follower | Ne pas activer implicitement de mouvement ; utiliser les observations natives lors d'une phase dédiée |
| STOP_SPEAKING SBE est un placeholder | Ne pas promettre une action indisponible |

Architecture retenue : `qbo_interface` supervise et transmet les demandes
opérateur, `qbo_bringup` exécute et supervise les profils, `qbo_social` décide
des comportements, Linux/systemd supervise les services. Le SBE viendra en
dernier, l'interface doit être utilisable entièrement sans lui. Aucun changement
des contrôleurs, messages ou autres packages sans justification et accord.
Pas de SMACH, pas de réécriture graphique. Pas de lancement automatique de
profil au boot.

| Phase | Objectif / critère principal |
|---|---|
| 1 | Migration et packaging ; serveur seul, lecture seule, arrêt propre |
| 2 | Supervision native, fraîcheur et distinction absence/panne/arrêt |
| 3 | ManageProfile, résultats réels, états et dépendances ; NAVIGATION bloqué |
| 4 | Maintenance via interfaces natives, tests autorisés sans SBE |
| 5 | Observation SBE et stratégie de non-conflit |
| 6 | Qualification sécurité, accès réseau, robustesse et charge |
| 7 | Deux unités systemd indépendantes ; manager IDLE au boot |
| 8 | Qualification matérielle finale, documentation et revue avant fusion |

Les protections sont mises en place avant l'autorisation des commandes
physiques ; la phase 6 en est la qualification complète.

## 1 — Migration indépendante en lecture seule (2026-12-26)

### 1A — Base et périmètre

Création de la branche depuis `6aa3a66` après validation opérateur. Version
`0.2.0` proposée pour le package (ancienne version réservée : 0.1.1).
Le code d'origine reste dans qbo_social, à l'identique. Les cinq images sont
reprises par leurs blobs Git d'origine. Le style et les cartes historiques
sont conservés ; la bannière de phase 1, les boutons désactivés et les données
initiales inconnues évitent d'afficher des capacités non disponibles.

### 1B — Implémentation

- Entrée `qbo_interface_web`, launch et paramètres installés.
- Ressources statiques dans le share ament, résolution par
  get_package_share_directory, indépendamment du cwd.
- Séparation limitée du transport HTTP/WebSocket (web_server.py) et du
  collecteur ROS, permettant des tests réseau réels sans ROS.
- Aucun client de service ni publisher applicatif. Abonnements natifs et
  SBE facultatifs en lecture seule. Suppression du GetParameters vers SBE.
- Snapshot copié côté executor mono-thread, puis transmis à asyncio ;
  dernier snapshot sérialisé seulement. Diffusion nominale à 1 Hz, clients
  photographiés avant diffusion, arrêt HTTP et executor coordonné.
- Les messages clients sont refusés sans décodage de commandes et sans
  appel ROS. Distinction snapshot / command_result dans le navigateur.
- Loopback strict 127.0.0.1 (port 8080 configurable), accès par tunnel SSH,
  contrôle Host/Origin. Pas d'authentification de l'application à cette phase ;
  pas d'exposition LAN ni publique.
- Les valeurs non reçues sont null ; WARN et STALE ne sont plus confondus
  avec OK. La vue est encore provisoire : dernier niveau par hardware_id,
  sans agrégation ni péremption, pas de profil exploitable. Le pourcentage
  de charge n'est pas déduit de la tension LiFePO4. La session sociale et la
  carte restent des observations historiques à requalifier.
- Le serveur ne diffuse plus le payload brut entier des événements ;
  textes embarqués dans les templates HTML échappés.

### 1C — Vérifications hors Qbo et limites

Vérifications effectuées hors Qbo (Python 3.12.16, aiohttp 3.14.5, setuptools
84.2.1 ; ROS 2 absent de cet environnement) :
- Syntaxe Python et JavaScript : OK.
- 7/7 tests unittest HTTP/WebSocket : HTTP et ressources exactes, tous les
  boutons historiques désactivés, état initial, refus de messages, deux clients,
  reconnexion, contrôle Host/Origin et fermeture.
- 3/3 tests JavaScript (DOM/WebSocket simulés, Node.js) : état initial,
  WARN et échappement de texte, réponse typée et blocage de l'envoi.
- Installation setuptools dans un répertoire temporaire : exécutable,
  métadonnées, paramètres, launch, docs et huit fichiers statiques présents.
- Probe 18/18 sur l'application installée avec substituts ROS locaux et sockets
  réels ; SIGINT puis relance et SIGTERM : sortie 0 et listener absent après
  chacun. Un contrôle initial par bind seul a rencontré TCP TIME_WAIT ; le
  contrôle corrigé par connexion confirme l'absence de listener et la relance.
  Les substituts ROS ne lancent aucun node ou publisher réel.

Ces tests ne valident pas Humble, colcon sur le Jetson, ses versions de
dépendances, les contrôleurs ou le SBE. La qualification de l'interface et
du cycle de vie réel ROS a ensuite été vérifiée sur Qbo (voir 1E).

### 1D — Protocole de qualification opérateur

Conditions : anciennes unités systemd inactives, aucun profil ni SBE ni
manager ni ancien serveur web lancé, robot immobile et en sécurité.
Aucun démarrage de contrôleur, aucune action physique. Voir README pour les
commandes exactes de compilation classique et de démarrage.

1. Vérifier branche, commit et dépendance aiohttp ; compilation ciblée.
2. Vérifier le point d'entrée et le launch installé, y compris depuis un cwd
   différent de src. Le graphe ne doit contenir que qbo_interface_web
   (hors infra ROS). Aucun publisher/serveur de commande applicative.
3. Vérifier le listener 127.0.0.1:8080, pas 0.0.0.0.
4. Exécuter scripts/probe_phase1.py : HTTP/ressources, état initial absent,
   rafraîchissement, deux connexions, rejet du probe non opérationnel,
   reconnexion. Conserver la sortie.
5. Ouvrir depuis le poste opérateur par tunnel SSH ; vérifier les cartes
   et les deux onglets conservés, commandes grisées, aucune erreur console.
6. Arrêter le launch par Ctrl+C. Vérifier disparition du node, du listener
   et de l'exécutable ; relancer une fois et arrêter proprement.
7. Consigner les résultats terrain et seulement alors valider la phase 1.

Aucun changement systemd pendant cette phase. Ne pas lancer le manager ou
le SBE pour satisfaire un test. Ne pas effectuer de coupure QBoard3.

### 1E — Résultats de qualification sur Qbo (2026-12-26)

Référence de code réellement compilée et testée : `b3e96a8`
(`feat/interface-independence`), package 0.2.0. Plateforme réelle :
A608 / Jetson Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
Résultats rapportés par l'opérateur (sorties terminal et captures dans
la discussion de qualification).

| Contrôle | Résultat observé |
|---|---|
| Dépendance Python | aiohttp 3.13.5 |
| Compilation classique ciblée | 1 package terminé ; qbo_interface 2,07 s, total 2,43 s, aucune erreur |
| Exécutable installé | qbo_interface qbo_interface_web |
| Premier lancement | Échec StopIteration du wrapper console_scripts ; résolution ci-dessous |
| Lancement après correction | Node démarré sans erreur rapportée ; PID initial 70419 |
| Graphe ROS 2 | Seul /qbo_interface_web, sans manager, profil ni SBE |
| Listener | 127.0.0.1:8080, port ROS 8080 |
| Probe initial HTTP / WebSocket | 18/18, code retour 0 |
| Affichage navigateur | Dashboard et Actions conservés, connecté / lecture seule ; commandes grisées, valeurs inconnues non inventées |
| Arrêt contrôlé | Absence de processus résiduel confirmée par l'opérateur |
| Relance | Reconnexion automatique du navigateur confirmée |
| Probe après relance | 18/18, code retour 0 |

**Anomalie d'installation résolue.** Les métadonnées Python
`qbo_interface-0.1.1-py3.10.egg-info` et
`qbo_interface-0.2.0-py3.10.egg-info` étaient simultanément présentes
dans `install/qbo_interface/lib/python3.10/site-packages`. Le wrapper
utilisait /usr/bin/python3 ; importlib.metadata sélectionnait 0.1.1,
sans entry point, alors que 0.2.0 déclarait correctement
`qbo_interface_web = qbo_interface.app_qbo:main`. L'ancien egg-info a
été écarté de l'installation ; la sélection de 0.2.0 et le démarrage ont
été confirmés par l'opérateur. Aucun changement de code ni de dépendance
n'a été nécessaire. Procédure de diagnostic et sauvegarde dans README.

**Graphe ROS observé.** Six abonnements : /diagnostics (DiagnosticArray)
et les cinq topics SBE /qbo_social/decision_trace, /events, /intent,
/intent_raw, /world_state (tous sous /qbo_social). Deux publishers
standard ROS /parameter_events et /rosout, six services standard de
paramètres, aucun client de service, aucun serveur/client d'action.
Aucun publisher ou service applicatif de pilotage du robot.

**Détail du probe (18 contrôles, deux exécutions réussies).**
HTTP /, bannière lecture seule, CSS, JS, cinq images (QboAvatar.png,
QboAvatar2.png, faceRecog.png, objRecog.png, qbo_webi.png) ;
snapshot lecture seule, absence de données SBE et de diagnostics matériels,
tension batterie inconnue, température CPU non inventée, second client,
rafraîchissement du snapshot ROS, rejet des commandes et reconnexion.
Les deux résultats sont 18/18, code retour 0 : il s'agit de deux passages
du même scénario, pas de 36 contrôles distincts.

**Décision : phase 1 validée sur Qbo dans son périmètre.** Le serveur
seul est utilisable sans SBE et sans Bringup, les assets historiques
s'affichent, la lecture seule et le cycle arrêt/relance sont confirmés.
La durée d'arrêt, la sortie détaillée du launch à l'arrêt et l'inspection
de la console JavaScript n'ont pas fait l'objet de mesures ou résultats
transmis. Les essais SIGTERM hors Qbo restent des essais hors matériel.

Aucune qualification de la réception des diagnostics matériels, de la
gestion des profils, des commandes physiques, du SBE en fonctionnement,
des services systemd ou de l'accès réseau direct n'est déduite de cette
phase. Le loopback et la lecture seule restent en vigueur. Aucun
profil matériel n'a été lancé ; aucun autre package ni firmware n'a
été modifié. La prochaine étape est la supervision native en lecture
seule (phase 2).

## 2 — Supervision technique autonome

Phase 2A approuvée après la clôture documentaire 2f79f06 (branche
feat/interface-independence). L'opérateur valide le principe des
panneaux repliables pour les diagnostics détaillés (2B) ; les libellés
visuels français/anglais seront discutés alors, en préservant les vrais
noms ROS dans les données. Le SBE reste optionnel et aucun profil ni action
physique n'est activé. La version du package reste 0.2.0 pendant l'itération.

### 2A — Contrat et réalisation

Constat dans le code des producteurs : Qboard_1 partage Base Status /
Sensors Status ; Qboard_5 partage Nose Status / Mouth Status. Les deux
servomoteurs partagent qbo_dynamixel. orin-nx-16g publie A608 Power,
A608 Temp, A608 Fan/RAM/CPU, A608 Network, A608 Storage et A608 System.
Une simple table indexée par hardware_id pouvait donc masquer une erreur.

- Nouveau module pur Python `diagnostics.py`, consommé par l'unique
  collecteur ROS existant (abonnement /diagnostics inchangé). Pas de
  node, service, topic ou dépendance tierce supplémentaire. L'utilisation
  du descripteur standard ROS ParameterDescriptor est déclarée dans
  package.xml (rcl_interfaces, déjà fourni avec ROS).
- Un enregistrement par couple exact (hardware_id, name), y compris nom
  avec hardware_id vide. Conserve les niveaux natifs, messages, paires
  clé/valeur (même doublons) ; un tableau ROS partiel ne supprime pas les
  autres tâches. Le cache ne stocke pas d'historique.
- À chaque snapshot (1 Hz), calcule l'ancienneté de réception locale à
  partir de monotonic(), indépendamment de l'horloge ROS et du header.
  Le paramètre de démarrage diagnostic_stale_after_s = 10.0 seconds est
  en lecture seule (positif et fini) ; frais si age < seuil. Cette valeur
  initiale configurable sera confrontée aux périodes effectives.
- Niveau natif 0/1/2/3 = OK/WARN/ERROR/STALE ; une valeur non reconnue
  donne INVALID, jamais OK. Un STALE émis récemment a expired=false ;
  expiration locale conduit à state=STALE sans modifier le niveau natif.
  Les données de chaque tâche reprennent automatiquement à la réception.
- Limite de 256 identités, éviction de la moins récemment reçue et compteur
  d'évictions. Pas de limite de taille par message ROS dans cette phase ;
  une identité strictement identique provenant de deux publishers ne
  peut pas être distinguée par DiagnosticStatus seul.
- Contrat JSON additif : diagnostics = {stale_after_s, evictions, entries}.
  Chaque entry : hardware_id, name, level (entier natif ou null),
  message, values (liste de {key,value}), age_s, expired, state.
  Les snapshots restent détachés de l'état mutable et en lecture seule.
  La table nodes historique (hardware_id -> niveau numérique ou null)
  est une synthèse des seules tâches observées : ERROR frais > WARN
  frais > STALE > INVALID > OK. Le niveau null dans nodes signifie
  INVALID ; les tâches sans hardware_id restent dans entries, non
  dans cette synthèse. Le tableau HTML signale les tâches anciennes
  ou invalides même si un ERROR/WARN frais est prioritaire.
- Les mesures sont recalculées depuis les contrats exacts Qboard_3
  (Battery Status) et orin-nx-16g (A608 Temp, A608 Fan/RAM/CPU,
  A608 Power) ; accepte le préfixe de nom de tâche diagnostic_updater.
  Aucun mélange de Voltage batterie et servo. Une valeur finie avec
  unité attendue est admise pour une tâche fraîche OK/WARN/ERROR
  (un véritable ERROR peut être dû à une mesure valide hors seuil) ;
  STALE/INVALID, clé absente, doublon de clé, tâche ambiguë ou valeur
  invalide donnent null. Pas de seuil métier recalculé dans l'interface.
  La durée de fonctionnement batterie reste null (non publiée par
  QBoard3), pas de SoC estimé. Nouveaux champs batterie :
  external_power, power_pc, power_qboard (booléen ou null).
- L'interface graphique conserve les cartes, les actions bloquées et
  le transport aiohttp ; seuls la bannière, les intitulés de synthèse
  et la signalisation des données périmées/invalides sont adaptés.
  Le regroupement détaillé, les libellés, les états d'activation et
  l'exploitation du Bringup Manager restent aux phases 2B/2C.
  Aucun appel ManageProfile. Une synthèse OK ne signifie pas que toutes
  les tâches attendues sont présentes. Le SBE n'est pas utilisé pour
  la supervision native.

### 2A — Vérifications hors robot

Python 3.12.16 / aiohttp 3.14.5 / Node.js 24.24.0, sans installation ROS :
- 25/25 tests Python : 7 de phase 1, 17 tests unitaires diagnostics et
  1 test de transport de snapshot diagnostic par WebSocket réel.
- 4/4 tests JavaScript (DOM simulé), dont le nouveau contrôle d'affichage
  ERROR + STALE et niveau invalide.
- Compilation syntaxique Python et contrôle JavaScript : OK.
- Installation pip locale sans accès réseau ni ROS : module diagnostics.py
  présent dans le package installé (ne valide pas colcon/Humble sur Qbo).
- App réelle QboDashboardNode et aiohttp avec substituts locaux uniquement
  pour les imports, le graphe et les publications ROS : probe phase 1
  18/18 et nouveau probe phase 2A 13/13, codes 0. Sockets HTTP/WebSocket
  réels ; ce n'est pas un test DDS ou Humble.
- Le probe phase 2A utilise uniquement DiagnosticArray sur /diagnostics,
  avec données synthétiques, dans ROS_DOMAIN_ID=77 et ROS_LOCALHOST_ONLY=1.
  Vérifie les participants et endpoints attendus avant chaque publication,
  sans envoyer de commande. Les 13 contrôles couvrent séparation des
  tâches, niveaux réels, valeurs null, tableaux partiels, expiration
  indépendante, STALE natif et reprise.

### 2A — Protocole de qualification sur Qbo

Suivre le protocole README : arrêter le serveur précédent, compiler
classiquement, lancer uniquement l'interface dans le domaine DDS de test
77 (localhost), vérifier le graphe, probe phase 1 (18/18), probe phase 2A
(13/13), arrêt propre. Récupérer les deux logs et résultats.
Il s'agit de réception ROS réelle avec données synthétiques, sans test de
contrôleurs physiques. L'interface reste accessible sans le SBE, et toute
action demeure bloquée. Aucun test de profil, démarrage automatique ni
modification d'un autre package. La cadence réelle des producteurs et
les comportements physiques seront vérifiés lors d'un protocole distinct.


### 2A — Premier essai ROS et durcissement du probe (2026-12-26)

Sur le commit 4b95067, l'opérateur confirme une compilation classique
sans erreur et une non-régression phase 1 de 18/18. Le probe phase 2A
échoue immédiatement avec « Unexpected /diagnostics endpoint; refusing
synthetic publication », code 1. Le garde-fou a refusé la publication
synthétique ; la réception de diagnostics n'est donc pas qualifiée.

Contre-vérification dans le domaine 77/localhost : un node temporaire
du même nom crée le publisher sans jamais publier. Six observations
à une seconde d'intervalle, toutes identiques dès la première :
- nodes : qbo_interface_phase2a_probe et qbo_interface_web,
  tous deux dans le namespace / ;
- unique subscriber /diagnostics : qbo_interface_web (/).
- unique publisher /diagnostics : qbo_interface_phase2a_probe (/).
- subscriptions appariées : 1.

Ces résultats ne montrent ni endpoint étranger persistant ni erreur de
namespace. Une incohérence transitoire de découverte DDS lors du
premier lancement est plausible mais non démontrée : l'ancien message
d'erreur ne contenait pas l'identité de l'endpoint refusé.

Correction limitée à scripts/probe_phase2a.py : attendre le graphe exact
pendant au moins une seconde (observations toutes les 0,2 s, délai
maximal 8 s), journaliser les identités à chaque changement et afficher
les observations en cas de refus. Zéro publication pendant cette
attente. Vérification stricte immédiatement avant chaque publication,
sans réessai, y compris nombre d'endpoints (les doublons ne sont plus
masqués par les ensembles) et une seule subscription appariée.
L'isolation du domaine et les autres vérifications restent inchangées.
Ce contrôle du graphe observé ne constitue pas un mécanisme d'isolation
DDS supplémentaire ni une preuve de l'absence de participant non découvert.

Six tests supplémentaires du garde-fou hors ROS : découverte transitoire,
graphe instable, endpoint étranger persistant, doublons, changement
après stabilisation et absence du node attendu. 31/31 tests Python au
total, 4/4 JS ; probes 18/18 et 13/13 avec substituts ROS locaux et sockets
réels. Aucun code du serveur ou package matériel modifié.
Requalification : récupérer le commit du probe depuis la branche,
sans recompilation ni modification d'une unité systemd. Relancer le
probe 2A avec le serveur seul dans le domaine 77 ; redémarrer d'abord
le serveur si des diagnostics synthétiques sont encore présents.
Qualification sur Qbo en attente du nouveau résultat.


### 2A — Résultat sur Qbo et analyse des incidents (2026-12-26)

Références : serveur compilé sur 4b95067, probe corrigé sur 1bf3d57.
L'opérateur confirme la non-régression phase 1 de 18/18 (code 0) en
conditions initiales, puis un résultat de 13/13, code retour 0, pour
le probe 2A dans le domaine ROS 77/localhost avec ROS 2 Humble réel.

**Découverte DDS.** Lors de l'essai corrigé initial, le probe voit
uniquement son propre node et publisher : matched=0, aucun subscriber ;
il refuse la publication. Le serveur PID 108181 est pourtant en écoute
sur 127.0.0.1:8080. La vérification de /proc/108181/environ ne trouve
ni ROS_DOMAIN_ID ni ROS_LOCALHOST_ONLY ; aucun node n'est visible
dans le domaine 77. Le serveur n'était donc pas lancé dans le même
environnement ROS de test. Après relancement dans ce domaine, le graphe
contient /qbo_interface_web, le probe découvre les deux participants
attendus et une subscription appariée.

**Anomalie transitoire observée réellement.** Après le probe réussi,
l'opérateur répète l'inspection sans publication : à l'observation 0,
le subscriber est identifié par _NODE_NAME_UNKNOWN_ /
_NODE_NAMESPACE_UNKNOWN_, alors que matched=1 et que le node interface
n'est pas encore affiché dans la liste des nodes. Dès l'observation 1
(une seconde plus tard) et jusqu'à l'observation 5, nom, namespace,
deux nodes et endpoints sont corrects. La découverte peut donc effectivement
être momentanément incomplète sur ce Jetson. Cette observation rend
plausible la cause du premier refus, sans prouver que ce premier endpoint
inattendu était exactement le même. L'attente de stabilisation est
justifiée et le refus lorsque le graphe reste incomplet a fonctionné.

**Qualification fonctionnelle du chemin ROS → WebSocket : 13/13, code 0.**
Les contrôles réellement passés sont :
1. Graphe ROS et endpoints isolés.
2. État initial vide, sans SBE et lecture seule.
3. Deux tâches distinctes sur Qboard_1.
4. Conservation d'un ERROR frais malgré un OK sur le même hardware.
5. Extraction des mesures synthétiques et indicateurs batterie.
6. Remplacement des valeurs invalides ou omises.
7. Conservation des tâches dans un tableau partiel.
8. WARN frais et retour de la mesure.
9. STALE indépendant, niveau WARN natif conservé.
10. Péremption des mesures sans nouvelle publication.
11. STALE natif distinct d'une expiration locale.
12. Récupération sans redémarrer l'interface.
13. Absence de SBE et d'éviction.

**Répétition des probes sans réinitialisation.** Après ce succès, un
second passage phase 1 donne 17/18, code 1, avec seul échec
"no hardware diagnoses" ; la batterie et la température CPU sont
redevenues inconnues. Puis le probe 2A refuse son état initial
"empty initial diagnostics, no SBE and read-only", code 1, après
validation du graphe. Ce résultat est cohérent avec le cache conçu
en 2A : il conserve les diagnostics synthétiques reçus (qui deviennent
STALE à expiration), sans conserver de valeur actuelle périmée.
Aucune nouvelle publication du second probe 2A. Les conditions
initiales de répétition n'étaient pas satisfaites ; ces deux passages
ne remettent pas en cause les résultats obtenus sur cache vide.
Le protocole README précise désormais l'ordre des essais et la
réinitialisation seulement si l'on souhaite répéter la séquence.

**Décision : réception, gestion et fraîcheur des diagnostics synthétiques
validées sur ROS 2 Humble réel, sans dépendance au SBE.** Aucun besoin
de répéter les deux probes réussis sur le même code. Le retour à
l'environnement habituel par arrêt contrôlé du serveur de test et
absence de résidus reste à confirmer par l'opérateur. Les fréquences
réelles des producteurs, les états d'activation, les diagnostics
physiques et les détails de la présentation attendent les étapes
suivantes. Le domaine 77 est uniquement un outil d'isolation des
essais synthétiques et n'est pas une nouvelle exigence d'exploitation
du robot. Aucun changement de code dans ce commit documentaire.

### 2A — Clôture de la qualification (2026-12-26)

L'opérateur confirme, sur la référence documentaire ec88f12 :
arrêt contrôlé sans processus résiduel, retrait des variables de test
ROS_DOMAIN_ID et ROS_LOCALHOST_ONLY. Les probes sur cache initialement
vide donnent 18/18 (phase 1) et 13/13 (phase 2A sur le chemin ROS
Humble → WebSocket réel avec diagnostics synthétiques). Les incidents
de découverte et les répétitions sur cache non vide ont été analysés
ci-dessus. **Phase 2A validée dans ce périmètre et clôturée.**
Les diagnostics des véritables contrôleurs et leur cadence restent à
qualifier séparément ; aucune action physique ni profil lancé.
Phase 2B (panneaux repliables et présentation des données techniques)
approuvée par l'opérateur.


## 2B — Panneaux repliables et données techniques

Base b5c99c8 : qualification 2A clôturée. Opérateur valide le principe
des panneaux repliables et propose un essai avec manager puis MINIMAL.
Pas de modification de node ROS, cache, protocole WebSocket, launch,
configuration, dépendance, autres packages ou services systemd.

### Réalisation

- Nouveau static/diagnostic_panels.js : familles visuelles et tâches
  connues selon les contrats des producteurs. Les identifiants et noms
  exacts reçus restent exposés dans les détails. Les contrôleurs partagés
  (Qboard_1/Qboard_5/Dynamixel/Jetson) affichent toutes leurs tâches et
  leurs états sans recalculer la sévérité ; compte par état, y compris
  tâches attendues non reçues. Le nom natif qbo_listen est utilisé pour
  la famille audio même si son hardware_id PulseAudio varie. AIML
  accepte les deux noms de tâche existants ; les diagnostics sans
  hardware_id et les producteurs inconnus restent visibles.
- Familles et contrôleurs repliables (details/summary natifs, familles
  ouvertes et contrôleurs fermés au départ), noeuds DOM stables à 1 Hz ;
  état des replis conservé lors des snapshots et reconnexions, pas de
  commande réseau lors d'un clic. Les contenus ROS non fiables sont
  échappés. Les détails ouverts montrent niveau natif et effectif,
  âge, cause de STALE, message, paires clé/valeur sans fusion. Les
  valeurs périmées restent consultables comme dernier diagnostic,
  mais les mesures courantes restent null dans la carte technique.
- Le catalogue n'est ni une liste des profils ni une preuve de la
  disponibilité d'une capacité : une tâche non reçue n'est pas
  déclarée arrêtée. Un flag Disabled réellement publié est visible
  dans les valeurs System, sans interprétation anticipée. Le manager
  et ses profils restent dans AUTRES DIAGNOSTICS (2C à venir).
- Carte technique en tête de la colonne gauche, piles gauche/droite
  indépendantes pour éviter de redimensionner les autres panneaux au
  dépliage. Ajout des indicateurs CPU Load, External Power, Power PC,
  Power Qboard ; suppression de la jauge batterie sans SoC publié
  et du Runtime non publié. Style historique, bandeau, assets,
  onglets et commandes désactivées préservés. En cas de coupure
  WebSocket, les données conservées sont signalées non actualisées.
  Reconnexion et sérialisation identiques à la phase précédente.
- Nouveau probe_phase2b.py, exclusivement récepteur HTTP/WebSocket :
  8 contrôles, dont inventaire natif et fraîcheur de réception
  du manager et des 4 producteurs principaux du profil MINIMAL.
  Ne lance rien, n'importe pas ROS, n'envoie aucun message WebSocket,
  n'interprète pas WARN/ERROR comme une réussite matérielle. Utiliser
  le domaine ROS habituel sur Qbo, sans probe synthétique durant
  un profil. Le protocole suit le README de qbo_bringup ; MINIMAL
  peut recentrer la tête, conditions physiques explicites et STOP
  par le manager avant arrêt des launchs.

### Vérifications hors robot

- 34/34 tests Python : 31 précédemment qualifiés hors ROS + 3 nouveaux
  contrôles du probe 2B sur transport HTTP/WS réel et données synthétiques.
  Couverture complète avec WARN (8/8), producteur manquant (7/8 attendu,
  code 1), contrat invalide refusé.
- 9/9 tests JavaScript (DOM/WebSocket simulés) : détails natifs, données
  non reçues et inconnues, sécurité des textes, conservation des replis,
  différenciation STALE, affichage batterie et CPU et reconnexion.
- Analyse syntaxique HTML (identifiants uniques, deux colonnes,
  ordre de chargement), Python, JavaScript ; installation locale
  sans réseau : diagnostic_panels.js installé dans le share ament.
- Probes 1 et 2A 18/18 et 13/13, via substituts ROS locaux et transport
  réseau réel, uniquement pour non-régression hors robot. Pas de nouveau
  test Humble à ce stade. Le navigateur Chromium local a un wrapper
  sans exécutable utilisable ; aucun rendu réel ni contrôle visuel
  sur navigateur n'est revendiqué. La qualification des replis,
  de la console et du rendu est à faire dans le navigateur opérateur.

### Protocole de qualification matérielle et visuelle (établi avant essai)

Suivre la procédure README : serveur seul dans le domaine habituel et
probe 1 (18/18), manager IDLE, puis MINIMAL explicitement autorisé et
robot sur support, probe 2B (8/8 pour la couverture des sources).
Récupérer logs, état STATUS, captures et observations de l'opérateur.
Après STOP, vérifier l'expiration des diagnostics matériels, sans
interpréter un profil arrêté avant 2C. Aucun autre profil ni SBE
lancé et aucune commande physique dans l'interface. Arrêt du manager
et de l'interface, absence de processus résiduels. Ne pas déduire la
santé matérielle du seul succès du probe.


### Résultats réels du 2026-12-26 — phase 2B

Référence du code : `f071787`. Compilation classique de qbo_interface
sans erreur rapportée par l'opérateur ; probe 1 : 18/18, probe 2B :
8/8 (code 0) avec MINIMAL actif et aucune donnée SBE. Le log
`qbo_interface_phase2b_probe.log` et deux captures du navigateur
ont été examinés. Les contrôles portent sur les ressources HTTP,
snapshots WebSocket, couverture des sources et intégrité des
diagnostics, pas sur les performances physiques du robot.

| Famille | Diagnostics identifiés récents OK |
|---|---:|
| Électronique / contrôleurs (System, base, batterie, IMU, LCD, nez et bouche) | 7 |
| Pan & Tilt | 2 |
| Jetson Orin NX | 6 |
| ReSpeaker | 1 |
| Bringup Manager et profil MINIMAL | 2 |
| Total | 18 |

Les 18 niveaux natifs valent 0 ; âges 0,2 à 0,8 s au moment du
snapshot. En plus, 14 identités sans hardware_id sont périmées
(48,2 à 59,4 s, niveau natif OK). Chacune a un nom complet exactement
égal à celui d'une tâche identifiée plus récente : 6 Jetson, 6
contrôleurs Arduqbo, 2 Dynamixel. Pas d'éviction signalée. Le log
d'origine ne contient pas leur message ni leur nombre de valeurs.
Les 14 ne sont donc pas des preuves de panne, mais leur origine
exacte reste à confirmer par les messages natifs.

Mesures instantanées du log, non moyennées :

| Mesure | Valeur |
|---|---:|
| Batterie | 13,33 V |
| Charge | Charging (constant current) |
| External Power / Power PC / Power Qboard | True / True / True |
| Runtime | non publié (null) |
| CPU / GPU | 52,4 / 49,4 °C |
| RAM / CPU Load | 17,0 / 7,5 % |
| Puissance VDD_IN du Jetson | 6,9 W |

Les captures prises à d'autres instants montrent des mesures légèrement
différentes, ainsi que les familles repliées et le niveau de détail
Jetson ouvert (noms natifs, valeurs, âge, niveau). La présentation
semble correcte à la largeur observée ; pas de mesure de latence ou
de ressources propres au serveur ni contrôle explicite de console,
focus clavier et autres tailles. « Non reçu » pour Sensors Status
est cohérent avec `enable_sensors: false` dans le YAML versionné ;
le paramétrage réellement chargé n'a pas été vérifié. Les sources
vision/voix non reçues sont cohérentes avec MINIMAL seul, sans que
cela prouve leur arrêt. La barre CPU jaune à 52 °C provient de
l'échelle historique 80 °C et du seuil générique de remplissage 65 %,
pas d'un WARN thermique du producteur. Clarifier dans une évolution
ultérieure (ne pas ajouter de seuils de santé dans le frontend).
L'opérateur confirme avoir effectué l'arrêt demandé (MINIMAL,
manager, interface). Pas de log STATUS/expiration ou de contrôle
de processus résiduels communiqué pour cet essai particulier ;
ces vérifications restent à consigner à la requalification.

### Correction ciblée 2B — annonces initiales (2026-12-27)

L'annonce `Node starting up` est bien produite par
`Updater::addedTaskCallback` dans le
[code amont de diagnostic_updater](https://github.com/ros/diagnostics/blob/ros2/diagnostic_updater/src/diagnostic_updater.cpp).
Cela rend plausible le dédoublement d'identités initial sans matériel
puis avec matériel ; le code amont consulté ne prouve pas le contenu
effectivement reçu de la version Humble installée sur Qbo.

Correction volontairement limitée à la présentation : un panneau
« ANNONCES DE DÉMARRAGE (HISTORIQUE) » replié par défaut contient les
entrées remplissant **toutes** les conditions :

- hardware_id vide et nom non vide ;
- STALE par expiration locale, niveau natif 0 (OK) ;
- message exactement `Node starting up` et liste de valeurs vide ;
- une seule entrée identifiée de même nom complet, plus récente.

Le compteur de ce panneau est « Historique ×N », les états et valeurs
natives restent consultables après dépliage. Le diagnostic identifié
conserve sa propre sévérité même s'il est WARN, ERROR ou devenu STALE.
Si un deuxième matériel porte le même nom, si le message est différent,
si des valeurs existent ou si le diagnostic sans ID est frais, il demeure
dans les groupes usuels. Aucun changement de clé, expiration, éviction,
snapshot, node, service, configuration ou package matériel. La décision
est recalculée par snapshot ; aucune suppression définitive ni preuve
supposée de l'identité d'un appareil. Le probe 2B demeure en lecture seule
et conserve ses 8 contrôles ; il journalise maintenant le message et
le nombre de valeurs des entrées sans hardware_id pour lever l'incertitude.

Qualification hors robot : 11/11 tests JS (DOM simulé, y compris
protection des états réels et des identités ambiguës, historique replié
et conservation du diagnostic identifié après expiration). Tests Python
35/35, dont journalisation des annonces et transport HTTP/WS local,
avec données synthétiques. Probes 1 : 18/18 et 2A : 13/13 rejoués
avec substituts ROS locaux et transport HTTP/WS réel, pas une nouvelle
qualification Humble. Pas de nouveau test matériel ou navigateur réel.
Requalification sur Qbo : suivre README, phase 2B ; confirmer
la signature native dans le log, le panneau historique, la conservation
des diagnostics non conformes, puis STOP de MINIMAL et expiration
des vrais contrôleurs. La phase 2B d'origine est qualifiée en observation ;
la clôture de la correction est conditionnée par cet essai ciblé.

### Requalification réelle du 2026-12-27 — correction 2B

Sur la référence `ad5e0cf`, l'opérateur rapporte compilation réussie,
probe 1 18/18 et probe 2B 8/8. Le log
`qbo_interface_phase2b_final.log` et deux captures ont été examinés :
31 identités, dont 18 identifiées OK récentes (0,0 à 1,5 s) et
13 annonces sans hardware_id périmées (23,0 à 34,5 s).
Les 13 ont exactement le message `Node starting up`, zéro valeur,
niveau natif 0, et un nom correspondant à une seule identité matérielle
plus récente. Le panneau historique affiche effectivement ×13,
et le groupe AUTRES DIAGNOSTICS uniquement OK ×2 (manager et MINIMAL).
Cette différence avec les 14 annonces de la veille ne constitue pas
une anomalie de couverture ; les annonces initiales ne sont pas
garanties reçues en totalité. L'origine des entrées observées est
confirmée. Aucune éviction, aucune donnée SBE, mode lecture seule.
La correction est qualifiée en observation nominale sur Qbo.
Les captures/logs fournis concernent MINIMAL actif : pas de preuve
supplémentaire de la péremption après STOP ; ce contrôle est repris
explicitement dans le protocole 2C. L'opérateur valide le passage à 2C.

Mesures instantanées du log : batterie 14,32 V, Fully charged,
External Power / Power PC / Power Qboard True, runtime null ;
CPU 54,1 °C, GPU 50,9 °C, RAM 12,5 %, CPU Load 20,3 %, VDD_IN 8,4 W.
Les captures varient légèrement comme attendu pour des instantanés
différents. Ce ne sont pas des mesures de ressources du serveur web.

## 2C — Supervision Bringup passive

Périmètre approuvé le 2026-12-27 et implémenté dans qbo_interface.
Ne pas réimplémenter qbo_bringup, ne pas interroger le SBE, ne pas appeler
ManageProfile en automatique. Les diagnostics sont émis toutes les
2 s par `qbo_bringup_manager.py`, dont le contrat est conservé depuis
la qualification Bringup sur main `6aa3a66`.

| Source native | Champs utiles et signification |
|---|---|
| `qbo_bringup/manager`, hardware_id `qbo_bringup_manager` | message, niveau, âge, `active_profiles_count`, `active_profiles` (RUNNING uniquement), `tracked_profiles` (suivis, y compris ERROR), `error_profiles`, `available_profiles`, `disabled_profiles` |
| `qbo_bringup/profile/<PROFILE>`, hardware_id en minuscules | `state`, `launch_file`, `pid`, `alive` lorsqu'un processus existe, `dependencies` si présentes |
| Diagnostics des contrôleurs | niveaux et fraîcheur existants, distincts des processus launch |

Présentation retenue : un panneau « BRINGUP MANAGER » sous le système
Qbo, état de réception, compteur de profils RUNNING annoncés, ligne
par profil annoncé. Avant réception, pas d'inventaire inventé.
Retrait du placeholder de profils et des anciennes cartes de commande
de profils (déjà bloquées) ; les autres commandes restent visibles
et désactivées. Tous les détails natifs de Bringup sont consultables
dans son panneau sous un repli, pas de duplication dans AUTRES
DIAGNOSTICS. Les autres identités restent dans leur famille habituelle.
Les familles de diagnostics et observations SBE sont repliées au
départ pour alléger le Dashboard ; les comptes sont visibles.
La section SBE contient les anciennes cartes World State, Session,
Position, Intent et Log ; aucune observation n'est supprimée.
Le compteur SBE indique seulement reçu/non reçu, pas une disponibilité
du SBE (fraîcheur de ces données toujours hors qualification).

Implémentation : `bringup.py` interprète uniquement le contrat natif
dans le snapshot (nouveau champ `bringup`). `diagnostics.py` ajoute
`batch_id` local strictement croissant à chaque ingestion de
DiagnosticArray et `duplicate_in_batch` à chaque entrée ; il ne s'agit
ni du temps DDS ni d'une preuve d'identité du publisher. Un identifiant
de lot permet de distinguer deux réceptions même si leurs âges arrondis
sont identiques. Une identité dupliquée dans un même lot reste la
dernière entrée dans le cache (comportement historique), mais sa
projection Bringup est indéterminée. La clé, les niveaux, valeurs,
péremption et limite du cache restent inchangés. Le compteur manager
est annoncé, un détail individuel n'est pas accepté hors même lot.
Si RUNNING mais `alive` n'est pas exactement true, état individuel
indéterminé. Les identités natives sont exactes (nom complet et ID).
Pas de modification de topic, type ROS, client de service, publisher,
timer ROS, système de sécurité HTTP ni de qbo_bringup. Pas d'état
« prêt » inféré, pas de contrôle du service ; un diagnostic périmé
n'est pas une preuve d'arrêt du manager. Le flux DDS n'est pas
authentifié ; deux publishers utilisant la même identité dans des
lots distincts ne sont pas distinguables par ce cache.

Le panneau est actualisé à chaque snapshot WebSocket, et en cas de
déconnexion le compteur et les lignes courantes sont retirés, les
détails natifs conservés explicitement historiques jusqu'au retour.
Pas d'exécution de commande dans le frontend ou le backend. Les
diagnostics des composants gardent leur fonctionnement 2A/2B.

Règles de lecture :
- Pas de diagnostic manager reçu : indisponibilité **d'observation**,
  pas IDLE ; aucune supposition sur l'état des profils ou la disponibilité
  du service. Après 10 s sans diagnostic frais : périmé, derniers états
  seulement historiques.
- IDLE seulement si le manager est frais, la liste tracked_profiles
  explicite et vide, cohérente avec les autres champs. Un profil exclu
  de la liste de suivi fraîche est non suivi par le manager, pas une
  preuve que tout contrôleur associé est arrêté. Les anciens diagnostics
  de ce profil dans le cache ne remplacent pas la liste de suivi.
- Pour chaque profil suivi, lire le diagnostic individuel frais et
  son state (STOPPED / STARTING / RUNNING / STOPPING / ERROR ;
  UNKNOWN reste indéterminé).
  Si absent, périmé, incohérent ou ambigu, afficher état indéterminé ou
  historique ; ne pas déduire RUNNING du seul niveau OK ni masquer un
  ERROR suivi. Valider les champs (listes, valeurs, cohérence) et préserver
  les diagnostics bruts. Ne pas transformer une liste absente en liste vide.
- Les cinq profils actuels sont MINIMAL, VISION, VOICE_INPUT, VOICE_OUTPUT
  et CONVERSATION_ENGINE ; NAVIGATION désactivé. L'inventaire réel vient
  du manager, sans rendre une action disponible. Associer les diagnostics
  de profil au même lot de publication que le diagnostic manager
  (le manager les publie dans un même DiagnosticArray), pour éviter
  de réutiliser un détail ancien après une relance. Aucun identifiant
  de génération du manager n'est actuellement fourni ; un redémarrage
  invisible entre deux observations ne peut pas être prouvé.
  Aucun état « prêt » déduit d'un PID.
- Un processus RUNNING n'implique pas que tous les contrôleurs soient
  opérationnels. Les diagnostics des composants restent autonomes,
  ainsi que les observations SBE ; aucune décision comportementale.
- L'accès HTTP/WS doit survivre à l'apparition, à l'arrêt et à la relance
  du manager. Aucune activation automatique, aucun service systemd
  modifié. Les commandes restent bloquées côté serveur et navigateur.

Plan de qualification 2C (voir les commandes précises dans README) :

1. Tests hors robot du modèle de présentation : absence, IDLE,
   RUNNING/ERROR/transition, listes inconnues/invalides, NAVIGATION
   désactivé, données de profil manquantes ou périmées, anciens détails
   après STOP, perte et retour du manager, maintien du rendu SBE
   facultatif et des protections HTTP/WS.
2. Sur Qbo, domaine ordinaire, interface seule et cache vide :
   probe 1 18/18 ; manager non observé ; aucune commande.
3. Démarrer le manager seul IDLE ; vérifier arrivée passive des
   diagnostics, cinq profils disponibles et NAVIGATION désactivé.
   Confirmer les états via STATUS opérateur ; aucun matériel lancé.
4. Si conditions physiques du README réunies et autorisation
   explicite, START MINIMAL par le terminal, puis STATUS ; vérifier
   RUNNING technique et diagnostics séparément, probe 2B 8/8.
   Collecter captures et snapshots. STOP MINIMAL, vérifier STATUS,
   IDLE et péremption des anciens diagnostics sans confusion.
5. Arrêter manager IDLE (interface toujours en fonctionnement),
   attendre au-delà de 10 s depuis le dernier diagnostic ; vérifier
   état manager périmé et accès HTTP/WS. Relancer le manager IDLE,
   constater retour des états sans recharger ni redémarrer l'interface.
   Arrêter proprement manager puis interface, vérifier absence de
   résidus. Pas de provocation volontaire de défaillance matérielle.
6. Clôturer avec logs réels, résultats mesurés et accord utilisateur
   avant phase 3 : commandes via ManageProfile et sécurité dédiée.

La détection de la disponibilité du service par découverte ROS
n'est pas démontrée par les diagnostics. Elle sera traitée dans la
phase de commande (phase 3), avec vérifications d'autorisation,
sérialisation et restitution des résultats natifs, sans reproduire
les dépendances et la supervision du manager.


### Tests hors robot de l'implémentation 2C (2026-12-27)

- 50/50 tests Python, dont 15 nouveaux : inventaire dynamique,
  états manager/profils et ERROR distinct, listes invalides, clés
  dupliquées, lot incomplet ou ambigu, STOP, expiration, reprise,
  vérification dans un vrai transport aiohttp local avec fixtures,
  contrôles du probe 2C. Le test de STOP vérifie aussi l'expiration
  de la télémétrie.
- 13/13 tests JavaScript avec DOM simulé : présentation du panneau
  et séparation des identités, déconnexion/reconnexion sans ancien
  RUNNING courant, maintien des protections et des replis.
- Syntaxe Python et JS, HTML équilibré avec IDs uniques ; installation
  locale classique du module et de l'asset JS. Probes 1 (18/18) et
  2A (13/13) avec substituts ROS locaux et transport réel.
  Probe 2B 8/8 et séquence complète du probe 2C rejoués via
  HTTP/WS local et fixtures sans ROS : absent 8/8, idle 8/8,
  minimal 8/8, idle --after-stop 9/9, stale 8/8, idle 8/8.
- Aucun test matériel ou rendu navigateur réel de 2C revendiqué.
  Qualification sur Qbo en attente ; le nouveau `probe_phase2c.py`
  lit exclusivement HTTP/WS, 8 contrôles par état absent, idle,
  minimal, stale, et 9 avec idle --after-stop. Il ne modifie aucun
  état du manager. Les transitions et défauts testés hors robot
  ne constituent pas une qualification matérielle des défauts.
  Les journaux attendus sont ceux du README, dont STATUS opérateur
  et absence de processus résiduels.

### Qualification réelle 2C — journal du 2026-12-27

Référence `5f70bae` ; compilation sans erreur rapportée. Analyse du
fichier `qbo_interface_phase2c.log` transmis par l'opérateur. Le manager
et MINIMAL étaient déjà démarrés avant la première étape, raccourci
explicitement signalé. Les nouvelles captures mentionnées ne sont
pas disponibles dans la pièce jointe reçue pour cet essai ; pas de
qualification visuelle supplémentaire revendiquée.

| Test lancé | Score enregistré | Interprétation |
|---|---:|---|
| absent | 5/8 | précondition non respectée (MINIMAL RUNNING) |
| idle (premier essai) | 4/8 | précondition non respectée (MINIMAL RUNNING, profil co-reçu) |
| minimal | non enregistré | état ACTIF et MINIMAL RUNNING effectivement observés dans les deux essais précédents |
| idle --after-stop | 9/9 | STOP, retour IDLE, télémétrie effacée, historique conservé |
| stale | 8/8 | manager périmé, états de profil inconnus |
| idle (après relance) | 8/8 | retour IDLE sans ancien RUNNING réutilisé |

Les échecs initiaux ne révèlent pas une anomalie du Dashboard : le
probe compare l'état demandé au réel, et refuse d'annoncer IDLE ou
MISSING si MINIMAL est actif. Les quatre contrôles HTTP/WS sont
réussis dans tous les essais. Aucun score de minimal exécuté ne
peut être déduit de ces préconditions non respectées.

Mesures confirmées :

- ACTIF : compteur 1/5, MINIMAL RUNNING, PID 11126, alive true,
  manager et MINIMAL dans le même lot 158 puis 935, âge 1,239 s.
  Les quatre autres profils sont Non suivi, NAVIGATION DISABLED.
  Le contrôle intégrité/absence d'éviction du premier probe est OK ;
  les critères spécifiques MINIMAL (même lot, détail non périmé,
  état natif RUNNING niveau 0) sont également observables dans ce log.
  C'est une preuve d'observation nominale, pas un score de probe
  minimal explicitement exécuté.
- Après STOP : manager IDLE, compteur 0/5, âge 0,239 s,
  lot 1362. MINIMAL non suivi malgré son ancien détail natif RUNNING
  du lot 1334, périmé à 34,239 s. Les indicateurs et mesures batterie
  et thermiques sont tous null ; le contrôle des sources MINIMAL
  périmées, télémétrie invalidée et historique conservé est OK (9/9).
  Ceci complète le contrôle de fin de phase 2B différé.
- Manager arrêté : à 23,239 s son dernier diagnostic est STALE,
  compteurs null, les six lignes d'inventaire historique UNKNOWN.
  L'ancien détail MINIMAL a 71,239 s. HTTP/WS reste opérationnel.
- Après relance : manager IDLE 0/5, âge 1,131 s, lot 1373,
  NAVIGATION DISABLED. L'ancien MINIMAL (lot 1334, 87,239 s)
  reste périmé, absent du suivi courant. Pas de nouvel état RUNNING
  inventé. La continuité du compteur de lots est cohérente avec
  l'interface restée en service ; chaque probe ouvre son propre
  WebSocket, et ce log ne démontre pas à lui seul la continuité d'un
  unique socket navigateur ni l'absence de résidus en fin d'essai.

**Bilan :** transitions nominales et retour du manager qualifiés
sur Qbo, sans SBE reçu. Clôture formelle de 2C à compléter par le
démarrage seul à cache vide et les probes 1 et 2C absent sur ce
code (18/18 et 8/8 attendus), ainsi que la vérification d'arrêt
sans résidus si non effectuée. Si un résultat explicite minimal
existe, récupérer son log ; inutile de multiplier un cycle matériel
uniquement pour le score si l'observation nominale ci-dessus est
acceptée. Les tests de défauts simulés restent hors qualification
matérielle. Aucun changement de code apporté à cette documentation.

## Phase 3 — proposition à valider avant implémentation

Conserver le panneau technique 2C et le flux de diagnostics comme
source de supervision. Le service existant
`/qbo_bringup/manage_profile`, type `qbo_msgs/srv/ManageProfile`,
attend `profile_name`, `action` (START, STOP, RESTART, STATUS)
et `target_nodes` (liste vide pour le profil entier). Sa réponse
contient `success`, `message`, `active_nodes`, `failed_nodes`
et `profile_state`. Dans le manager actuel, active_nodes représente
les profils suivis, pas des nodes ROS prouvés actifs. Toujours
restituer les messages et états du manager, sans réinterpréter un
succès de START comme disponibilité matérielle.

Proposition progressive :
- 3A : ajouter découverte du service, distinction disponibilité du
  service / fraîcheur des diagnostics, et STATUS sur demande. Aucun
  démarrage de profil ; tester absence, arrivée, départ, retour,
  succès/refus et timeout de lecture. Les anciens diagnostics
  ne servent pas à conclure que le service répond.
- 3B : ajouter START/STOP/RESTART dans le panneau, exclusivement
  sur les cinq profils autorisés, NAVIGATION non commandable côté
  serveur. Les refus et dépendances restent du ressort du manager.
  Les diagnostics ne sont jamais modifiés par une commande locale.
- Choix d'API à approuver : POST HTTP structuré (action/profil,
  target_nodes toujours vide côté serveur), WebSocket maintenu en
  lecture seule, plutôt qu'ajouter un canal de commande au WS.
  Écoute loopback et tunnel SSH inchangés. Pour les commandes,
  contrôle explicite du mode maintenance, origine locale exacte,
  JSON strict, authentification simple avec secret hors Git (pas de
  secret dans URL, journaux ou stockage persistant du navigateur),
  limite de taille et validation serveur. Désactivé par défaut ;
  pas d'exposition LAN publique ou d'armement au boot. Le choix
  et la gestion du secret restent à valider avant ouverture de commandes.
- Un seul appel perturbateur à la fois pour l'ensemble des connexions ;
  appels asynchrones via l'executor ROS existant sans bloquer aiohttp,
  une réponse explicite et délai fini côté HTTP, pas de réessai
  automatique. Un timeout de commande ne signifie pas un échec
  d'exécution : état incertain, réconciliation avant de réautoriser
  une mutation ; pas de déverrouillage prématuré, même si le
  navigateur se déconnecte. Vérifier la disponibilité réelle et
  la fraîcheur avant autoriser une mutation. Ne pas dupliquer
  supervision, gestion de processus, verrou inter-manager ni
  graphe de dépendances.
- Coexistence SBE : phase 3 en maintenance sans SBE actif,
  aucune décision autonome ; l'arbitrage manuel/autonome durable
  sera défini avant exploitation simultanée, sans faire du Dashboard
  un second SBE. Les services ROS existants ne sont pas modifiés.
- Qualification hors robot des appels, refus, erreurs, délais,
  doubles clics et requêtes simultanées ; puis sur Qbo STATUS sans
  matériel, START/STOP/RESTART MINIMAL seulement après accord
  et protocole physique validé (support, roues libres, tête dégagée,
  opérateur présent), aucune activation de NAVIGATION, aucun
  firmware ni coupure d'alimentation. Ne jamais provoquer de panne
  physique pour simuler un refus. Systemd reste hors périmètre.

La phase 3 est seulement préparée ; les modifications seront
entreprises après clôture de la 2C et validation de l'opérateur.


### Clôture de la phase 2C — 2026-12-27

Sur le code 2C, l'opérateur fournit les contrôles complémentaires
demandés au bilan : probe 1 18/18, probe 2C absent 8/8.
Le snapshot confirme `state=MISSING`, `native_state=null`,
`age_s=null`, compteurs null, profils vides, raison « Aucun diagnostic
du manager reçu. ». Aucun diagnostic de matériel, aucune donnée SBE,
absence de valeurs batterie/température fabriquées, deux clients,
reconnexion et rejet des commandes vérifiés. Avec le journal nominal
précédent (MINIMAL RUNNING observé, STOP 9/9, stale 8/8, retour IDLE 8/8),
le périmètre nominal de 2C est validé et clôturé avec l'accord de
l'opérateur, qui valide l'organisation de la phase 3A.
Le probe minimal explicite non enregistré n'est pas présenté comme
un score 8/8 ; pas de nouvelle qualification de défaut matériel ni
preuve de capture navigateur ou d'absence de résidus pour ce dernier
test. Vérifier l'arrêt en fin de qualification 3A.

## Phase 3A — Implémentation de la consultation STATUS (2026-12-27)

Périmètre approuvé : découverte du service et consultation non mutante
à la demande, SBE indépendant, ni START, ni STOP, ni RESTART.
Aucune modification de qbo_bringup/qbo_msgs ou package matériel,
ni activation systemd. Version package inchangée 0.2.0.
Le service et la structure de sa réponse ont été vérifiés sur la branche
de référence `7771224` ; client Humble
[`call_async`, `service_is_ready`, `remove_pending_request`](https://github.com/ros2/rclpy/blob/humble/rclpy/rclpy/client.py)
vérifiés dans le code amont de rclpy. Pas de qualification Humble
réelle revendiquée avant essai sur Qbo.

### Architecture et décision

Le node crée un seul client ManageProfile (service présent ou absent,
pas de wait_for_service au lancement). Le pont `profile_status.py`
est indépendant de ROS pour tests, reçoit le client et factory de
requête, verrouille uniquement l'admission d'un unique job. Le thread
aiohttp soumet un job et attend un concurrent Future via asyncio avec
délai ; l'executor ROS vérifie et dépile entre deux spin_once, appelle
call_async et lit le résultat quand il est terminé. Pas de seconde
boucle d'exécution ROS, pas de spin_until_future_complete, aucun
appel bloquant d'attente de service ou de résultat. Découverte
échantillonnée dans le snapshot (champ `manage_profile_service`,
available true/false/null et busy bool), sans appel STATUS automatique.
Les diagnostics, états de profils et télémétrie de 2C sont inchangés.

Le Dashboard a une ligne de découverte DDS et un sélecteur compact
pour STATUS des cinq profils connus et autorisés uniquement. Il ne
modifie pas l'inventaire dynamique du manager. NAVIGATION non
sélectionnable et rejeté serveur. Réponse datée séparée de l'état
courant (message et champs natifs, codes STOPPED=0, STARTING=1,
RUNNING=2, STOPPING=3, ERROR=4). Les commandes d'origine restent
désactivées. Un POST local dédié à STATUS selon le choix validé
au lieu de détourner le WebSocket. Aucune commande d'intent, ni
appel service mutateur. Le serveur fixe action STATUS et target_nodes
vide, même si un client tente d'envoyer d'autres champs ; en pratique
toute requête ne contenant pas exactement profile valide est refusée
avant admission. Taille HTTP 1 Kio, JSON strict et clés uniques,
Host loopback et Origin exact requis ; tunnel SSH seul comme avant.
Pas de secret d'administration ni autorisation de mutation en 3A.
Origin protège le contexte navigateur, ne constitue pas un contrôle
d'identité (un client local peut envoyer cet en-tête). Authentification
et mode maintenance avant tout START/STOP/RESTART en 3B.

Un seul slot global (sans queue de plusieurs appels). HTTP 409 si
occupé. Délai monotone de 3 s dès soumission, même pour une requête
pas encore envoyée. L'attente HTTP est bornée à 3,5 s indépendamment
de l'executor, le navigateur à 6 s ; une déconnexion HTTP ne libère
pas prématurément le slot, le thread ROS le clôture. Sur timeout,
détacher le future de la liste client sans réessayer et ignorer la
réponse tardive. Cela ne cancelle pas le service déjà reçu ; ici
STATUS est non mutant, la politique de réconciliation pour les futures
mutations ne doit donc pas être déduite de celle de 3A. En fin de
spin, libérer une éventuelle attente avant le nettoyage HTTP.
Le statut de découverte n'est pas une garantie de disponibilité
opérationnelle ; si le snapshot se fige malgré une connexion, il
reste le dernier instantané reçu, et le HTTP a son propre délai.
Un garde de fraîcheur du snapshot et la réconciliation des délais
de commande seront requis avant autorisation des mutations.

### Qualification prévue

Voir README : interface seule (phase 1, 2C absent, 3A absent),
manager IDLE et cinq STATUS (STOPPED) sans matériel, disparition
(manager périmé et service non découvert), reprise IDLE sans
reconnexion volontaire, vérification graphique de consultation,
arrêt sans résidus. Probe 3A : 9 contrôles par étape, aucun appel
mutateur, aucune publication. Les refus d'action mutante, limites
de taille, timeout et concurrence sont exercés exclusivement avec
fixtures locales, pas en envoyant une commande physique sur Qbo.

### Vérifications hors robot (2026-12-27)

- Suite Python : 68/68 tests réussis, dont 18 nouveaux tests 3A.
- Suite JavaScript : 16/16 tests réussis.
- Probes 1 (18/18) et 2A (13/13) avec environnement ROS simulé.
- Serveur aiohttp réel, client ManageProfile simulé : probe 2C absent
  8/8 et probe 3A absent, idle, stale, idle : 9/9 à chaque étape.
- Compilation syntaxique Python/JS, structure HTML et installation
  Python classique (wheel locale, sans dépendances) vérifiées ;
  module profile_status, executable et assets présents.

Il ne s'agit pas de tests DDS/ROS Humble réels ni de qualification
matérielle. Compilation Colcon, graphe DDS, réponses du véritable
manager et rendu navigateur restent à vérifier sur Qbo.


## Clôture de la phase 3A — qualification sur Qbo (2026-12-27)

Commit testé : `6e3bbae`. Compilation Colcon déclarée réussie.
Source : journal opérateur `qbo_interface_phase3a.log` et trois
captures du panneau Bringup Manager (09:55:54, 09:56:05, 09:56:25).

- Absent 9/9 : MISSING, découverte false, busy false, STATUS MINIMAL
  HTTP 503 (unavailable, success=false).
- IDLE 9/9 : découverte true, busy false, âge diagnostic 0,391 s,
  0/5 profils RUNNING, cinq NOT_TRACKED, NAVIGATION DISABLED.
  Les cinq STATUS HTTP 200 répondent success=true, STOPPED (0),
  active_nodes=[] et failed_nodes=[].
- STALE 9/9 : diagnostic âgé de 24,391 s, compteurs null, inventaire
  historique UNKNOWN, découverte false, STATUS MINIMAL HTTP 503.
- Retour IDLE 9/9 : découverte true, âge 1,406 s, 0/5, les cinq
  STATUS réussissent à nouveau (STOPPED, aucune entrée suivie).

Total : 36/36 ; zéro profil démarré dans les observations. L'origine
manquante et le profil inconnu sont rejetés dans chaque étape.
L'interface demeure accessible HTTP/WS, lecture seule et sans données
SBE ; les observations passives restent cohérentes. Les captures
confirment une consultation navigateur réelle de MINIMAL datée
09:56:12 (STOPPED code 0), le panneau de diagnostic repliable et
l'état IDLE distinct de la réponse à la demande. NOT_TRACKED dans
l'inventaire et STOPPED dans STATUS sont des observations natives
différentes, non une incohérence. Le graphe détaillé, les sorties des
probes 1/2C de cette session et le contrôle de résidus de fin ne sont
pas joints au journal 3A ; ils ne sont pas déclarés comme contrôles
nouvellement vérifiés. Les erreurs injectées hors robot ne deviennent
pas des tests matériels. Phase 3A nominale qualifiée ; mutations
toujours interdites.

## Préparation de la phase 3B — proposition, non implémentée

Le serveur ManageProfile du commit testé traite START/STOP/RESTART
avec les protections existantes. Tous les profils autorisés sauf
MINIMAL exigent MINIMAL, et le manager refuse STOP/RESTART d'un
prérequis avec dépendants suivis. Une réponse de refus peut porter
profile_state=ERROR alors qu'aucun nouveau profil n'est suivi :
cette réponse ne doit pas écraser le diagnostic courant.

Le manager traite les appels et son timer de diagnostic (2 s) dans
son exécution ROS existante. ProfileProcess prévoit une grâce START
de 0,5 s et une séquence de STOP avec attentes 12 + 3 + 2 s
(SIGINT, SIGTERM, SIGKILL), plus surcoût. Le timeout STATUS de 3 s
n'est donc pas adapté aux mutations. Les pauses de diagnostic
pendant un traitement ne signifient pas nécessairement une panne.
Une absence de réponse ne prouve pas l'absence d'exécution. En cas
d'incertitude, aucun réessai ni libération immédiate du verrou de
mutation ; consulter STATUS et diagnostics récents pour réconciliation,
puis déblocage explicite selon le protocole à valider.

Proposition : un seul pont asynchrone et une seule admission globale
pour les appels ManageProfile, une route HTTP dédiée aux mutations,
actions et profils strictement autorisés (NAVIGATION exclu),
target_nodes=[] imposé. Contrôle d'accès explicite (secret opérateur
hors dépôt et transport local/tunnel SSH), mode commandes verrouillé
par défaut, confirmation et expiration de l'autorisation, vérification
serveur de la fraîcheur des observations et de l'absence apparente
du SBE, absence de réessai automatique. La découverte ROS ne peut
pas constituer une preuve d'exclusivité ; protocole opérateur SBE
arrêté et aucun autre émetteur de commandes. Les décisions de
dépendance, refus et supervision restent au manager. Aucune
modification du manager ni du SBE. Première étape tests non mutateurs
et simulés ; qualification physique ultérieure avec robot sécurisé,
accord opérateur et profils explicitement sélectionnés.

Cette proposition n'est pas une autorisation d'implémenter ou d'activer
les mutations ; détails à retenir avec l'opérateur avant 3B.


## Phase 3B.1 — Autorisation maintenance (2026-12-27)

Accord opérateur obtenu pour commencer la sécurisation. Périmètre
strict : aucun START/STOP/RESTART transmis, aucune modification du
service, de qbo_bringup, du SBE ou du système. La phase 3A est
préservée. Le commit de base est `19e8673`.

### Décisions

- `maintenance.py` : état d'autorisation indépendant de ROS, possédé
  exclusivement par la boucle aiohttp. Secret opérateur aléatoire
  256 bits dans fichier privé du compte Linux, strictement vérifié,
  chargé au démarrage sous forme de condensat SHA-256. Ni secret
  par défaut ni création automatique ; échec fermé. Aucun changement
  de version du package, aucune dépendance Python externe ajoutée.
- Lease unique de 300 s, jeton aléatoire 256 bits envoyé uniquement
  dans réponse authentifiée, conservé côté serveur sous forme de
  condensat. Horloge monotone, comparaison à temps constant,
  cooldown global 2 s suite à une clé refusée, pas de réessai ni
  renouvellement automatique. Rotation à nouvelle authentification,
  révocation explicite et à l'arrêt, contrôle de l'expiration à
  chaque accès. Pas de cookies ni token dans URL, WS ou snapshots.
  Pas de persistance navigateur volontaire ; perte du jeton lors
  d'une erreur réseau/reload n'est pas une révocation confirmée
  côté serveur, expiration bornée et rotation possible.
- HTTP local via tunnel SSH, POST Origin exact, taille/JSON strict,
  no-store sur réponses d'autorisation. Inspiration bonnes pratiques
  OWASP Session Management Cheat Sheet (expiration côté serveur,
  révocation et non-mise en cache). Ce n'est pas un audit de sécurité
  complet ; clients locaux, code même origine et accès direct ROS
  restent à considérer. Aucune autorisation réseau externe ni
  protection matérielle apportée par le secret seul.
- Panneau compact sous STATUS : clé masquée, déverrouiller/verrouiller,
  état et compte à rebours serveur (poll 2 s). Les commandes
  anciennes restent bloquées, aucun nouveau dispatch. L'autorisation
  est volontairement indépendante du manager/SBE dans cette étape ;
  en 3B.2 l'admission de mutations sera une vérification serveur
  supplémentaire, non déduite du badge. Le mode lecture seule est
  inchangé. Pas de modification des interfaces ROS.

### Vérifications hors robot

83 tests Python réussis (15 nouveaux), 20 tests JS réussis
(4 nouveaux). Probes avec vrai aiohttp / environnement ROS simulé :
phase 1 18/18, 2C absent 8/8, 3A absent 9/9, 3B.1 unconfigured
13/13, configured 22/22. Vérification du refus de clé, origine,
corps invalides, taille, cooldown, rotation, token expiré (horloge
simulée), révocation, absence de dispatch même authentifié et
non-régression WS. Installation wheel locale et assets vérifiés.
Aucune qualification réelle Colcon, ROS ou navigateur revendiquée.
Protocole sans aucun profil démarré dans README ; expiration
réelle et arrêt propre à vérifier. Les secrets ne font jamais partie
des sorties des probes. Suite 3B.2 seulement après validation.


## Clôture de la phase 3B.1 (2026-12-27)

Commit testé `74428a7`. Journal `qbo_interface_phase3b1.log` :
13/13 non configuré et 22/22 configuré (35/35). Les refus d'origine,
clé, cooldown, lease, rotation, révocation, accès anonyme et WS en
lecture seule sont conformes. Opérateur : compilation sans erreur,
verrouillage et expiration fonctionnent. Aucun nouveau contrôle
de processus résiduels n'est joint. Le probe de cette phase est
historique : l'absence de route de mutation n'est plus un invariant 3B.

## Phase 3B — Lot regroupé pilotage et accès réseau (2026-12-27)

Demande opérateur : regrouper, recentrer sur la feuille de route,
terminer pilotage des profils puis connexion directe par mot de
passe sans tunnel SSH. Base `74428a7`, aucune modification des packages
qualifiés. Aucun nouveau service systemd ni auto-start.

- Un pont unique ManageProfile, un emploi à la fois, STATUS conservé.
  Les mutations ne réimplémentent ni dépendances ni processus ; seul
  le manager décide. Authentification, confirmation, whitelist et
  contrôle d'origine avant admission ; garde ROS (service, manager
  observable, profil annoncé, graph SBE absent), vérifiée juste avant
  émission. Aucun NAVIGATION, action shell ou action historique.
  La garde DDS n'est pas une preuve d'exclusivité, le protocole
  impose SBE arrêté et absence d'autre opérateur. Les diagnostics
  natifs restent distincts des réponses et ne sont pas assimilés
  à une disponibilité matérielle.
- 25 s mutation / 26 s HTTP / 30 s navigateur. Appels asynchrones.
  Marqueur privé durable avant émission, retiré uniquement à réponse
  native confirmée ; résultat ambigu bloque les mutations sur relance.
  Consultation STATUS récente (30 s) et réconciliation explicite
  après vérification opérateur. Pas de réémission automatique.
  Une autorisation révoquée après envoi ne peut pas annuler le service.
- Mode LAN opt-in : IP RFC1918 exacte, sous-réseau explicite, HTTPS
  TLS >= 1.2, certificate SAN IP signé CA locale dédiée. Mot de passe
  dérivé scrypt (N=32768, r=8, p=1, sel aléatoire), dossier privé.
  Une seule session 30 min en mode LAN, cookie Secure/HttpOnly/
  SameSite Strict avec Origin exact pour POST et WS. Protection de
  toutes les pages et ressources, rotation/révocation/expiration des
  sessions et des envois WS. Aucun token URL, aucun mot de passe
  journalisé, pas de service Internet, pas de confiance dans les
  en-têtes proxy. Le mode loopback sans configuration conserve
  la clé 3B.1 comme retour arrière ; celle-ci est ignorée en LAN.
  Le certificat de CA publique est transféré via SSH authentifié
  avec contrôle de l'empreinte avant import PC. À renouveler avant
  expiration, conserver IP stable. Pas de modification réseau Linux
  au-delà du listener, pas de redirection routeur ni exposition publique.
  Les principes de session/CSRF proviennent notamment des guides OWASP
  Session Management et CSRF Prevention ; pas d'audit complet revendiqué.
- Le navigateur affiche les résultats natifs sans écraser les états
  courants, boutons et confirmation, verrou d'incertitude et
  déconnexion. WebSocket demeure purement passif.
- Procédure groupée README : 47 contrôles avec opt-in explicite
  --exercise sur Qbo sécurisé et manager IDLE, ou 22 contrôles non
  mutateurs. Aucun démarrage automatique au boot. Le probe n'essaie
  pas de nettoyer automatiquement en cas de problème ; l'opérateur
  vérifie l'état et effectue l'arrêt propre. Qualification réelle
  de l'interface, pas une requalification fonctionnelle des moteurs.

Vérifications avant publication : 92 tests Python, 21 JavaScript,
probe HTTPS de bout en bout avec ROS simulé 47/47 (cinq START,
refus dépendances, STOP, RESTART avec PID simulé changé, retour IDLE,
déconnexion). Script de création LAN exercé avec adresse et saisie
simulées, chaîne TLS et SAN vérifiés OpenSSL, permissions et
dérivation vérifiées, wheel installée. Les tests de temps limite,
concurrence et récupération sont simulés ; aucun résultat Qbo
réel attendu avant protocole opérateur. Systemd reste à valider
après qualification manuelle.


### Correctif de compatibilité OpenSSL — création LAN (2026-12-27)

Retour Qbo : signature du certificat arrivée à l'étape de nettoyage,
puis FileNotFoundError sur le fichier intermédiaire facultatif ca.srl.
La configuration n'avait pas encore été publiée (renommage atomique
après nettoyage) ; le bloc finally retire le répertoire temporaire.
Le correctif tolère uniquement l'absence de ca.srl ; la suppression
de la clé privée CA et des autres fichiers intermédiaires reste
obligatoire. Test de régression avec openssl réel, sérial présent
et absent simulés : deux variantes réussies, mot de passe, chaîne
et SAN IP vérifiés, aucun fichier ca.key/ca.srl conservé.
Reprendre setup_lan.py depuis src, sans recompiler le package.


### Correctif formulaire HTTPS — 403 après saisie du mot de passe

Retour navigateur Qbo : GET /login et certificat HTTPS acceptés, puis
403 au POST du formulaire. Le serveur fixe initialement Referrer-Policy
à no-referrer, ce qui peut rendre Origin: null sur un envoi natif de
formulaire (MDN Referrer-Policy, section « Effect on the Origin header »).
Nos tests HTTP précédents renseignaient explicitement Origin, donc ne
couvraient pas cette interaction. Politique ajustée à same-origin :
conserve l'origine du formulaire local et aucun référent vers les
autres origines. Le contrôle strict Origin / Host / TLS est inchangé ;
null, origine étrangère ou absente toujours refusées. Tests HTTPS
et commande : 10/10, dont vérification explicite de la politique
du formulaire et des refus null/étranger. Navigateur réel à confirmer
sur PC opérateur. Recompiler seulement qbo_interface et relancer.
Aucune régénération du mot de passe ou du certificat.


## Qualification réelle 3B et clôture nominale (2026-12-27)

Commit testé `7dd1f87`, correctifs `52a972c` et `7dd1f87`
confirmés par opérateur (création mot de passe/certificat, connexion
HTTPS directe sans tunnel). Journal `qbo_interface_phase3b2.log` :
47/47, code retour 0 transmis dans le chat. La première ligne OK est
sur la même ligne que l'invite OUI (tee), les 47 contrôles sont présents.

- Accès anonyme, origine, mauvais mot de passe, confirmation,
  NAVIGATION et payload inconnu refusés ; autorisation, WS passif,
  snapshots frais et déconnexion confirmés.
- Cinq STATUS STOPPED, START MINIMAL, VOICE_OUTPUT, VOICE_INPUT,
  CONVERSATION_ENGINE, VISION : réponses natives et diagnostics
  RUNNING. STOP MINIMAL refusé avec les quatre dépendants encore
  suivis, diagnostic reste RUNNING.
- Arrêt dans l'ordre inverse des quatre dépendants (NOT_TRACKED),
  RESTART MINIMAL (le probe exige changement de PID launch),
  STOP MINIMAL, retour IDLE 0/5, logout et ressource protégée
  de nouveau refusée. Aucun délai/erreur ambiguë dans le journal.
- Capture : 52 °C CPU, 49 °C GPU, RAM 16,1 %, batterie 14,32 V,
  alimentation externe true, 6,9 W, manager ACTIF 1/5 MINIMAL
  RUNNING, diagnostic frais (0,5 s). Dernier STATUS MINIMAL
  STOPPED à 11:23:57 est une réponse historique, pas l'état courant.
  La capture n'est pas la preuve de l'état final IDLE ; le journal l'est.
  STALE audio/visuels non reçus reflètent les observations du cache,
  pas une preuve de panne. Fichiers launch_params joints :
  dictionnaire prononciation, caméra USB 640x480 30 Hz et tracker
  start_enabled=true/debug false. Le code VISION lancé sans follower
  confirme que start_enabled concerne le tracker (observation,
  non actionnement de suivi). Aucun fichier de configuration
  utilisateur incluant secret n'est incorporé.
- Qualification interface et supervision des profils, pas une
  qualification de la disponibilité de tous les contrôleurs enfants,
  ni de l'exclusivité DDS ni des défauts matériels. Temps arrêt
  non mesurés ; graphe et absence de processus résiduels finaux
  non fournis. Le journal de 47/47 ne valide pas systemd.

### Évolutions à consigner (décisions de l'opérateur)

Gestion d'un utilisateur identifiable et possibilité de modifier
son mot de passe dans le web (vérification de l'ancien secret et
révocation à définir). Regrouper les fonctions liées à la session
dans un panneau Accès maintenance repliable, notamment déconnexion
moins exposée ; garder l'accès volontaire et lisible. Expliquer
la session actuelle de 30 min absolues, sans renouvellement,
révoquée à une nouvelle connexion ou arrêt serveur. Prévoir durée
configurable et « Rester connecté » borné/révocable pour le confort
domestique, sans affaiblir l'autorisation de commande. Pour l'heure
aucune modification fonctionnelle ni nouvelle procédure de test
liée à ces demandes. Dernière étape restante : systemd des deux
composants, après lecture de l'état réel et accord opérateur,
manager IDLE et sans profil automatique, SBE distinct. Aucun
service activé ni main modifié.

## Réactivation ciblée du journal — 2026-12-30

Base `a71016c` (audit SBE clôturé). L'ancien panneau log est alimenté
par les topics historiques `/qbo_social/events`, `intent` et
`decision_trace` ; le dialogue D6 n'y fournit pas la chronologie complète.
Le journal réutilise le panneau, le cache diagnostic existant, le topic
de décision énergétique facultatif et la mémoire privée QBOD v1 du SBE.
Aucune dépendance d'import à qbo_social, aucune écoute ASR brute, aucune
commande ajoutée, aucune nouvelle table ou base. Un seul worker de lecture
par serveur, lectures bornées, origine exacte et session HTTPS vérifiée
avant et après lecture ; déconnexion/expiration écartent la réponse privée.
Le WebSocket ne transporte que les transitions techniques projetées du
nouveau journal. Le texte de la mémoire n'est jamais poussé par WebSocket.
Les autres observations historiques, le pilotage et les diagnostics
existants sont inchangés.

Qualification hors robot : **118/118** tests Python, **26/26** tests JS.
Cas couverts : transitions/dédoublonnage, péremption, autonomie de
l'interface, absence de base, permissions et schema v1, lecture pendant
écritures WAL, limitation et ordre des événements, date non qualifiée,
non-divulgation par défaut, texte sur requête corrélée uniquement,
origine/authentification/révocation, sélection et copie explicite,
neutralisation du HTML et rejet des réponses privées obsolètes.
Essai complémentaire du writer de dialogue existant sur base temporaire :
lecture pendant activité et après fermeture, absence de texte par défaut
et texte demandé pour un seul échange, PASS. Pas d'essai matériel
ni de navigateur PC dans cette préparation.

Le probe real HTTPS `scripts/probe_journal.py` est sans publication,
commande, ou demande de texte privé. Qualifier les vrais événements,
le texte volontaire et le presse-papiers depuis le navigateur, puis
consigner les résultats et valider avant fusion. Les transitions natives
sont une chronologie courte de réception, pas un journal exhaustif des
processus ni une qualification de l'authenticité DDS. Le défaut d'horloge
relevé dans l'audit SBE reste à traiter indépendamment.

### Clôture et qualification réelle sur Qbo — 2026-12-30

Version de code qualifiée : `d5b0ef8` (`feat/interface-journal`).
Compilation colcon ciblée réussie ; services `qbo_interface`,
`qbo_bringup` et `qbo_social_energy` actifs selon le retour opérateur.
Le journal est confirmé fonctionnel dans le navigateur. Le probe
`scripts/probe_journal.py` en HTTPS réel est **PASS 12/12** :

- accès anonyme et origine absente refusés, connexion HTTPS existante
  acceptée, contrôles du tableau de bord et du journal présents ;
- demande de texte en masse refusée, transitions techniques dans le
  snapshot passif sans texte ; catégories observées AIML, ENERGY,
  LISTEN, TTS ; diagnostics natifs et Bringup toujours présents ;
- lecture de la mémoire existante sans texte, au moins un échange
  disponible, sélection corrélée de 8 événements couvrant AIML,
  LISTEN, SBE et TTS ;
- révocation de session confirmée et accès au journal refusé ensuite.

Les tests hors robot (118/118 Python, 26/26 JS) restent applicables
sans modification du code d'exploitation. La qualification réelle
ne sollicite pas le texte privé ni le presse-papiers ; le fonctionnement
global du panneau est confirmé par l'opérateur, mais les résultats
détaillés d'affichage volontaire du texte, de masquage, de sélection et
de copie dans le navigateur ne sont pas fournis séparément. Ne pas
transformer le PASS du probe en validation individuelle de ces gestes.
Aucun texte reconnu, identifiant d'échange, secret ou trace privée
ajouté à la documentation. Aucun test de déplacement, de recharge
ou de mutation de profil demandé. Les ajustements ergonomiques
restent à traiter séparément, sans rouvrir les diagnostics ou Bringup.

**Statut :** qualification nominale du journal validée par l'opérateur
le 30 décembre 2026 ; fusion fast-forward sur main autorisée.
Ce dernier commit ne modifie que la documentation ; aucune
reconstruction ni relance des services nécessaire.
