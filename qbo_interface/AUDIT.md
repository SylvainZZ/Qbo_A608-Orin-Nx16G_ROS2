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
du cycle de vie réel ROS reste à faire sur Qbo, puis à consigner ici.

### 1D — Protocole de qualification opérateur (en attente)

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
