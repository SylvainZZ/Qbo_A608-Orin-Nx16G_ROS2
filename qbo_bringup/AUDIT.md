# Audit et fiabilisation de qbo_bringup

- Statut : **audit Bringup manuel nominal clôturé le 26/12/2026 ; 3C.4.3 validée sur Qbo (70/70, cinq profils, arrêt global 3,124 s) ; intégration sur main autorisée pour le périmètre manuel nominal ; qualification système/dégradée reportée**
- Date de référence : 26 décembre 2026
- Version du document : 1.0.0 (documentation ; version logicielle inchangée 0.1.1)
- Version initiale du package : 0.1.1
- Branche de travail : `feat/bringup-reliability`
- Référence Git initiale : [39f56a4](https://github.com/SylvainZZ/Qbo_A608-Orin-Nx16G_ROS2/commit/39f56a4bceb9ffb8541de94081afe5681e76e543) — merge ReSpeaker V0.2.2.

Ce document est le journal de référence de l'audit. Il doit être actualisé à chaque étape, en distinguant les constats du code, les observations sur Qbo, les choix validés et les tests encore à effectuer. Les documents historiques redondants sont archivés, préservés intégralement, lors de la clôture documentaire ; [README.md](README.md) est le guide d'exploitation actuel. La qualification et l'accord de l'opérateur conditionnent l'intégration. Le 26/12/2026, l'opérateur a explicitement autorisé la fusion du périmètre nominal manuel validé ; les scénarios système/dégradés restent des chantiers non qualifiés.

## 1. Objectifs et contraintes

- Fiabiliser le démarrage, l'arrêt et la reprise des profils ROS 2.
- Préserver les interfaces existantes, en particulier `/qbo_bringup/manage_profile` et les diagnostics exploités par Qbo Social.
- Conserver les acquis des packages qbo_arduqbo, qbo_driver (Listen, Talk, AIML), qbo_vision et qbo_respeaker.
- Aucun changement des contrôleurs ou de la logique SBE sans justification et accord explicite.
- Ne pas réintroduire SMACH. Son expérimentation est abandonnée par décision de l'opérateur.
- Favoriser une architecture simple, des responsables uniques et des essais progressifs. Pas de migration systématique vers les Lifecycle Nodes.
- Pas de lancement/mouvement automatique sans conditions de sécurité préalablement définies ; aucun test simulé ne constitue une qualification matérielle.
- Les modifications seront limitées au périmètre validé de chaque étape. Pas de nettoyage Git global ni de modification des périphériques ou services système sans accord.

## 2. Phase 0 — Audit statique (validée)

L'audit initial porte sur main à la référence ci-dessus. Il est réalisé en lecture seule, sans création préalable de branche ni modification de code.

### 2.1 Inventaire

Package Python ament_python, version 0.1.1 dans package.xml et setup.py. Un exécutable déclaré : qbo_bringup_manager. Deux classes structurantes dans [qbo_bringup_manager.py](qbo_bringup/qbo_bringup_manager.py) : ProfileProcess (subprocess) et QboBringupManager (service, dépendances, diagnostics). Un CLI d'aide (qbo_profile.sh), un script de test d'intégration et trois tests de lint/copyright. Huit launch files installés et huit documents Markdown dans l'état initial.

| Launch file | Rôle initial | Observation |
|---|---|---|
| qbo_startup.launch.py | Diagnostics Orin, ArduQbo, Dynamixel, PicoTTS | Ancien point d'entrée systemd |
| qbo_system.launch.py | SBE, événements réseau/temps, dashboard optionnel | Manager commenté ; ne constitue pas un démarrage autonome complet |
| profile_minimal.launch.py | Diagnostics Orin et matériel ArduQbo/Dynamixel | Socle technique à conserver |
| profile_vision.launch.py | USB caméra, tracker, reconnaissance, follower | Duplique et diverge du launch nominal qbo_vision |
| profile_navigation.launch.py | MINIMAL + stub navigation | Réinclut MINIMAL ; exécutable stub non déclaré |
| voice_input.launch.py | Whisper via venv dédié | Chaîne à préserver |
| voice_output.launch.py | PicoTTS | Chaîne à préserver |
| conversation_engine.launch.py | AIML via venv dédié | Chaîne à préserver |

Les six profils du manager sont MINIMAL, VISION, NAVIGATION, VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE. FULL n'est pas implémenté, contrairement à certains exemples de documentation. Le ReSpeaker dispose de son launch indépendant et n'est pas encore intégré dans le bringup.

### 2.2 Architecture initiale et interfaces

```mermaid
flowchart TD
    SYS["systemd / lancement manuel"] --> L["qbo_system.launch.py"]
    L --> S["qbo_social"]
    S --> M["system_mode_manager"]
    M -->|Intent| A["action_executor + BringupClient"]
    A -->|ManageProfile| B["qbo_bringup_manager"]
    B --> P["ProfileProcess / ros2 launch"]
    P --> C["Contrôleurs et capacités"]
    B -->|diagnostics| D["diagnostics_adapter"]
    C -->|diagnostics| D
    D -->|PROFILE_STATUS et événements| M
    L -. "Manager commenté" .-> B
```

Le service `qbo_msgs/srv/ManageProfile` accepte START, STOP, RESTART et STATUS. Les états initiaux sont STOPPED=0, STARTING=1, RUNNING=2, STOPPING=3, ERROR=4. Le manager publie sur /diagnostics toutes les deux secondes. Le mécanisme est inspiré du cycle de vie, mais ne constitue pas une implémentation de Lifecycle Nodes natifs.

Le SBE consomme des événements structurés : son system_mode_manager ne s'abonne plus directement à /diagnostics. Le diagnostics_adapter produit notamment PROFILE_STATUS et le diagnostics_inspector surveille la présence des composants. Conserver cette séparation.

### 2.3 Registre des constats statiques

Priorités P0 : blocage/double contrôle/sécurité ; P1 : fiabilité ; P2 : intégration, maintenance, documentation. Ces constats sont visibles dans le code ; leurs conséquences sur le robot ne sont pas toutes reproduites.

| ID | Priorité | Constat | Action envisagée |
|---|---|---|---|
| BR-01 | P0 | Manager commenté dans qbo_system.launch.py alors que le SBE attend PROFILE_STATUS | Point d'entrée technique indépendant |
| BR-02 | P0 | NAVIGATION exige MINIMAL mais le réinclut ; dépendance confondue avec inclusion ; arrêt MINIMAL sans contrôle des dépendants | Une seule instance par profil ; dépendances explicites et arrêt ordonné |
| BR-03 | P0 | Profil VISION lance toujours le follower et charge face_follower.yaml (tête autorisée) ; le launch nominal Vision désactive le follower par défaut et ses mouvements s'il est lancé | Réutilisation du launch nominal, sans mouvement implicite |
| BR-04 | P1 | RUNNING juste après Popen, sans disponibilité des interfaces ; surveillance du seul parent | Distinguer processus vivant et composant prêt ; qualification par profil |
| BR-05 | P1 | Un profil ERROR reste dans active_profiles ; la liste publiée peut être interprétée RUNNING par le SBE | État technique fiable ; conserver le contrat de diagnostic et qualifier les réactions du SBE |
| BR-06 | P1 | STOP refusé hors RUNNING, RESTART bloqué après certaines erreurs ; attente synchrone et nettoyage incomplet possible | Arrêt borné, ordonné, vérification des groupes enfants, reprise contrôlée |
| BR-07 | P1 | stdout/stderr des launch enfants envoyés à DEVNULL | Journalisation utile sans pipes non consommés |
| BR-08 | P1 | target_nodes et failed_nodes prévus par le service mais gestion partielle absente ; active_nodes contient des profils | Préserver le service, clarifier et sécuriser la sémantique |
| BR-09 | P1 | Le test existant valide surtout success ; scénario VISION RESTART après arrêt de MINIMAL incohérent | Tests unitaires et intégration distincts |
| BR-10 | P2 | Manifeste historique SMACH, dépendances ROS incomplètes ; CLI non installé explicitement | Nettoyage ciblé et manifeste fidèle |
| BR-11 | P2 | Launch audio/vision redondants et chemins venv absolus | Réutiliser les définitions nominales, rendre les chemins configurables si pertinent |
| BR-12 | P2 | NAVIGATION stub, FULL documenté mais absent | Ne pas activer la navigation durant cet audit ; documenter les limites |
| BR-13 | P2 | ReSpeaker V0.2.2 absent du bringup | Intégration dans MINIMAL validée par l'opérateur, indépendante de Whisper |
| BR-14 | P2 | Stratégies systemd documentées divergentes du code | Un point d'entrée de référence, procédures versionnées et essais à froid |

Fichiers de référence : [qbo_system.launch.py](launch/qbo_system.launch.py), [profile_navigation.launch.py](launch/profile_navigation.launch.py), [profile_vision.launch.py](launch/profile_vision.launch.py), [ManageProfile.srv](../qbo_msgs/srv/ManageProfile.srv), [qbo_face_vision.launch.py](../qbo_vision/launch/qbo_face_vision.launch.py), [system_mode_manager.py](../qbo_social/qbo_social/system_mode_manager.py), [diagnostics_adapter.py](../qbo_social/qbo_social/adapters/diagnostics_adapter.py).

### 2.4 Documentation initiale

README.md, Readme.md, INSTALLATION_CHECKLIST.md et INTEGRATION_GUIDE.md : procédures d'installation et d'intégration anciennes ou redondantes. Systemd_setup.md : modèles systemd/timer à réviser selon l'installation réelle. D435_setup.md : procédure JetPack 6.2 à distinguer du JetPack 6.1 actuel. Doc_qbo_fr.md et Doc_qbo_en.md : documentation matérielle historique à préserver. Toute consolidation doit conserver les informations utiles ; aucune suppression documentaire pendant la phase 2A.

## 3. Phase 1A — Référence terrain au repos (validée)

### 3.1 Protocole et conditions

Le robot était au repos, sans application ROS 2 ; aucune commande de démarrage, d'arrêt, de contrôle matériel ou de mouvement émise par le script. Audit en lecture seule sous l'utilisateur habituel, sans sudo. Collecte système, Git, environnement, systemd, processus, USB/UDEV, ALSA/PulseAudio, graphe ROS 2 et écoute passive des diagnostics. Aucun fetch Git sur Qbo. Les deux rapports bruts ont été conservés par l'opérateur/chat ; ils ne sont pas intégrés au dépôt (éviter la publication d'identifiants, de chemins personnels et de journaux bruts).

- Script : qbo_bringup_audit_phase1_v1_0_0.sh.
- Rapport : qbo_bringup_phase1_20261225_184940_h4wHBR.log.
- Début : 18:49:40 ; fin : 18:49:58 (heure locale). Durée : 18 s, 671 lignes.
- Relevé ponctuel, sans qualification fonctionnelle du matériel.
- Le script crée un rapport local ; les CLI de découverte ROS utilisent des participants temporaires.

### 3.2 Plateforme et installation

| Indicateur | Valeur |
|---|---|
| Plateforme | Seeed Studio A608 / Jetson Orin NX 16 Go (aarch64) |
| OS | Ubuntu 22.04.5 LTS |
| L4T / noyau | R36.4.0 / 5.15.148-tegra, cohérents avec JetPack 6.1 ; version du métapaquet JetPack non renseignée |
| ROS / Python | Humble / Python 3.10.12 pour les deux venv |
| Workspace | /home/qbo-v2/qbo_ws |
| HEAD / origin/main local (cache) | 39f56a4 / 39f56a4 |
| Launch files | 8/8 identiques entre sources locales et installation résolue |
| Overlay usb_cam | qbo_usb_cam_ws/install/usb_cam présent dans AMENT_PREFIX_PATH |
| Packages résolus | bringup, msgs, arduqbo, driver, vision, respeaker, social, navigation, usb_cam |

Le compte utilisateur appartient notamment aux groupes dialout, audio et video. UDEV : QBoard1 -> ttyUSB0, QBoard2 -> ttyUSB1, Dynamixel -> ttyUSB2, cam_usb -> video6, lecture/écriture autorisées. D435 détectée à 5 Gbit/s ; ttyLidar absent, sans incidence sur l'audit actuel. ReSpeaker VID/PID 2886:001a détecté, accès lecture/écriture, power/control=on et runtime_status=active ; aucun accès de contrôle USB testé. PulseAudio : source ReSpeaker stéréo 16 kHz, sortie analogique Orin 44,1 kHz, tous les flux IDLE et aucune capture/lecture active.

### 3.3 systemd et démarrage réel

L'opérateur confirme qu'avant les travaux sur SBE le démarrage automatique utilisait qbo_startup.launch.py ; il a depuis été désactivé. À présent, les packages sont lancés indépendamment dans plusieurs terminaux ; durant les essais SBE, le manager, le SBE et le dashboard étaient lancés séparément.

- qbo_bringup.service et qbo_bringup.timer : chargés, inactifs et désactivés.
- ExecStart du service système : sources Humble/workspace puis ros2 launch qbo_bringup qbo_startup.launch.py.
- Utilisateur qbo-v2, WorkingDirectory du workspace, Restart=on-failure, RestartSec=10 s, KillMode=control-group, KillSignal=SIGTERM, TimeoutStopSec=90 s, StartLimitIntervalSec=0.
- Dépendances obligatoires network-online.target et jtop.service à réexaminer.
- jtop actif ; PulseAudio et PipeWire actifs dans la session utilisateur. Disponibilité audio sans session graphique et overlay usb_cam via systemd à qualifier.
- Aucun node applicatif ni service ROS détecté ; écoute /diagnostics limitée à 7 s, code 124 attendu. Aucun processus Qbo recherché détecté.

### 3.4 Constats complémentaires du terrain

| ID | Constat observé | Traitement |
|---|---|---|
| AUD-01 | ros2 pkg executables qbo_bringup retourne qbo_bringup_manager et smach.py, alors que seul le premier est déclaré par les sources | Résidu d'installation probable ; nettoyage ciblé en phase 2B après vérification |
| AUD-02 | Service systemd installé lance qbo_startup.launch.py, inactif | Reconfigurer seulement pendant l'intégration système |
| AUD-03 | Overlay usb_cam extérieur au workspace principal | Préserver lors des déploiements |
| AUD-04 | git submodule status échoue (code 128), aucune correspondance .gitmodules pour realsense-ros ; modifications locales de realsense-ros, pyc suivi et qboard2_probe.py non suivi | Hors périmètre immédiat ; préserver tous les fichiers locaux, ne pas nettoyer automatiquement |
| AUD-05 | ReSpeaker présent et accessible sans sudo | Acquis à conserver en phase 5 |
| AUD-06 | Audio disponible dans la session utilisateur actuelle | Vérifier démarrage sans ouverture de session en phase 6 |

## 4. Phase 1B — Bringup Manager seul (validée)

### 4.1 Protocole

Conditions : robot au repos, aucun profil, SBE et interface web arrêtés. L'opérateur démarre uniquement le manager depuis son terminal :

```bash
cd ~/qbo_ws
source install/setup.bash
ros2 run qbo_bringup qbo_bringup_manager
```

Dans un autre terminal :

```bash
ros2 node list
ros2 service list | grep qbo_bringup
cd ~
bash qbo_bringup_audit_phase1_v1_0_0.sh
```

Rapport qbo_bringup_phase1_20261225_190907_DIuKu9.log, 19:09:07 à 19:09:25, 18 s, 723 lignes. Le graphe ROS interrogé sans daemon identifie uniquement /qbo_bringup_manager. Service /qbo_bringup/manage_profile (qbo_msgs/srv/ManageProfile) et six services de paramètres standard présents. Trois messages /diagnostics dans la fenêtre de 7 s : niveau 0 (OK), active_profiles_count=0, active_profiles=none, six profils disponibles. Aucun contrôleur ou flux audio actif détecté. L'écoute de diagnostics se termine au timeout prévu (code 124), non considéré comme une erreur.

Deux processus liés au lancement manuel observés : lanceur PID 50371 et node PID 50378 (PPID 50371). Un daemon ros2cli est également présent, probablement consécutif à la CLI utilisée avant l'audit ; ce n'est pas un contrôleur Qbo.

### 4.2 Comparatif ponctuel des ressources

| Mesure | Phase 1A (repos) | Phase 1B (manager seul) |
|---|---:|---:|
| RAM système utilisée | 2,0 Gio | 2,1 Gio |
| RAM disponible | 12 Gio | 12 Gio |
| Swap utilisée | 0 Gio | 0 Gio |
| Charge moyenne 1 min | 0,03 | 0,05 |
| Nodes applicatifs détectés | 0 | 1 |
| Profils actifs | 0 | 0 |
| CPU / MEM du manager selon ps | sans objet | 1,0 % / 0,2 % |

Mesures ponctuelles et arrondies ; la différence de mémoire globale n'est pas imputable intégralement au manager (CLI et daemon également présents).

### 4.3 Arrêt, résultats et limites

L'opérateur confirme ensuite l'arrêt du manager par Ctrl+C. Les commandes `ros2 node list --no-daemon` et `pgrep -af qbo_bringup_manager` ne retournent rien. Ce résultat valide l'arrêt du manager **au repos, sans profil actif**. Aucune conclusion sur le nettoyage des processus enfants lors d'un arrêt de profil.

- [x] Démarrage indépendant sans SBE ni interface web.
- [x] Service ManageProfile exposé.
- [x] Diagnostics OK et liste vide de profils actifs.
- [x] Aucun démarrage implicite de profil détecté.
- [x] Arrêt du manager seul observé par l'opérateur.
- [ ] Appels effectifs START/STOP/RESTART/STATUS et gestion des erreurs.
- [ ] Arrêt de groupes enfants, reprise après défaillance.
- [ ] Disponibilité matérielle des profils, intégration SBE, démarrage à froid et qualification finale.

Décision : phase 1 validée pour ce périmètre. Aucun changement de code, compilation ou configuration pendant les phases 0 et 1.

## 5. Architecture cible et décisions

### 5.1 Responsabilités

| Composant | Responsabilité cible |
|---|---|
| Linux/systemd | Démarrer/arrêter les services techniques ; journalisation et supervision système |
| qbo_bringup | Comment démarrer et arrêter : processus, dépendances, état technique, disponibilité, sécurité d'exécution |
| qbo_interface | Interface homme-machine : supervision, opérations techniques, maintenance indépendante du SBE |
| qbo_social / SBE | Quand et pourquoi utiliser les capacités : modes, objectifs, décisions et arbitrage comportemental |

Le mode maintenance doit permettre de travailler avec manager et interface indépendants du SBE, sans commandes comportementales automatiques. Les demandes techniques passent par le service ManageProfile, et non par un shell arbitraire ou un second gestionnaire de processus. Les capacités et états réels proviennent du manager ; le SBE ne doit pas interpréter un processus en erreur comme une capacité disponible. Le mode maintenance n'est pas une garantie matérielle d'interdiction de mouvement : protections et protocole physique restent obligatoires.

### 5.2 Interface web : décision d'orientation

L'opérateur souhaite une interface web démarrable par systemd, même si le SBE ne fonctionne pas, pour piloter les profils. Le dashboard actuel [app_qbo.py](../qbo_social/qbo_social/app_qbo.py) repose sur aiohttp/WebSocket sur le port 8080, reçoit directement /diagnostics, mais ses demandes de profil dépendent actuellement des intents et de l'Action Executor du SBE ; le profil affiché dépend du service GetParameters du system_mode_manager. Aucune commande directe ManageProfile dans ce backend. Il existe une ancienne interface liée à SMACH dans qbo_interface.

Proposition : réutiliser qbo_interface comme package de supervision, en conservant les fonctionnalités et la présentation utiles du dashboard actuel. Migration et service systemd à définir dans la phase 4/6, sans modification de SBE, Listen, Talk, AIML ou Vision à ce stade. Ne pas supprimer l'interface actuelle avant remplacement et validation. Les contrôles techniques doivent être indisponibles lorsque le manager ne répond pas, et leur résultat refléter la réponse/état réel plutôt qu'un simple accusé d'envoi.

Le serveur actuel écoute sur 0.0.0.0:8080 ; aucun mécanisme d'authentification identifié dans le handler WebSocket examiné. Avant une exposition permanente : définir accès restreint, authentification/autorisation des commandes, validation des entrées, contrôle des transitions et absence d'exécution de commandes arbitraires. Pas d'exposition publique de l'interface de pilotage.

### 5.3 Choix validés et choix restant à confirmer

- **Choix validé :** ReSpeaker V0.2.2 dans MINIMAL, indépendant de VOICE_INPUT. Le composant reste qualifié individuellement ; intégration et qualification nominale au niveau du profil réalisées en phase 5A anticipée ; coexistence nominale validée en 3C.4.3 ; scénarios USB dégradés restant à qualifier.
- **Validé :** abandon de SMACH et suppression ciblée des références résiduelles après vérification. Pas de suppression du package qbo_interface sans évaluer les éléments utiles.
- **Validé :** branche dédiée, documentation par phase, accord avant le passage à l'étape suivante et merge après qualification.
- **Orientation retenue :** conserver ProfileProcess/subprocess dans un premier temps ; ROS Launch événementiel envisageable pour améliorer le suivi ; Lifecycle Nodes non imposés.
- **À définir :** ordre et conditions exacts du démarrage nominal, activation manuelle/automatique de MINIMAL et du SBE, règles de maintenance/arbitrage, critères de disponibilité par profil, stratégie de reprise et politique systemd.
- Navigation et mouvement automatique restent hors qualification de cette phase ; ne pas activer le stub ni le follower sans protocole.

## 6. Feuille de route et critères de validation

| Phase | Objectif | État / critère de sortie |
|---|---|---|
| 0 | Audit GitHub | Validée : inventaire et constats |
| 1A | État terrain au repos | Validée : référence système, USB, Git, ROS |
| 1B | Manager indépendant | Validée : service, diagnostics, aucun profil, arrêt au repos |
| 2A | Branche et documentation initiale | Validée : diff limité à AUDIT.md ; main inchangée |
| 2B | Nettoyage SMACH ciblé | Validée : compilation classique ciblée, absence des résidus recherchés, manager IDLE et arrêt |
| 2C | Consolidation des launch files | Sources consolidées ; démarrage technique sans profil et refus sûrs validés sur Qbo |
| 3 | Fiabilisation des profils | Nominal validé sur Qbo ; protections et cascade vérifiées sur fixtures réelles de processus Linux/ROS Launch ; défaillances matérielles restantes non qualifiées |
| 4 | Interface web indépendante et maintenance | Reportée au chantier interface/SBE ; pas d'interface de maintenance indépendante validée |
| 5 | Intégration des composants qualifiés | Intégration nominale ReSpeaker et cinq profils validée (5A anticipée et 3C.4.3) ; périphériques indisponibles/reconnexion via Bringup restant à qualifier |
| 6 | Démarrage autonome SBE et systemd | Reporté au chantier intégration système, démarrage actuel manuel ; aucune activation systemd pendant l'audit |
| 7 | Qualification finale et documentation | Documentation consolidée, nominal manuel qualifié ; protocole dégradé et démarrage à froid/système non qualifiés ; intégration manuelle nominale autorisée ; critères système/dégradés reportés |

La documentation initiale a été validée par l'opérateur (branche feat/bringup-reliability, commit 546a2ee). La phase 2B est validée par l'opérateur sur Qbo ; passage à la phase 2C autorisé. La migration du dashboard et les changements de systemd ne relèvent pas de la phase 2A.

## 6.1 Phase 2B — Nettoyage ciblé SMACH

### Périmètre et décisions

L'opérateur confirme la suppression de l'ancienne architecture et la poursuite de l'audit sur la branche dédiée après récupération du commit 546a2ee.

La recherche des références au superviseur, à QboWebServer, run_web_server et launch_utils dans le dépôt initial ne révèle pas d'utilisateur actif de ces composants en dehors de l'ancienne architecture qbo_interface. La recherche GitHub est une vérification statique, non une preuve de l'absence de consommateurs externes.

- Suppression du launch smach_qbo, des deux anciens superviseurs, du serveur web couplé à ces superviseurs, de ses trois ressources web et de l'utilitaire de lancement de processus réservé à cette architecture (y compris son sous-package vide).
- Conservation du package ament_python qbo_interface, de son marqueur de ressource, de ses tests et de son initialiseur. Il ne possède volontairement plus d'exécutable applicatif à cette étape.
- Correction du manifeste et de setup.py de qbo_interface : plus d'entry point ni de ressources obsolètes, suppression des dépendances runtime devenues inutiles ; ajout d'un README de transition.
- Correction de la description historique dans package.xml de qbo_bringup. Aucun changement de launch, du Bringup Manager, de ses états ou de ses interfaces ROS.
- Le dashboard actuel de qbo_social et ses ressources sont conservés à l'identique. Les mentions historiques SMACH dans la documentation/docstring de qbo_social et dans cet audit ne sont pas des dépendances actives ; elles sont préservées pour ne pas modifier le SBE pendant cette phase.
- Les versions des packages restent 0.1.1 jusqu'à une version de développement/qualification explicitement décidée.

### Contrôles et validation sur Qbo

Contrôles statiques : syntaxe de setup.py, XML des manifestes et cohérence des ressources installées ; vérifier que le diff n'affecte que qbo_bringup et qbo_interface. Les tests de compilation ROS 2 et d'installation sont à réaliser sur Qbo ; ils ne sont pas réputés réalisés en environnement distant.

Conditions : manager arrêté, aucun profil ni node matériel démarré, systemd Qbo maintenu désactivé. Récupérer la branche en fast-forward uniquement. Préserver les modifications Git locales et les autres packages. Le nettoyage des anciens fichiers installés doit être limité aux répertoires isolés build/qbo_bringup, install/qbo_bringup, build/qbo_interface et install/qbo_interface ; privilégier un déplacement de sauvegarde hors workspace, jamais un nettoyage global. Puis reconstruire uniquement ces deux packages.

Critères de sortie :

- [x] Compilation ciblée réussie (qbo_bringup et qbo_interface).
- [ ] Sorties explicites de ros2 pkg prefix après reconstruction non recopiées ; exécutables vérifiés et installations locales contrôlées. Vérifier de nouveau à la phase 2C.
- [x] ros2 pkg executables qbo_bringup affiche uniquement qbo_bringup_manager ; qbo_interface ne déclare aucun exécutable.
- [x] Aucune trace SMACH détectée par find dans les deux installations reconstruites.
- [x] Le Bringup Manager démarre seul, expose ManageProfile et publie le diagnostic niveau 0 avec active_profiles_count=0, puis s'arrête sans processus résiduel.
- [x] Aucun profil actif déclaré ni contrôleur détecté lors du contrôle final ; aucune action systemd/mouvement demandée.

### Résultats réels et décision (25 décembre 2026)

- Première tentative : colcon build --symlink-install --packages-select qbo_interface qbo_bringup. Échec qbo_interface : option --editable not recognized ; qbo_bringup interrompu. Les avertissements AMENT_PREFIX_PATH correspondent aux dossiers d'installation déplacés pour la sauvegarde. Incompatibilité Colcon/setuptools >= 80 avec l'installation editable connue ([colcon-core #696](https://github.com/colcon/colcon-core/issues/696)), mais version setuptools locale non confirmée. Aucune rétrogradation ni modification de l'environnement Python.
- Contournement : isoler les artefacts de tentative puis colcon build --packages-select qbo_interface qbo_bringup (installation classique). Résultat : **2 packages finished**, 2,66 s ; qbo_interface 2,30 s, qbo_bringup 2,34 s, aucune erreur.
- Service /qbo_bringup/manage_profile visible ; trois messages de diagnostic en 7 s, niveau 0, message No active profiles (IDLE), active_profiles_count=0, active_profiles=none. Les horodatages sont espacés de 2 s et les six profils historiques sont déclarés dans ce test. Non-régression du manager au repos.
- Contrôles finaux recopiés par l'opérateur : seul qbo_bringup_manager parmi les exécutables bringup, aucun exécutable interface, find sans trace SMACH dans les répertoires inspectés, pgrep sans processus manager et ros2 node list --no-daemon vide après Ctrl+C.

**Décision : phase 2B validée** pour le nettoyage et la non-régression du manager au repos. Les préfixes explicites seront contrôlés à la phase suivante ; ce test ne qualifie pas les profils actifs. Conserver la compilation classique ciblée pour la suite, sans --symlink-install.

## 6.2 Phase 2C — Point d'entrée technique et launch files

### Objectif et décisions

La phase 2B ayant été validée sur Qbo, cette étape consolide le démarrage sans lancer de nouveau matériel. Elle ne modifie aucun fichier des packages SBE, Vision, driver, hardware ou ReSpeaker.

- `qbo_startup.launch.py` devient le point d'entrée technique en maintenance : un seul node qbo_bringup_manager, sans START automatique, matériel, audio, SBE ou interface web. Le service systemd existant est désactivé : ne pas le réactiver avant la phase 6. Son ExecStart pointe déjà vers ce nom ; son comportement change donc s'il est réactivé.
- `qbo_system.launch.py` conserve sa composition SBE, ses paramètres et arguments existants, mais est explicitement documenté comme activation comportementale séparée. Le manager n'est pas lancé par ce fichier ; les messages ne prétendent plus que les nodes sont prêts. Un SBE actif peut demander des profils : ne pas le lancer en maintenance ou durant ce test. Son argument auto_start_profile reste un paramètre initial du SBE, non une garantie de désactivation du démarrage automatique.
- `profile_vision.launch.py` inclut uniquement le launch nominal qbo_vision/qbo_face_vision.launch.py, avec enable_follower=false et debug_image=false. La tête et la base ne sont pas commandées par un Face Follower dans cette configuration ; aucun essai de mouvement ni de vision matérielle ici.
- Le profil NAVIGATION est connu, mais désactivé : START/RESTART refusés avant toute opération sur les processus ; STATUS reste possible (STOPPED, motif explicite). Son launch direct lève une erreur explicite sans aucun node. Aucun stub ni inclusion de MINIMAL.
- Les dépendances sont des prérequis, jamais des inclusions implicites. Vérifier un profil prérequis enregistré et en état RUNNING avant Popen ; un profil dépendant n'est plus considéré comme preuve que MINIMAL existe. Cette vérification ne signifie pas que les interfaces matérielles sont déjà prêtes.
- Diagnostic available_profiles = cinq profils activables, disabled_profiles = NAVIGATION (nouvelle clé), active_profiles conserve le contrat existant. L'interface ManageProfile et les codes d'état ne changent pas.
- Profil MINIMAL et launch audio inchangés. ReSpeaker intégré seulement en phase 5, après fiabilisation du manager. Ne pas lancer deux fois le manager (ex. ros2 run et qbo_startup en parallèle). La détection d'un second manager externe, la protection de l'arrêt de dépendances, la disponibilité réelle et les processus résiduels restent à traiter/qualifier en phase 3.

### Contrôles effectués hors Qbo

Analyse syntaxique Python des cinq fichiers changés, tests simulés via API launch factice (manager seul, inclusion Vision sans follower, NAVIGATION refusé, mêmes exécutables SBE) et méthodes service avec processus factices (NAVIGATION START/RESTART refusés, STATUS STOPPED, Vision sans MINIMAL refusée, dépendance ERROR refusée, STATUS MINIMAL non déduit de VISION). Ces tests confirment les contrats statiques et la logique isolée, **pas** le comportement de ROS 2 Launch réel ni du matériel.

### Protocole de validation sur Qbo (lecture et requêtes sans activation)

Conditions : robot au repos, aucun node applicatif ni manager existant, service/timer systemd désactivés ; aucun profil ou SBE démarré. Compilation classique ciblée, sans modifier setuptools :

```bash
cd ~/qbo_ws/src
git pull --ff-only
cd ~/qbo_ws
colcon build --packages-select qbo_bringup
source install/setup.bash
ros2 pkg prefix qbo_bringup
ros2 pkg prefix qbo_interface
ros2 node list --no-daemon
```

Puis terminal 1 : `ros2 launch qbo_bringup qbo_startup.launch.py`. Terminal 2 : `ros2 node list --no-daemon`, `ros2 service list --no-daemon | grep /qbo_bringup/manage_profile`, `timeout 7s ros2 topic echo /diagnostics`. Attendu : uniquement /qbo_bringup_manager, diagnostic OK, active_profiles_count=0, cinq profils disponibles et NAVIGATION désactivé.

Après confirmation de cet état vide, les demandes ci-dessous ne doivent lancer aucun processus :

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STATUS'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'NAVIGATION', action: 'STATUS'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'NAVIGATION', action: 'START'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'NAVIGATION', action: 'RESTART'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'VISION', action: 'START'}"
```

Attendu : STATUS success=true, état STOPPED=0 ; NAVIGATION START/RESTART success=false, état STOPPED=0 ; VISION START success=false, message dépendance MINIMAL manquante, code de réponse ERROR=4 (refus, aucun profil créé). Relire /diagnostics et node list, puis Ctrl+C et vérifier absence du manager. Si une demande inattendue réussit, arrêter l'essai et ne lancer aucune autre commande de profil.

- [x] Compilation ciblée réussie selon confirmation opérateur ; valeurs exactes des deux préfixes non recopiées (chemin launch installé confirmé dans le log).
- [x] qbo_startup démarre seulement le manager, état IDLE.
- [x] STATUS et refus ci-dessus conformes et zéro profil actif après les requêtes.
- [x] Arrêt normal sans processus résiduel.
- [x] Aucune activation matérielle ou comportementale lors de cet essai.

Pas de START MINIMAL ni de lancement des autres profils : qualification physique séparée, avec conditions de sécurité. Résultats sur Qbo **validés le 25 décembre 2026** (commit 9e4e157).

Mesures et preuves communiquées par l'opérateur :

- Launch installé sous `/home/qbo-v2/qbo_ws/install/qbo_bringup/share/qbo_bringup/launch` ; manager PID 60759 seul ; service disponible.
- Avant les requêtes : trois diagnostics OK à 2 s d'intervalle (1798223769–1798223773), IDLE, zéro profil, cinq disponibles, NAVIGATION désactivé.
- STATUS MINIMAL et NAVIGATION : success=True, état 0, listes active_nodes/failed_nodes vides. NAVIGATION START et RESTART : success=False, état 0, motif explicite. VISION START : success=False, état 4, MINIMAL manquant, listes vides.
- Après requêtes : manager seul, trois nouveaux diagnostics OK (1798223865–1798223869), zéro profil.
- Ctrl+C : launch signale SIGINT, arrêt propre du PID 60759, sorties pgrep, node list et recherche service vides.
- L'opérateur confirme tous les tests conformes. Aucun profil matériel n'a été activé ; disponibilité réelle Vision, MINIMAL et audio non qualifiée par cette étape.


## 6.3 Phase 3A — Supervision des processus (Linux)

La phase 3 est découpée pour valider un changement à la fois :
- 3A : démarrage/arrêt des processus, conservation des erreurs, nettoyage avant relance, logs et arrêt du manager.
- 3B : prévention des doubles instances du manager et protection des dépendances lors de STOP/RESTART ; politique en cas de perte d'un prérequis, à définir avant implémentation.
- 3C : disponibilité effective des composants, défaillances de nodes enfants et qualification des profils réels ; critère de readiness à définir sans modifier les contrôleurs qualifiés.

### Constats du code au commit 9e4e157

Popen est immédiatement assimilé à RUNNING ; stdout/stderr sont jetés ; STOP refuse les profils ERROR ; le PGID est résolu via le PID du leader au moment de STOP, alors que celui-ci peut être mort ; wait final sans timeout ; une nouvelle instance peut remplacer le suivi de l'ancienne en erreur. L'arrêt global parcourt les profils dans l'ordre de démarrage et affiche All profiles stopped sans vérifier les retours. Ces constats ne prouvent pas que les incidents se sont produits sur Qbo.

### Corrections 3A

- Extraire ProfileProcess dans un module Python sans imports ROS (bibliothèque standard, Linux cible). Codes d'état et service ManageProfile inchangés.
- Popen avec start_new_session=True, conservation du PGID d'origine, stdout/stderr hérités du manager (pas de pipes non lus ni DEVNULL). Les logs de ROS launch restent également à leur emplacement habituel.
- Délai initial de 0,5 s pour détecter les échecs immédiats. RUNNING signifie strictement que le processus launch a survécu à ce délai, jamais que les contrôleurs ou périphériques sont prêts.
- En cas d'échec, conserver le profil en ERROR dans le suivi ; STOP peut nettoyer un profil ERROR, START/RESTART ne remplacent pas une ancienne instance avant succès du nettoyage. active_profiles et active_nodes conservent leur sens historique de profils suivis (y compris les erreurs), pas une liste des nodes ROS réellement actifs.
- Arrêt : SIGINT au leader launch (12 s max), puis SIGTERM au groupe d'origine (3 s max), puis SIGKILL à ce groupe (2 s max). Ne déclarer STOPPED qu'après disparition des membres vivants du groupe ; poll() récolte le retour du leader, les zombies orphelins éventuels sont à récolter par leur parent/init. En cas d'échec, état ERROR, entrée conservée. Le code cible Linux et utilise /proc pour distinguer les zombies.
- Arrêt global : profils dépendants en premier, MINIMAL en dernier ; afficher les échecs et code de sortie non nul si nettoyage incomplet. Gestion de KeyboardInterrupt et ExternalShutdownException ; fermeture du contexte ROS s'il est encore actif.
- Point d'entrée qbo_startup : fenêtre de 100 s avant escalade SIGTERM du launch extérieur et 10 s supplémentaires avant SIGKILL, pour laisser au manager le temps de nettoyer jusqu'à cinq profils (5 x 17 s + marge). Ce sont des budgets prévisionnels, non des durées mesurées sur Qbo. Les arguments sont pris en charge par ExecuteLocal/Node en Humble ; sources : https://github.com/ros2/launch/blob/humble/launch/launch/actions/execute_local.py et https://github.com/ros2/launch_ros/blob/humble/launch_ros/launch_ros/actions/node.py.

Limites : le groupe d'origine n'englobe pas nécessairement les descendants ayant créé une autre session ou un autre groupe ; l'arrêt normal est confié à ROS launch avant escalade. Il reste à qualifier les processus ROS enfants et les cas de perte brutale du manager (notamment SIGKILL), ainsi que la libération réelle des périphériques. Aucun redémarrage automatique. L'executor reste mono-thread ; START/STOP/RESTART sont synchrones et peuvent retarder les diagnostics pendant ces opérations. Pas de changement des profils matériels, de la logique SBE, ni de systemd. STOP/RESTART d'un prérequis avec dépendants actifs reste à protéger en 3B ; aucun essai de profil réel à cette étape.

### Vérifications hors robot

Syntaxe Python contrôlée, 7 tests unittest de supervision réussis sur de vrais processus Python Linux (3,901 s lors de l'essai de référence), dont refus de double START, sortie précoce, échec Popen, escalade, perte du leader avec enfant vivant dans le groupe, refus de démarrer avant nettoyage, reprise et échec de nettoyage injecté. Le test orphelin adopte et récolte son propre enfant de test uniquement. 5 tests unitaires supplémentaires de politique du manager réussis (0,004 s), avec classes de messages ROS simulées. Aucun ROS launch ni matériel réel exécuté hors Qbo ; ces résultats ne sont pas une qualification matérielle.

### Protocole 3A sur Qbo

Robot au repos, systemd désactivé, aucun SBE, profil ou contrôleur lancé ; ne pas activer les actionneurs. Compiler sans symlink-install, puis exécuter les tests ciblés avec le Python et l'environnement ROS du Jetson :

```bash
cd ~/qbo_ws/src
git branch --show-current
git pull --ff-only
git log -1 --oneline
cd ~/qbo_ws
colcon build --packages-select qbo_bringup
source install/setup.bash
ros2 node list --no-daemon
python3 -m unittest discover -s ~/qbo_ws/src/qbo_bringup/test -p 'test_*process*.py' -v 2>&1 | tee ~/qbo_phase3a_tests.log
echo "Code tests : ${PIPESTATUS[0]}"
```

Attendu : aucun node actif avant tests, 12 tests OK (7 processus locaux + 5 politique manager avec processus factices et vrais types ROS), code 0. La ligne ERROR Profile cleanup incomplete dans le test dédié est volontaire (échec injecté, pas un profil réel). Aucun START matériel.

Puis terminal 1 : `ros2 launch qbo_bringup qbo_startup.launch.py`. Terminal 2 : sourcer install/setup.bash, lister nodes et service, lire diagnostics sur 7 s, STATUS MINIMAL et refus VISION/NAVIGATION comme en 2C. Attendu : manager seul, IDLE, zéro profil. Ctrl+C au terminal 1 ; vérifier pgrep -af qbo_bringup_manager, node list --no-daemon et recherche du service vides. Joindre le log des tests et résultats ROS / launch, relever toute anomalie. Ces contrôles valident l'intégration technique à vide sur Qbo, pas encore les contrôleurs physiques.

- [x] Compilation classique ciblée (procédure confirmée conforme par l'opérateur ; sortie colcon non transmise).
- [x] Douze tests ciblés OK sur le Jetson.
- [x] Manager seul, IDLE, refus de profils conformes, absence de résidus après arrêt.
- [x] Aucune activation de matériel ou de comportement pendant les essais rapportés.
- [x] Résultats analysés et phase 3A validée avant phase 3B.

### Résultats mesurés sur Qbo — 25 décembre 2026

Référence de code : `7c6414f`. L'opérateur confirme la réussite des tests et l'arrêt du manager. Fichier transmis : `qbo_phase3a_tests.log` (analysé directement ; non ajouté au dépôt).

| Contrôle | Observation | Résultat |
|---|---|---|
| Politique manager (processus factices, types ROS du Jetson) | 5 tests OK | Conforme |
| Supervision Linux (processus Python de test) | 7 tests OK | Conforme |
| Total unittest | Ran 12 tests in 4.033s — OK | Conforme |
| Échec de nettoyage injecté | ERROR Profile cleanup incomplete: ['VISION'], suivi de ok | Attendu, pas un profil Vision réel |
| Arrêt global simulé | VOICE_INPUT, VISION, MINIMAL ; échec VISION conservé | Conforme |
| Graphe ROS | /qbo_bringup_manager seul et /qbo_bringup/manage_profile disponible | Conforme |
| Diagnostics | 3 publications OK (1798224499, 1798224501, 1798224503), IDLE, zéro profil, 5 disponibles, NAVIGATION désactivé | Conforme |
| MINIMAL STATUS | success=True, état STOPPED=0 | Conforme |
| NAVIGATION START | success=False, état STOPPED=0, motif de désactivation | Conforme |
| VISION START | success=False, état ERROR=4, MINIMAL manquant | Conforme |
| Après arrêt | pgrep manager, node list --no-daemon et recherche du service sans résultat | Conforme |

Les listes active_nodes et failed_nodes sont vides dans les trois réponses de service. Aucun mouvement ni profil matériel n'a été activé dans le protocole. Les sorties de compilation, le code shell PIPESTATUS et le journal complet du launch à l'arrêt ne sont pas inclus dans les éléments transmis ; les résultats unittest et l'absence de résidus à vide sont directement vérifiés dans les logs reçus.

**Décision : phase 3A validée sur Qbo dans son périmètre technique.** Les tests de processus réels Linux sont exécutés avec des fixtures Python, et les essais ROS sont réalisés à vide. Cela ne qualifie pas encore l'arrêt des contrôleurs matériels, la disponibilité effective des périphériques, ni la récupération des descendants ayant changé de groupe/session. Les limites de la section 3A restent ouvertes. Phase 3B reportée à la prochaine séance conformément à la décision de l'opérateur ; aucune modification fonctionnelle 3B dans le commit de clôture.

## 6.4 Phase 3B — Unicité, dépendances et états

### Décisions d'architecture approuvées par l'opérateur (26 décembre 2026)

1. Verrou local Linux flock, acquis avant création du node, pour une seule instance du manager sous le compte Qbo.
2. Conserver les dépendances techniques actuelles : tous les profils disponibles autres que MINIMAL exigent MINIMAL. NAVIGATION reste désactivé. Les dépendances conversationnelles additionnelles du SBE (VOICE_OUTPUT avant CONVERSATION_ENGINE, VOICE_OUTPUT et CONVERSATION_ENGINE avant VOICE_INPUT) ne sont pas imposées au bringup.
3. Refuser un STOP de prérequis tant qu'un dépendant est suivi, y compris ERROR non nettoyé ; pas d'arrêt en cascade sur une demande volontaire.
4. Appliquer les mêmes protections à RESTART et vérifier prérequis et launch avant tout STOP.
5. En cas de perte inattendue d'un processus de lancement indispensable : arrêt contrôlé des dépendants, pas d'arrêt sur un simple diagnostic WARNING ou une déconnexion USB dont le contrôleur assure la reprise.
6. Reprise explicite après ERROR par RESTART (ou STOP réussi puis START), aucun redémarrage automatique interne.
7. Corriger la publication des profils RUNNING et distinguer profils suivis et erreurs, sans modifier les messages ROS ni les scripts SBE.
8. Ne modifier aucun autre package, ni systemd ; conserver les interfaces.

Les décisions 5–7 seront implémentées en 3B.2 après validation de 3B.1. Raison : l'adapter diagnostics du SBE consomme active_profiles et system_mode_manager les considère RUNNING ; aujourd'hui les entrées ERROR conservées font encore partie de cette liste. Le watchdog SBE pouvant demander START, la correction des diagnostics et le refus de START sur ERROR doivent être traités ensemble. En 3B.1, le START de reprise d'un profil ERROR sans dépendant reste inchangé (phase 3A).

### Phase 3B.1 — Modifications

- Module `manager_lock.py` (bibliothèque standard, Linux). Verrou non bloquant sur `~/.local/state/qbo_bringup/manager.lock`. Le descripteur est non héritable après exec ; le verrou est tenu avant rclpy.init et jusqu'à la fin du nettoyage. En cas d'occupation ou d'impossibilité d'ouvrir/verrouiller le fichier, le processus refuse de démarrer et sort avec le code 1. Le fichier n'est jamais supprimé par le manager : ne pas le supprimer manuellement pendant son exécution.
- Portée : même compte Linux et même répertoire HOME sur Qbo, quel que soit ROS_DOMAIN_ID ; systemd futur devra utiliser le même compte et le même chemin. Ce n'est pas un verrou distribué, ni une protection contre les launches de contrôleurs directs. Si le manager est tué ou quitte après nettoyage incomplet, le verrou est libéré, mais les éventuels processus résiduels ne sont pas automatiquement supprimés. Qualification encore ouverte (3C et intégration système).
- Fonctions communes de recherche des prérequis manquants et des dépendants suivis (directs ou indirects). Tout dépendant suivi est conservativement bloquant, y compris état ERROR ou STOPPED encore enregistré. Une simple absence de leader ne prouve pas le nettoyage. Un STOP réussi du dépendant retire l'entrée.
- STOP et RESTART d'un prérequis avec dépendants suivis refusés avant tout appel à stop ou Popen ; message avec les profils bloquants et état actuel du profil demandé (STOPPED si absent). START d'un prérequis à récupérer avec dépendants encore suivis est aussi refusé, pour éviter de remplacer son processus.
- RESTART vérifie les dépendances RUNNING et le fichier launch installé avant tout arrêt ; START les revérifie après le STOP réussi, puisqu'ils peuvent changer pendant l'arrêt. Un refus préalable conserve l'état du profil demandé, contrairement au code de réponse ERROR historique de START sans prérequis. Une demande directe NAVIGATION START/RESTART reste désactivée.
- Arrêt global du manager inchangé (dépendants puis MINIMAL, vérification des résultats). Aucun nouveau mouvement, aucun lancement automatique, aucune évolution de diagnostic à cette étape.

### Vérifications hors robot

Syntaxe des fichiers Python vérifiée. 30 tests ciblés réussis :
- 7 tests réels de processus Python Linux (non-régression 3A), 3,902 s ;
- 5 tests de verrou Linux, 0,092 s : concurrence entre processus, reprise après libération normale et terminaison forcée de la fixture, échec d'ouverture, chemin stable, libération sur exception ;
- 18 tests de politique manager (5 historiques + 13 nouveaux), 0,054 s, avec processus factices et types ROS simulés : protection dans tous les états suivis, refus sans STOP/Popen, reprise après nettoyage, contrôle préalable et revérification des dépendances, fichier manquant, NAVIGATION désactivé, refus du démarrage avant rclpy.init.
Le test d'arrêt global imprime volontairement une erreur de nettoyage de VISION et le test de verrou occupé affiche une erreur volontaire. Aucun ROS launch matériel exécuté. Résultats sur Qbo en attente.

### Protocole 3B.1 sur Qbo (sans profil matériel)

Conditions initiales : robot au repos, systemd désactivé, aucun SBE, manager ou contrôleur actif, actionneurs en configuration sûre. Ne jamais lancer START MINIMAL ni un profil réel pour ces essais.

```bash
cd ~/qbo_ws/src
git branch --show-current
git pull --ff-only
git log -1 --oneline
cd ~/qbo_ws
colcon build --packages-select qbo_bringup
source install/setup.bash
ros2 node list --no-daemon
cd ~/qbo_ws/src/qbo_bringup/test
python3 -m unittest -v test_profile_process test_manager_process_policy test_manager_lock 2>&1 | tee ~/qbo_phase3b1_tests.log
echo "Code tests : ${PIPESTATUS[0]}"
```

Attendu : compilation classique sans erreur, aucun node initial, 30 tests OK et code 0. Les deux messages ERROR injectés, lock busy et Profile cleanup incomplete: ['VISION'], sont attendus. Les tests de terminaison forcée tuent uniquement leurs propres processus Python de test, jamais le manager réel.

Terminal 1 : `source ~/qbo_ws/install/setup.bash`, puis `ros2 launch qbo_bringup qbo_startup.launch.py`. Terminal 2 : sourcer install/setup.bash, vérifier node unique et état IDLE, puis :
```bash
timeout 8s ros2 run qbo_bringup qbo_bringup_manager
echo "Code deuxième manager : $?"
ros2 node list --no-daemon
ros2 service list --no-daemon | grep /qbo_bringup/manage_profile
timeout 7s ros2 topic echo /diagnostics
```
Attendu : refus explicite already running, code 1 (124 serait un échec du test), aucun deuxième node ou service, manager initial seul IDLE. En cas d'échec du verrou, arrêter les lancements et ne pas activer de profil.

Sans profil actif, contrôler les réponses suivantes :
```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STATUS'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'VISION', action: 'START'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'VISION', action: 'RESTART'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'NAVIGATION', action: 'RESTART'}"
```
Attendu : MINIMAL STATUS success=true état 0 ; VISION START success=false état 4 (historique), VISION RESTART success=false état 0 (profil réellement STOPPED et prérequis manquant), NAVIGATION RESTART success=false état 0. Si une activation inattendue réussit, arrêter l'essai. Le manager reste seul avec zéro profil.

Arrêter le terminal 1 (Ctrl+C), contrôler les trois recherches de résidus, puis relancer le manager par `ros2 run qbo_bringup qbo_bringup_manager`. Attendu : lancement possible malgré le fichier de verrou existant, service disponible, node unique, IDLE. Arrêter normalement et vérifier à nouveau pgrep, graphe et service. Ne pas supprimer manager.lock.

- [x] Compilation ciblée classique (installation sous le workspace confirmée par le log, sortie colcon non transmise).
- [x] 30 tests sur Jetson réussis.
- [x] Second manager refusé, premier toujours seul et IDLE.
- [x] Refus de profils et préconditions de RESTART conformes.
- [x] Libération du verrou après arrêt et nouveau lancement possible, aucun résidu.
- [x] Aucun profil matériel activé.
- [x] Validation de 3B.1 avant 3B.2.

### Résultats mesurés sur Qbo — 26 décembre 2026

Référence de code : `0738369`. Log `qbo_phase3b1_tests.log` analysé (non ajouté au dépôt) : **30/30 tests réussis en 4,293 s**. Les deux erreurs injectées `lock busy` et `Profile cleanup incomplete: ['VISION']` sont suivies de `ok` ; les tests de nettoyage, de refus avant STOP/Popen et de verrou réel sont tous conformes.

- Premier manager lancé par qbo_startup (PID 13461, launch installé sous le workspace). Deuxième lancement via ros2 run refusé avant création du node, message explicite, **code 1**.
- Graphe : manager seul et service manage_profile présent. Trois diagnostics OK espacés de 2 s (1798270037, 1798270039, 1798270041), IDLE, zéro profil actif, cinq profils disponibles, NAVIGATION désactivé.
- MINIMAL STATUS : True, état 0 ; VISION START : False, état 4 ; VISION RESTART : False, état 0 ; NAVIGATION RESTART : False, état 0 ; listes active_nodes et failed_nodes vides. Les logs du manager confirment les refus.
- Ctrl+C : PID 13461 terminé proprement ; pgrep, node list et recherche du service vides. Fichier manager.lock toujours présent (0 octet, permissions 0600, propriétaire qbo-v2).
- Nouveau lancement par ros2 run réussi sans supprimer le fichier ; second arrêt par Ctrl+C et les trois contrôles de résidus de nouveau vides.

**Décision : phase 3B.1 validée sur Qbo dans son périmètre à vide.** Les tests de politique utilisent des processus de test ; aucune activation d'un contrôleur matériel. La sortie colcon et le code shell du unittest ne sont pas inclus dans le message, mais le unittest indique OK, l'exécutable installé a fonctionné et l'opérateur confirme la réussite. Les limites concernant les descendants d'autres groupes et la récupération après disparition du manager restent ouvertes.


## 6.5 Phase 3B.2 — Perte de prérequis, reprise explicite et diagnostics

Phase 3B.1 validée sur Qbo. Mise en œuvre des décisions 5–7 approuvées le 26 décembre, sans modifier SBE, les launch files, les contrôleurs, les types de messages ROS ou systemd.

### Politique de protection

- Lors du timer de diagnostics (période nominale 2 s), relever les états des processus supervisés. Si un prérequis suivi est ERROR (par exemple son launch est sorti), arrêter les profils dépendants suivis, y compris ERROR encore à nettoyer, en ordre feuilles vers racine. Le prérequis en défaut reste suivi en ERROR. Une absence incohérente de prérequis dans le suivi provoque également un nettoyage défensif des dépendants, avec log explicite.
- L'arrêt en cascade utilise le mécanisme de ProfileProcess déjà validé en 3A, uniquement après perte du prérequis ; les commandes volontaires STOP/RESTART conservent leurs protections 3B.1. Une tentative est faite par dépendant affecté ; si elle échoue, l'entrée et le défaut restent présents et aucun retry automatique n'est effectué aux ticks suivants. Une demande explicite STOP/RESTART est nécessaire. Le nettoyage est poursuivi pour les autres dépendants affectés.
- Après un arrêt en cascade réussi, le dépendant est retiré du suivi (STOPPED). Si un nettoyage a échoué, RESTART du prérequis reste bloqué par ce dépendant jusqu'au succès d'un STOP explicite. Une fois le prérequis explicitement remis RUNNING, un client peut demander START des dépendants nettoyés ; le manager ne relance jamais automatiquement les profils.
- START d'un profil suivi en ERROR est refusé avec état ERROR=4 et indication RESTART ou STOP puis START. Aucun nettoyage/Popen n'est déclenché par START dans ce cas, même si les demandes se répètent. START d'un profil RUNNING reste refusé ; un autre profil déjà suivi doit être arrêté avant START. RESTART vérifie les prérequis et le fichier launch avant nettoyage, puis les vérifie de nouveau avant Popen. Le code de réponse ERROR pour une demande START sans prérequis (profil non suivi) est conservé : il s'agit d'un refus, pas d'un défaut mémorisé.
- Les avertissements de contrôleurs, pertes USB temporaires et diagnostics de périphériques ne déclenchent pas cette politique ; aucune souscription nouvelle à /diagnostics. Node enfant mort avec launch encore vivant : non détecté par cette protection (phase 3C).
- L'executor reste mono-thread. Le timer est nominal à 2 s mais la supervision et les arrêts restent synchrones, peuvent retarder les publications et ne constituent pas une sécurité temps réel. Budget d'arrêt inchangé (17 s par profil au maximum théorique des attentes ; jusqu'à 4 dépendants dans le graphe actuel). La vérification matérielle et des descendants hors groupe reste à faire.

### Publication des états

Le dictionnaire interne active_profiles conserve toutes les instances suivies pour permettre le nettoyage ; il ne signifie pas que tous les profils fonctionnent. Avant publication, la supervision est exécutée et les états sont relus.

| Clé diagnostic manager | Sémantique |
|---|---|
| active_profiles_count | Nombre de profils dont le processus launch est RUNNING |
| active_profiles | Liste des seuls RUNNING (ou none) |
| tracked_profiles | Liste de toutes les entrées suivies, y compris ERROR (ou none) |
| error_profiles | Liste des entrées en ERROR (ou none) |
| available_profiles / disabled_profiles | Inchangées |

Le diagnostic global reste ERROR tant qu'un profil est en ERROR, même si active_profiles_count vaut zéro. IDLE OK signifie aucune entrée suivie. Un échec de nettoyage automatique est explicité dans le diagnostic individuel du dépendant. Les noms et hardware_id des diagnostics sont conservés. Le champ historique active_nodes de ManageProfile reste la liste des profils suivis (pas une liste de nodes DDS) ; aucune modification d'interface de service.

Le SBE consomme active_profiles via diagnostics_adapter et considère les profils reçus comme RUNNING. La correction évite de lui annoncer un profil en ERROR comme actif. Le watchdog SBE peut encore émettre des START répétés ; le manager refuse ces demandes tant que le profil en défaut est suivi, sans relancer de processus. Les logs de refus peuvent se répéter. Une fois le défaut explicitement nettoyé/repris, le SBE peut demander des démarrages conformément à sa politique ; STOP réussi retire le défaut. La distinction commande manuelle/automatique (maintenance) et la qualification avec SBE actif restent en phase 4 ou qualification finale. RUNNING reste l'état du processus launch, pas une preuve de disponibilité du matériel.

### Vérifications hors robot

Syntaxe Python contrôlée ; **41/41 tests ciblés réussis en 5,102 s**, soit 7 tests processus Linux, 5 tests de verrou, 18 tests de politique manager (tests de reprise 3A adaptés à la décision explicite 3B) et 11 nouveaux tests de supervision/données diagnostiques.

Les nouveaux tests couvrent notamment :
- IDLE et noms/clés de diagnostics préservés, deux profils RUNNING, défaut indépendant exclu de active_profiles mais conservé dans tracked_profiles et error_profiles, état de transition WARN ;
- perte de MINIMAL : arrêt des quatre dépendants disponibles, y compris une entrée déjà en erreur, racine ERROR conservée, aucun Popen implicite ;
- échec d'arrêt en cascade : conservation, absence de nouvelle tentative automatique, blocage du RESTART racine, reprise après STOP explicite du dépendant ;
- refus répété de START sur ERROR, RESTART explicite, STOP puis START, pas de relance implicite des dépendants ;
- nettoyage défensif d'un prérequis absent et ordre transitif dans un graphe fictif plus profond ;
- essai intégré de la politique avec deux vrais processus Python Linux (fixtures MINIMAL/VISION), arrêt volontaire du leader de la fixture MINIMAL, constat ERROR et arrêt effectif du processus VISION, aucune instance ROS ni matérielle lancée.

Les messages ROS utilisés localement sont simulés ; sur Jetson ces tests utiliseront les vrais types ROS et des processus de test, jamais les contrôleurs de Qbo. Les deux erreurs injectées lock busy et Profile cleanup incomplete sont attendues. Aucune validation matérielle ou intégration SBE n'est revendiquée.

### Protocole 3B.2 sur Qbo à vide

Conditions : Qbo au repos, systemd et SBE arrêtés, aucun profil ni node actif ; actionneurs en configuration sûre. Ne jamais démarrer MINIMAL ou un profil réel pour cet essai.

```bash
cd ~/qbo_ws/src
git branch --show-current
git pull --ff-only
git log -1 --oneline
cd ~/qbo_ws
colcon build --packages-select qbo_bringup
source install/setup.bash
ros2 node list --no-daemon
cd ~/qbo_ws/src/qbo_bringup/test
python3 -m unittest -v test_profile_process test_manager_process_policy test_manager_lock test_dependency_supervision 2>&1 | tee ~/qbo_phase3b2_tests.log
echo "Code tests : ${PIPESTATUS[0]}"
```

Attendu : compilation sans erreur, aucun node initial, 41 tests OK et code 0. Les processus terminés de force sont exclusivement les fixtures de test. Vérifier particulièrement test_real_process_cascade, test_failed_cascade_not_repeated_and_blocks_recovery, test_start_error_never_cleans_or_replaces et test_independent_failure_visible_not_active.

Terminal 1 : `source ~/qbo_ws/install/setup.bash` puis `ros2 launch qbo_bringup qbo_startup.launch.py`. Terminal 2 :
```bash
source ~/qbo_ws/install/setup.bash
ros2 node list --no-daemon
ros2 service list --no-daemon | grep /qbo_bringup/manage_profile
timeout 7s ros2 topic echo /diagnostics
```
Attendu : seulement /qbo_bringup_manager, service présent, diagnostics OK IDLE, active_profiles_count=0 et active_profiles=none, tracked_profiles=none, error_profiles=none, cinq profils disponibles, NAVIGATION désactivé.

Après confirmation de cet état et avec les actionneurs en configuration sûre :
```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STATUS'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'VISION', action: 'START'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'VISION', action: 'RESTART'}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'NAVIGATION', action: 'RESTART'}"
```
Attendu : True/0, False/4, False/0, False/0, refus explicites et listes vides. Relire diagnostics : demeurent IDLE OK, aucun profil suivi ni en erreur (le refus START ne crée pas de défaut suivi). Si une activation inattendue réussit, arrêter l'essai. Ctrl+C au terminal 1 ; contrôler les trois recherches de résidus habituelles. Fournir le log et les sorties.

- [x] Compilation ciblée classique réussie selon confirmation opérateur (sortie colcon non transmise).
- [x] 41 tests ciblés réussis sur Qbo selon confirmation opérateur (log unittest non transmis, durée Jetson non mesurée ici).
- [x] Diagnostics à vide comportant les nouvelles clés et état IDLE observés ; autres résultats conformes selon l'opérateur.
- [x] Aucun profil matériel/SBE lancé pendant le protocole à vide rapporté ; arrêt sans résidu conforme selon l'opérateur (sorties finales non recopiées).
- [x] Validation de 3B.2 avant phase 3C.

### Résultats sur Qbo — 26 décembre 2026

Référence `725255f`. L'opérateur rapporte 41/41 tests réussis, puis une anomalie lors de l'interrogation du graphe : `ros2 topic echo /diagnostics` et `ros2 topic list` échouent côté client XML-RPC avec `RuntimeError: !rclpy.ok()`. Ce traceback ne prouve pas une défaillance de la publication du manager ; le daemon ROS 2 CLI est en cause dans l'accès au graphe (origine précise de son contexte invalide non déterminée).

Contournement : depuis le même environnement sourcé, `ros2 node list --no-daemon`, `ros2 topic list --no-daemon`, `timeout 9s ros2 topic echo --no-daemon /diagnostics diagnostic_msgs/msg/DiagnosticArray`. Redémarrage du daemon CLI avec `ros2 daemon stop` puis `ros2 daemon start` ; l'opérateur confirme le rétablissement des diagnostics et des résultats conformes, sans modification de code.

Preuve fournie : seul node applicatif `/qbo_bringup_manager` ; topics `/diagnostics`, `/parameter_events`, `/rosout`. Diagnostic à 1798271444.831754752 : niveau OK (0), IDLE, active_profiles_count=0, active_profiles=none, tracked_profiles=none, error_profiles=none, cinq profils disponibles, NAVIGATION désactivé. Les nouvelles clés sont effectivement publiées. Pour les futurs audits, privilégier les interrogations directes `--no-daemon` lorsque supportées, et ne réinitialiser que le daemon CLI si besoin.

**Décision : phase 3B.2 validée dans son périmètre technique à vide**, sur confirmation opérateur et diagnostic fourni. Le fichier unittest, la durée mesurée sur Jetson, les réponses finales aux services et les contrôles de résidus ne sont pas joints à ce message ; ne pas inventer ces mesures. Aucun essai de profil réel ou de SBE actif ; les protections et l'état RUNNING doivent encore être confrontés au lancement effectif et à la disponibilité des composants en phase 3C.


## 6.6 Phase 3C — Qualification des launches et disponibilité réelle

### Organisation proposée

- 3C.1 : mesurer la relation leader ROS 2 Launch / processus enfants sur le Jetson avec un launch temporaire inoffensif, puis relever la configuration matérielle installée en lecture seule. Pas de modification fonctionnelle du manager.
- 3C.1 bis : optimisation du mode de lancement et répétition des trois scénarios sans matériel.
- 3C.2 : qualification de MINIMAL, démarrage nominal et arrêt ; protocole physique et conditions de sécurité à valider avec l'opérateur avant tout START.
- 3C.3 : qualification individuelle puis coexistence des profils VISION et audio, sans follower ni navigation ni SBE ; critères de disponibilité à définir à partir des diagnostics et interfaces des packages existants.
- 3C.4 : exploitation des mesures pour décider des corrections nécessaires (défaillances de launch/node enfant, nettoyage des descendants, ressources et disponibilité ; aucun ajout systématique de Lifecycle ni duplication des diagnostics). Les essais de périphérique indisponible, de débranchement et de démarrage à froid devront faire l'objet d'un protocole dédié et peuvent être repris lors de la qualification finale.

RUNNING (survie du launch), présence du node dans le graphe ROS, fonctionnement effectif du contrôleur et disponibilité comportementale du SBE restent quatre notions distinctes. Les seuils de démarrage ne sont pas fixés arbitrairement avant mesure.

### Point de sécurité observé dans le dépôt (26 décembre 2026)

Le profil MINIMAL inclut `qbo_driver/launch/orin_diagnostics.launch.py` (OrinA608Diag_node) et `qbo_arduqbo/launch/base_hardware.launch.py` (qbo_arduqbo, qbo_dynamixel). Dans la configuration source `qbo_arduqbo/config/qboards_config.yaml`, les deux QBoards, base, batterie, IMU, LCD, Nose et Mouth sont activés ; audio et sensors désactivés. Ports /dev/ttyQboard1 500000 baud et /dev/ttyQboard2 115200 baud. Le contrôleur Dynamixel utilise /dev/ttyDmx, IDs 1 et 8, auto_torque_off après 20 s.

**Important :** dans `qbo_arduqbo/src/controllers/dynamixel_controller.cpp`, DynamixelServo::initialize() effectue un centrage à 0 rad si le couple était déjà activé (appel setAngle à la ligne 248 du code consulté). Le démarrage de MINIMAL ne peut donc pas être considéré comme un essai sans possibilité de mouvement. Ne pas lancer MINIMAL avant validation des dispositions physiques (roues dégagées sur support stable, tête dégagée et correctement soutenue si nécessaire, opérateur à proximité et arrêt d'alimentation actionneurs accessible, aucun autre producteur de commandes). Il faut vérifier les valeurs réellement installées, qui peuvent différer des sources. Aucun ordre de mouvement, activation de couple, reconfiguration ou débranchement n'est demandé en 3C.1.

VISION utilise le launch nominal sans follower ; NAVIGATION reste indisponible. ReSpeaker n'est pas encore intégré à MINIMAL (phase 5). Listen et AIML gardent leurs environnements virtuels existants.

### Phase 3C.1 — Mesure des vrais processus ROS 2 Launch sans matériel

Nouveau script source `scripts/audit_phase3c1.py`, lancé explicitement (non installé comme exécutable ROS, aucun changement de setup.py). Il importe ProfileProcess installé et génère exclusivement un fichier launch temporaire et deux enfants Python qui écrivent leur PID/PGID/SID et attendent un marqueur de sortie. Aucun package Qbo réel, aucune commande ROS de mouvement, aucun device ouvert et aucun SBE. Les fixtures ont une durée de vie bornée (90 s), et un mécanisme indépendant de terminaison coopérative et de récolte des descendants adoptés par le processus de test (subreaper Linux). Les PID sont identifiés par heure de début Linux pour les observations. Le seul arrêt forcé du leader touche le Popen créé par la fixture, jamais un processus utilisateur existant.

Trois cas, avec mesures JSON dans le journal :

| Cas | Observation |
|---|---|
| nominal | Temps jusqu'aux deux marqueurs, PID/PGID/SID des enfants, arrêt standard ProfileProcess et résidus à son retour puis après 2 s |
| child_exit | Sortie volontaire du premier enfant de test (code 7), mesure de l'état launch et du frère encore vivant éventuel, puis arrêt |
| leader_exit | SIGKILL du seul launch de test, détection ERROR, mesure des enfants vivants, tentative STOP par ProfileProcess et éventuels résidus |

Pour le deuxième cas, l'état RUNNING ou ERROR du launch est une mesure, pas un résultat prédéterminé. Un launch vivant avec un enfant arrêté confirmerait la limite de supervision identifiée. Pour chaque cas, les résidus sont mesurés **avant** le filet de nettoyage de la fixture ; le script rapporte ensuite fixture_cleanup, sans masquer le défaut de ProfileProcess. Code 0 = tous les STOP ont réussi et aucun enfant ne subsiste après la fenêtre d'observation de 2 s ; code 2 = au moins un arrêt n'a pas satisfait ce critère (nettoyage indépendant de la fixture effectué) ; code 1 = mesure incomplète/erreur, analyser avant poursuite. Même le code 0 ne qualifie pas les contrôleurs physiques. Les répertoires temporaires ne sont pas supprimés, pour inspection et pour maintenir les marqueurs en cas de sortie anormale.

Contrôles hors Qbo : syntaxe Python validée ; vérification du harnais avec un faux exécutable ros2 lançant de vrais processus Python (même groupe : code 0 ; groupes/sessions séparés et leader perdu : résidus détectés, code 2, nettoyage indépendant réussi). Ces contrôles valident le harnais, **pas** le véritable ROS 2 Launch Humble : indisponible dans l'environnement hors robot. Aucune conclusion sur les groupes de processus ROS 2 de Qbo avant mesure.

### Protocole 3C.1 sur Qbo

Conditions : manager arrêté par Ctrl+C, SBE et systemd désactivés, aucun profil ni contrôleur actif. Qbo au repos. Vérifier le graphe directement en cas d'incident daemon. Ne lancer ni MINIMAL ni un autre profil réel.

```bash
cd ~/qbo_ws/src
git branch --show-current
git pull --ff-only
git log -1 --oneline
source ~/qbo_ws/install/setup.bash
ros2 node list --no-daemon
```

Aucun code installé n'est modifié depuis 725255f ; si la phase 3B.2 a été compilée, pas de reconstruction nécessaire. Attendu : aucun node actif. Puis :

```bash
python3 ~/qbo_ws/src/qbo_bringup/scripts/audit_phase3c1.py 2>&1 | tee ~/qbo_phase3c1_launch.log
echo "Code audit : ${PIPESTATUS[0]}"
```

Transmettre le log complet, y compris les événements ready, child_exit, leader_exit, profile_stop, fixture_cleanup et summary. Attendu : tous les cas exécutés et les fixtures nettoyées ; le code 2 est une donnée de correction si des résidus sont mesurés, pas une raison de refaire le test en masquant les résidus. Si fixture_cleanup=false ou code 1, ne pas démarrer de profils réels, analyser le journal.

Contrôle final en lecture seule (aucun lancement matériel) :

```bash
echo "=== Nodes ROS 2 actifs ==="
ros2 node list --no-daemon
echo "=== Processus de test residuels ==="
pgrep -af 'qbo-phase3c1-.*(fixture.launch.py|fixture_child.py)' || true
echo "=== Ports materiels ==="
ls -l /dev/ttyQboard1 /dev/ttyQboard2 /dev/ttyDmx
ARDU_SHARE="$(ros2 pkg prefix qbo_arduqbo)/share/qbo_arduqbo"
echo "=== Configuration QBoards installee ==="
grep -E 'enable_|port[12]:|baud[12]:|timeout[12]:' "$ARDU_SHARE/config/qboards_config.yaml"
echo "=== Configuration Dynamixel installee ==="
grep -E 'usb_port|baud_rate|auto_torque_off|motor_[12]\.id:' "$ARDU_SHARE/config/dynamixel_config.yaml"
```

Ne pas ouvrir ni débrancher les ports. Les deux premières sections doivent être vides. Les informations de périphériques et de configuration sont des prérequis, pas une preuve du fonctionnement. Avant 3C.2, définir et valider les conditions physiques de sécurité et décider si MINIMAL nominal est acceptable ou si un mode de qualification sans activation motrice doit d'abord être étudié.

- [x] Mesure réelle ROS 2 Launch sur Jetson, trois scénarios et nettoyage des fixtures.
- [x] Identification du comportement launch vivant/enfant sorti et des groupes/sessions réels.
- [x] Configuration installée et ports relevés sans activation.
- [x] Analyse des éventuels résidus avant toute qualification d'un profil réel.
- [ ] Protocole physique convenu avant 3C.2.

### Résultats mesurés sur Qbo — 26 décembre 2026

Référence `0790c9d`, fichier `qbo_phase3c1_launch.log` analysé directement (non ajouté au dépôt). Code audit 0, trois scénarios true, chaque fixture_cleanup=true, aucune trace de node ROS ni de processus de test lors des contrôles finaux. Python `/usr/bin/python3`.

| Cas | Leader PID = PGID = SID | Enfants PID (même PGID/SID) | Prêt (s) | Arrêt mesuré (s) | Enfants vivants au retour / après 2 s |
|---|---|---|---:|---:|---|
| nominal | 26729 | 26730, 26732 | 0,552 | 5,116 | 0 / 0 |
| child_exit | 26771 | 26778, 26780 | 0,553 | 5,164 | 0 / 0 |
| leader_exit | 26818 | 26819, 26821 | 0,553 | 0,062 | 0 / 0 |

- Cas nominal : SIGINT au launch, puis erreurs ROS Launch après 5 s et SIGTERM aux deux enfants ; tous deux terminés proprement, retour STOPPED, aucun résidu avant le filet de nettoyage.
- Cas child_exit : enfant a (26778) sorti volontairement avec code 7 ; parent toujours vivant et RUNNING=2, frère b encore vivant. Limite de supervision du seul leader confirmée avec un vrai launch Humble. Le STOP nettoie le frère restant après escalade à 5 s.
- Cas leader_exit : leader tué par le harnais (code -9), ERROR=4 correctement détecté, les deux enfants encore présents. STOP utilisant le PGID mémorisé et SIGTERM les élimine en 0,062 s, **avant** le filet de nettoyage.
- Dans ces trois scénarios ExecuteProcess, les six enfants appartiennent à leur groupe/session de lancement respectif. Ne pas généraliser à tous les nodes, descendants ou sessions des profils réels ; aucun contrôleur physique lancé.

### Analyse de la temporisation SIGINT et choix à valider

Constat : les deux arrêts avec leader vivant attendent systématiquement 5 s, puis le launch émet des erreurs d'escalade. Le code actuel de ProfileProcess envoie SIGINT au leader seulement. Les sources ROS 2 Humble (`ExecuteLocal.__on_shutdown` et `ros2launch/command/launch.py`) montrent que, pour un arrêt dû à SIGINT, launch en mode interactif suppose que le terminal a déjà signalé les enfants ; l'envoi explicite du SIGINT aux enfants est activé avec le mode non interactif. La CLI choisit par défaut ce mode via isatty(stdin). C'est une explication cohérente de la mesure ; il reste à vérifier l'effet sur le Jetson avec l'argument explicite.

Proposition 3C.1 bis (approuvée le 26 décembre 2026 ; voir mise en œuvre ci-dessous) : ajouter `--noninteractive` à la commande ros2 launch de ProfileProcess, conserver SIGINT au leader et les temporisations/escalades validées, plutôt que signaler indistinctement tout le groupe au premier niveau. Cette approche laisse ROS Launch orchestrer l'arrêt, y compris les enfants qu'il connaît. Références amont : https://github.com/ros2/launch/blob/humble/launch/launch/actions/execute_local.py et https://github.com/ros2/launch_ros/blob/humble/ros2launch/ros2launch/command/launch.py. Si approuvée, recompiler bringup, vérifier les tests précédents, rejouer les 3 scénarios. Comparer les temps d'arrêt et l'absence de résidus, rechercher la disparition de l'escalade nominale à 5 s pour les fixtures coopératives. Aucun ajustement aveugle des délais : l'arrêt des vrais contrôleurs reste à qualifier. Autre possibilité, envoyer SIGINT au groupe, mais moins souhaitable à ce stade car le launch ne serait plus le seul à distribuer le signal initial. Aucune modification fonctionnelle dans le commit de clôture.

La mort d'un node/enfant requis doit être distinguée de la sortie du leader. Options à étudier en 3C : observation du graphe/diagnostics existants ou arrêt du launch dès la perte d'un enfant obligatoire (événements launch ciblés, sans toucher aux contrôleurs sans accord). Ne pas assimiler n'importe quel enfant ou WARNING à une défaillance critique. Aucune décision ni implémentation de readiness prise avant qualification des profils réels.

### Inventaire matériel installé (lecture seule)

| Alias | Cible annoncée | Configuration |
|---|---|---|
| /dev/ttyQboard1 | ttyUSB0 | 500000 baud, timeout 10 s |
| /dev/ttyQboard2 | ttyUSB1 | 115200 baud, timeout 3 s |
| /dev/ttyDmx | ttyUSB2 | 1000000 baud |

QBoards 1 et 2 actifs. Base, batterie, IMU, LCD, Nose et Mouth activés ; audio et sensors désactivés. Dynamixel : IDs 1 et 8 ; auto_torque_off true, délai 20 s. Les réglages relevés correspondent aux éléments sources observés avant l'essai. Les alias UDEV sont présents ; ni l'ouverture effective des ports, ni les droits sur les cibles réelles, ni l'état de couple/capacité motrice n'ont été testés. Aucun mouvement ni périphérique activé.

**Décision : qualification 3C.1 validée dans le périmètre du harnais réel ROS 2 Launch, avec constat d'une optimisation d'arrêt et limite de détection des enfants.** À la clôture initiale de 3C.1, l'accord sur les conditions physiques et l'optimisation restait à recueillir. Voir la décision suivante.


### Phase 3C.1 bis — Lancement non interactif et frontière SBE (26 décembre 2026)

Décisions approuvées par l'opérateur :

- `ProfileProcess._command()` construit désormais `ros2 launch --noninteractive <launch_file>`, indépendamment du terminal d'origine. Le launch reçoit le SIGINT du manager et orchestre sa propagation aux enfants. Session isolée, signal initial, escalades de groupe SIGTERM/SIGKILL, délais, service ManageProfile et diagnostics du manager inchangés.
- La surveillance technique des processus et l'arrêt des profils dépendants en cas de perte d'un prérequis technique restent dans le bringup. La perte d'un enfant alors que le leader reste vivant n'est pas assimilée à la sortie du launch. Le SBE interprète les diagnostics (absence, ancienneté, état, contexte du profil attendu) et décide si une reprise explicite est pertinente ; pas de watchdog ROS dupliqué ni de redémarrage automatique ajouté au bringup.
- Le code actuel de `qbo_social/qbo_social/adapters/diagnostics_inspector.py` observe les hardware_id déjà vus et émet NODE_MISSING/NODE_RECOVERED avec un délai par défaut de 10 s. Il ne prouve pas qu'un node n'ayant jamais publié a démarré ; il faudra confronter les diagnostics attendus, la période de publication, la grâce de démarrage et les arrêts volontaires lors de l'intégration SBE. Plusieurs hardware_id peuvent appartenir à un même node et l'absence de diagnostic ne prouve pas sa mort. Le client bringup actuel du SBE expose START/STOP, pas de méthode RESTART dédiée : intégration future à qualifier, sans changement du SBE dans cet audit.
- Qbo est sur support, roues et tête dégagées, coupure d'alimentation rapidement accessible ; l'opérateur accepte le risque de recentrage au démarrage. Ces dispositions devront être revérifiées avant tout START réel de MINIMAL, y compris le soutien de la tête si nécessaire, la stabilité du support et l'absence d'autres producteurs de commandes. Aucun START matériel demandé en 3C.1 bis.

Un test unitaire verrouille la construction de la commande de production (aucun lancement ROS réel dans ce test). Le harnais 3C.1 existant reste inchangé pour comparer exactement les mêmes scénarios.

Contrôle hors Qbo : syntaxe Python validée ; 42/42 tests réussis en 5,090 s sous Linux, avec processus de test réels et substituts pour les types et imports ROS indisponibles. Ce résultat ne valide ni le vrai ROS 2 Launch Humble ni les contrôleurs matériels.

#### Protocole 3C.1 bis sur Qbo

Conditions : manager, SBE et profils arrêtés, systemd de démarrage robot désactivé. Aucun périphérique ouvert, débranché ou activé par ce protocole.

```bash
cd ~/qbo_ws/src
git branch --show-current
git pull --ff-only
git log -1 --oneline
cd ~/qbo_ws
colcon build --packages-select qbo_bringup
source install/setup.bash
ros2 node list --no-daemon
ros2 launch --help | grep -E 'noninteractive'
```

Attendu : branche feat/bringup-reliability, compilation réussie, graphe vide et option --noninteractive disponible. Ne pas poursuivre en cas d'échec.

```bash
cd ~/qbo_ws/src/qbo_bringup/test
python3 -m unittest -v test_profile_process test_manager_process_policy test_manager_lock test_dependency_supervision 2>&1 | tee ~/qbo_phase3c1bis_tests.log
echo "Code tests : ${PIPESTATUS[0]}"
```

Attendu : 42 tests OK, code 0. Ensuite :

```bash
python3 ~/qbo_ws/src/qbo_bringup/scripts/audit_phase3c1.py 2>&1 | tee ~/qbo_phase3c1bis_launch.log
echo "Code audit : ${PIPESTATUS[0]}"
echo "=== Nodes ROS 2 actifs ==="
ros2 node list --no-daemon
echo "=== Processus de test residuels ==="
pgrep -af 'qbo-phase3c1-.*(fixture.launch.py|fixture_child.py)' || true
```

Critères : code audit 0, trois scénarios réussis et aucun résidu avant le nettoyage indépendant et après 2 s. Les arrêts nominal et child_exit doivent être comparés aux 5,116 s et 5,164 s initiaux : rechercher la disparition de l'escalade à 5 s pour les enfants coopératifs. Le cas leader_exit doit conserver la détection ERROR et le nettoyage du groupe, sans exiger une durée identique à 0,062 s. L'état RUNNING éventuel après perte d'un enfant est une observation attendue de la supervision du leader, et non une disponibilité fonctionnelle. Transmettre les deux logs complets et les contrôles finaux ; résultat matériel en attente. En cas d'échec ne démarrer aucun profil réel.

#### Résultats mesurés sur Qbo — 26 décembre 2026

Référence `d805672`. Journaux opérateur `qbo_phase3c1bis_tests.log` et `qbo_phase3c1bis_launch.log` analysés (non ajoutés au dépôt).

- 42/42 tests unittest réussis en 5,471 s, dont test_ros_launch_command_is_noninteractive. Les messages ERROR de verrou occupé et de nettoyage incomplet injectés dans les tests sont attendus.
- L'option `-n, --noninteractive` est disponible sur Humble ; opérateur confirme la compilation et les contrôles finaux vides.
- Trois scénarios ROS 2 Launch réussis (summary : nominal=true, child_exit=true, leader_exit=true). Tous les profile_stop et fixture_cleanup sont vrais. Aucun enfant vivant au retour du STOP ni après 2 s. Les deux enfants de chaque scénario partagent le PGID/SID du leader. Aucun node ROS actif ni processus de fixture résiduel selon les contrôles de l'opérateur. Le code de sortie numérique du harnais n'est pas recopié dans les journaux fournis ; le summary et les résultats de chaque cas sont observés.

| Scénario | Temps prêt (s) | STOP 3C.1 (s) | STOP 3C.1 bis (s) | Gain absolu (s) | Enfants vivants au retour / après 2 s |
|---|---:|---:|---:|---:|---|
| nominal | 0,603 | 5,116 | 0,101 | 5,015 | 0 / 0 |
| child_exit | 0,552 | 5,164 | 0,101 | 5,063 | 0 / 0 |
| leader_exit | 0,553 | 0,062 | 0,053 | 0,009 | 0 / 0 |

En nominal, ROS Launch transmet explicitement SIGINT aux deux enfants et ils se terminent proprement sans SIGTERM à 5 s. Réduction de 98,0 % du temps d'arrêt nominal (environ 50,7 fois plus rapide sur cette fixture). En child_exit, sortie volontaire code 7 ; parent RUNNING=2 et frère vivant ; SIGINT relayé au frère, arrêt propre sans escalade. La limite de la supervision du seul leader reste donc confirmée. En leader_exit, sortie forcée code -9, ERROR=4 et deux enfants encore présents ; escalade du manager vers SIGTERM sur le groupe et nettoyage en 0,053 s. Pas de conclusion statistique sur la différence de 9 ms avec 3C.1, une mesure par cas.

**Décision : phase 3C.1 bis validée sur Qbo dans le périmètre du harnais ROS 2 Launch réel.** Aucun changement de délai ni de politique d'arrêt/reprise requis. La durée d'arrêt, la libération des ressources et le comportement de sûreté des contrôleurs physiques restent à qualifier. Les durées de ce harnais ne sont pas des objectifs de performance imposés aux contrôleurs matériels.

### Phase 3C.2 — MINIMAL nominal (premier cycle réalisé)

Objectif : mesurer un démarrage et un arrêt de MINIMAL via le manager, sans SBE, sans interface web, sans autre profil et sans ordre de mouvement. Ce premier essai nominal ne comporte ni débranchement ni injection de panne ni redémarrage automatique. Les trois exécutables inclus dans les deux launch files sont `qbo_arduqbo`, `qbo_dynamixel` et `OrinA608Diag` (node OrinA608Diag_node). ReSpeaker est prévu dans MINIMAL ultérieurement (phase 5), pas dans ce test. RUNNING=2 est une preuve de survie du launch et non de disponibilité effective.

Conditions à revérifier immédiatement avant START : support stable, roues dégagées, tête dégagée et soutenue si nécessaire (risque de chute lors de la désactivation du couple), opérateur à proximité, accès à la coupure de puissance, absence d'autres producteurs de commandes y compris SBE/interface web et démarrage systemd désactivé. L'opérateur a accepté le recentrage de tête éventuel au démarrage (condition du couple déjà actif dans initialize()). Aucun ordre de mouvement, activation de couple, modification de paramètre ni action LED de test. En cas de mouvement inattendu, bruit, blocage ou danger, interrompre l'essai et couper l'alimentation des actionneurs si nécessaire : ne pas attendre une réponse ROS. Un arrêt ROS ou l'absence de processus ne prouve pas une mise hors tension physique ; ne pas supposer que auto_torque_off garantit un arrêt d'urgence.

Premier protocole, sur un seul cycle :

1. Mettre à jour la documentation (`git pull --ff-only` sur feat/bringup-reliability ; aucune reconstruction nécessaire si d805672 déjà compilé). Vérifier que le graphe ROS est vide, qu'aucun contrôleur/manager n'est lancé et que les trois alias de ports existent et sont lisibles/inscriptibles pour l'utilisateur (tests de permission sans ouverture).
2. Terminal 1 : `ros2 launch qbo_bringup qbo_startup.launch.py 2>&1 | tee -i ~/qbo_phase3c2_manager.log`. Attendre le manager seul. Terminal 2 : sourcer install/setup.bash, vérifier node/service et STATUS MINIMAL=STOPPED.
3. Démarrer une capture passive bornée de /diagnostics (90 s, avant START) : `timeout 90s ros2 topic echo --no-daemon /diagnostics diagnostic_msgs/msg/DiagnosticArray > ~/qbo_phase3c2_diagnostics.log 2>&1 &`. Noter l'heure avec `date -Is`. Après confirmation physique, appeler explicitement `ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'START'}"`. Relever la réponse, les logs de launch, le délai de disponibilité des diagnostics. Si erreur ou danger, arrêter le test immédiatement.
4. Si démarrage nominal et robot immobile hormis recentrage accepté, observer environ 30 s après la réponse START ; relever grappes de diagnostics (manager, profil MINIMAL, Arduqbo et QBoards, batterie/IMU/base/LCD/tête selon configuration, Dynamixel deux axes et Orin). Vérifier le graphe (attendu : manager et trois nodes du profil), puis STATUS. Les diagnostics WARNING/ERROR/STALE doivent être expliqués avant validation ; un état normal "Torque disabled (idle)" n'est pas un défaut. Ne pas déduire qu'une absence de mouvement valide les actionneurs.
5. Appeler STOP explicitement, chronométrer la requête (temps CLI inclut la découverte DDS). Conserver le manager actif pour contrôler STATUS=STOPPED et IDLE, vérifier le retour du graphe au manager seul. Observer les logs de fin de processus et relever les éventuels descripteurs de ports ouverts par une inspection non invasive (fuser -v si disponible, sans -k). Ctrl+C au terminal 1 ; vérifier graphe vide et absence de processus (pgrep -af qbo_bringup_manager, qbo_arduqbo, qbo_dynamixel, OrinA608Diag). La capture bornée s'arrête seule (timeout 124 normal). Ne jamais tuer un processus non identifié ni tenter de relancer avant analyse.
6. Transmettre journal manager, diagnostics complets, réponses START/STATUS/STOP, contrôles finaux et observations physiques. Déterminer après analyse les critères de disponibilité, les délais de démarrage/arrêt réels et le protocole de répétition nominale ou de correction. La qualification de la reconnexion, des profils dépendants, du démarrage à froid et des autres composants est hors de ce premier cycle.

#### Résultats du premier cycle sur Qbo — 26 décembre 2026

Référence fonctionnelle `d805672`, documentation `083a008`. Journaux opérateur `manager.log`, `commands.log`, `diagnostics(1).log` analysés (non ajoutés au dépôt). L'opérateur confirme les conditions physiques avant le START et Qbo à l'arrêt après le cycle. Aucun ordre de mouvement dans le protocole ; pas de compte rendu détaillé de mouvement/recentrage, ni de qualification mécanique.

Le manager reçoit START à 10:04:20,967 (heure locale +01:00, epoch 1798275860,966934259). Réponse START success=true, RUNNING=2, avec message explicite « hardware readiness not checked ». Le chronométrage CLI comprend la découverte DDS et la réponse du service. Les temps ci-dessous sont relatifs à la réception de START dans le manager (et les durées STOP aux logs de début/fin de STOP).

| Événement | Temps depuis START (s) |
|---|---:|
| Manager annonce launch RUNNING (PID 49392) | 0,505 |
| DynamixelController ready (IDs 1 et 8 détectés) | 0,683 |
| OrinA608Diag_node start (log) | 1,013 |
| Premier diagnostic opérationnel Dynamixel (2 axes) | 1,664 |
| Premiers diagnostics opérationnels Orin (6 tâches) | 1,989 |
| Communication QBoard1 active, ID 0 V5 | 12,043 |
| Communication QBoard2 active, ID 1 V3 | 12,173 |
| Arduqbo operational (premier diagnostic) | 12,222 |
| Première publication des 6 contrôleurs Arduqbo (dernière : Mouth) | 13,212 |

Temps START CLI 1,678 s, depuis son lancement. Le profil RUNNING est donc une indication de survie du leader, pas un état fonctionnel. La première publication de l'ensemble des diagnostics opérationnels est observée 12,707 s après l'annonce RUNNING.

Explication du délai matériel : dans `qbo_arduqbo/src/drivers/qboduino_driver.cpp` (constructeur QboDuinoDriver, lignes 32–76), les ports sont ouverts et sondés successivement, avec `usleep(5500000)` pour le boot Arduino après chaque tentative d'ouverture. `qbo_arduqbo/src/cereal_port/CerealPort.cpp` (CerealPort::open, ligne 70) ajoute 200 ms de stabilisation par port. Soit 11,4 s d'attentes fixes avec deux ports, cohérentes avec 11,419 s mesurées entre log BAUD/TIMEOUT et communication base active. Aucun changement de délai ni de contrôleur pour l'audit bringup.

Diagnostic capture : 900 DiagnosticArray, 1557 status, tous niveau OK=0, dont 8 annonces « Node starting up » (hardware_id vide, à exclure de la disponibilité). 17 couples significatifs (hardware_id, name) avec 10 hardware_id non vides. Les compteurs et premiers horodatages sont mesurés dans les en-têtes ROS du journal, pas à l'instant de réception par un observateur indépendant.

| hardware_id | name(s) | Première publication opérationnelle depuis START (s) | Observations |
|---|---|---:|---|
| qbo_bringup_manager | qbo_bringup/manager | Avant START | 59 messages, 8 IDLE puis 51 running, aucune erreur |
| minimal | qbo_bringup/profile/MINIMAL | 0,518 | 51 messages RUNNING |
| qbo_dynamixel | qbo_dynamixel: head_pan_joint ; qbo_dynamixel: head_tilt_joint | 1,664 | 101 par axe, Torque disabled (idle), Moving=False, IDs 1/8, 33/32 °C, alimentation mesurée 9,1 V pour les deux axes |
| orin-nx-16g | OrinA608Diag_node: A608 Power, Temp, Fan/RAM/CPU, Network, Storage, System | 1,989 | 101 par tâche, jtop frais, CPU 3,8–18,4 %, RAM 13,1–13,5 %, GPU 0 %, VDD_IN 6,7–8,8 W, CPU 51,1–52,7 °C, TJ 54,3–54,8 °C |
| System | qbo_arduqbo: Arduqbo Status | 12,222 | 91 messages, deux cartes reconnues, firmware tête V3, feedback frais (38–43 ms), watchdog/rejets=0 |
| Qboard_3 | battery_ctrl: Battery Status | 13,061 | 90 messages, 12,90 V, Battery OK, alimentation batterie |
| Qboard_1 | base_ctrl: Base Status | 13,065 | 90 messages, deux moteurs OK, aucune commande en échec ni arrêt en attente |
| Qboard_4 | imu_ctrl: IMU Status | 13,097 | 90 messages, gyro/accéléromètre présents, IMU calibrée |
| LCD | lcd_ctrl: LCD Status | 13,133 | 90 messages, LCD présent |
| Qboard_5 | nose_ctrl: Nose Status ; mouth_ctrl: Mouth Status | 13,193 / 13,212 | 90 par tâche, feedback firmware, nez Off et bouche IDLE, aucun échec de commande |

Plus grand intervalle observé entre en-têtes consécutifs : environ 1,026 s pour les contrôleurs et 2,001 s pour le manager/profil. À conserver comme référence nominale, pas comme seuil imposé. L'absence de diagnostic peut être un défaut de publication, pas nécessairement la mort d'un node. Le même hardware_id peut couvrir plusieurs statuts (ex. Qboard_5 pour Nose/Mouth, qbo_dynamixel pour les deux axes et orin-nx-16g pour six tâches). Le futur contrôle de disponibilité côté SBE devra distinguer les couples (hardware_id, name) attendus selon le profil/configuration et ignorer les annonces d'initialisation sans ID ; cela évite qu'un émetteur masque l'absence d'une autre tâche. Le délai de 10 s de DiagnosticsInspector actuel ne peut pas être utilisé comme grâce de démarrage globale pour les QBoards. Aucune modification du SBE ni ajout de watchdog ROS au bringup.

Graphe ROS : `ros2 node list --no-daemon` a rendu une liste vide alors que STATUS MINIMAL=RUNNING et le journal montre des diagnostics continus. Une requête via le daemon immédiatement ensuite a listé 10 nodes : /qbo_bringup_manager, /OrinA608Diag_node, /qbo_dynamixel, /qbo_arduqbo et ses 6 nodes /qbo_arduqbo/{base_ctrl,battery_ctrl,imu_ctrl,lcd_ctrl,mouth_ctrl,nose_ctrl}. Trois exécutables de profil ne signifient donc pas seulement trois nodes ROS ; correction de l'attendu initial. Le code Humble de [DirectNode](https://github.com/ros2/ros2cli/blob/humble/ros2cli/ros2cli/node/direct.py) attend par défaut 0,5 s pour la découverte DDS sans daemon, ce qui explique plausiblement un inventaire incomplet ; la cause exacte sur Qbo reste à confirmer. Tester `ros2 node list --no-daemon --spin-time 5` et comparer au daemon, ainsi que l'option équivalente de service list. Ne pas considérer une liste vide isolée comme preuve d'arrêt.

Arrêt : requête STOP reçue à 10:06:16,396, STOP commencé à 10:06:16,397, « Profile MINIMAL stopped successfully » à 10:06:17,453. Durée interne 1,055 s ; CLI 4,375 s (comprend découverte DDS, indiquer séparément). Les trois exécutables reçoivent SIGINT et se terminent proprement sans SIGTERM/SIGKILL ni escalade à 5 s. STATUS STOPPED=0, graphe revient au manager seul, fuser -v sans détenteur affiché pour les trois ports (limite : visibilité des permissions). Ctrl+C au manager, sortie propre. Inventaire final sans node, processus ni service résiduel ; confirmer en répétabilité avec délai de découverte augmenté. Aucun constat mécanique détaillé fourni et aucune preuve d'absence de tension sur actionneurs.

Limite du protocole : capture passive de 120 s achevée normalement par timeout 124 avant STOP, dernier diagnostic à START+102,212 s, STOP reçu à START+115,429 s. Aucun diagnostic IDLE post-STOP dans ce fichier ; STATUS et logs STOP sont cependant conformes. Porter la capture à 300 s par cycle (ou l'arrêter manuellement après le diagnostic IDLE et le STOP du manager). Ne pas prolonger l'activation matérielle pour remplir le journal.

**Décision : premier cycle nominal de démarrage et d'arrêt du profil MINIMAL réussi ; disponibilité diagnostique nominale et arrêt propre confirmés sur Qbo. Phase 3C.2 encore ouverte pour confirmer la répétabilité, l'observation du graphe direct et la transition diagnostique IDLE après STOP.** Les tests de mouvement, du démarrage à froid, de périphérique indisponible et de panne réelle ne sont pas inclus. Aucun changement fonctionnel.

#### Répétabilité nominale (3C.2.3) — protocole et résultats

Deux cycles START / observation / STOP supplémentaires, manuels, avec le même manager, sans autres profils, SBE ou interface web. Reconfirmer à chaque START les conditions physiques et l'accord de recentrage énoncés ci-dessus. Ne jamais enchaîner automatiquement. Après un premier STOP réussi, vérifier absence de contrôleurs, STATUS STOPPED et diagnostic IDLE avant le START suivant. Relancer les captures passives bornées (300 s) avant chaque START, conserver des noms de logs distincts et attendre les diagnostics opérationnels réels avant l'observation de 30 s. Comparer les 10 nodes attendus via `ros2 node list --no-daemon --spin-time 5` et `ros2 node list`, avant/durant/après ; vérifier aussi la présence/absence du service avec un délai direct augmenté, si nécessaire. Si divergence persistante, relever RMW_IMPLEMENTATION, ROS_DOMAIN_ID et ROS_DISCOVERY_SERVER, sans modification de l'environnement ou des contrôleurs avant analyse. Relever les temps séparés CLI/manager et la disponibilité des 17 statuts (16 après exclusion du manager seul ; 15 pour les contrôleurs seuls, profil MINIMAL séparé). Arrêter le test en cas de défaut ou mouvement inattendu ; ne pas relancer en masquant l'anomalie.

##### Résultats cycles 2 et 3 sur Qbo — 26 décembre 2026

Référence fonctionnelle inchangée `d805672`, documentation `7052501`. Journaux opérateur reçus : `manager(1).log` (manager des deux cycles), `commands_cycle2.log`, `commands_cycle3.log`, `diagnostics_cycle2.log`, `diagnostics_cycle3.log`. Les fichiers bruts ne sont pas ajoutés au dépôt. L'opérateur confirme les deux cycles terminés et Qbo à l'arrêt. Le fichier `verification_finale.log` a été reçu après correction du chemin de sortie de tee : variable LOGDIR non définie dans le terminal utilisé, et non défaillance du manager. Les trois sections (nodes ROS 2 résiduels, processus résiduels, service Bringup résiduel) sont vides ; aucune nouvelle activation du robot n'a été nécessaire. La sortie propre du manager (PID 58683) est ainsi complétée par le contrôle indépendant en lecture seule.

Le même manager PID 58683 effectue deux démarrages manuels du profil et les STOP associés, sans redémarrage du manager entre les deux. Launch PIDs 59478 puis 61875 ; les trois exécutables du profil portent des PID différents à chaque démarrage (59479/59481/59483 puis 61882/61884/61886). IDs des cartes 0 V5 et 1 V3 retrouvés, Dynamixel IDs 1/8 présents, STOP success=true et STATUS STOPPED=0 après chaque cycle. Les trois enfants reçoivent SIGINT et se terminent proprement lors de chaque STOP, sans SIGTERM/SIGKILL ni escalade à 5 s. Contrôle après chacun des deux STOP : manager seul dans le graphe (découverte directe 5 s), fuser -v sans détenteur affiché pour les trois ports (limite : visibilité des permissions). Le cycle 3 confirme donc la réouverture des ressources après le STOP du cycle 2. Ctrl+C au manager, Shutdown requested, All profiles stopped, process finished cleanly.

| Mesure (s) | Cycle 1 | Cycle 2 | Cycle 3 |
|---|---:|---:|---:|
| START CLI (inclut DDS) | 1,678 | 1,340 | 1,617 |
| Launch RUNNING depuis réception START | 0,505 | 0,502 | 0,504 |
| DynamixelController ready (log) | 0,683 | 0,610 | 0,616 |
| Communication QBoard1 active | 12,043 | 12,010 | 12,009 |
| Communication QBoard2 active | 12,173 | 12,092 | 12,091 |
| Premier diagnostic opérationnel Dynamixel | 1,664 | 1,616 | 1,621 |
| Premiers diagnostics Orin observés | 1,989 | 3,954 | 3,953 |
| Premier diagnostic Arduqbo opérationnel | 12,222 | 12,128 | 12,129 |
| Ensemble des diagnostics attendus observés depuis START | 13,212 | 13,122 | 13,122 |
| STOP interne manager (début STOP → confirmation) | 1,055 | 0,553 | 0,553 |
| STOP CLI (inclut DDS) | 4,375 | 2,417 | 2,890 |
| Premier diagnostic IDLE après confirmation STOP | Non capturé | 0,833 | 0,745 |

Référence nominale sur trois mesures : disponibilité complète moyenne 13,152 s, écart maximal 0,090 s ; STOP interne moyen 0,720 s. Les premiers logs de démarrage d'Orin restent autour de 1 s ; sa première publication diagnostique observée est plus tardive aux cycles 2 et 3 (environ 4 s au lieu de 2 s), sans perte du diagnostic ni effet sur la disponibilité complète. La cause exacte (démarrage publication ou découverte DDS de l'observateur) n'est pas établie. Ces durées sont des observations de ce matériel/ces conditions, pas des seuils contractuels ni une garantie de readiness.

| Capture | DiagnosticArray complets | Status | Niveau OK | Annonces de démarrage sans ID | Couples significatifs (hardware_id,name) | hardware_id non vides |
|---|---:|---:|---:|---:|---:|---:|
| Cycle 1 | 900 | 1557 | 1557 | 8 | 17 | 10 |
| Cycle 2 | 906 | 1548 | 1548 | 7 | 17 | 10 |
| Cycle 3 | 541 | 936 | 936 | 6 | 17 | 10 |
| Total (messages) | 2347 | 4041 | 4041 | 21 | mêmes 17 | mêmes 10 |

Les annonces sans ID ne constituent pas une preuve de disponibilité. Les 17 couples significatifs attendus de la référence du cycle 1 sont retrouvés aux trois cycles. Diagnostic IDLE après STOP (tous champs actifs/suivis/erreurs à none, compteur 0) : 19 messages au cycle 2, 14 au cycle 3, aucun diagnostic de contrôleur ou de profil MINIMAL estampillé après la confirmation du STOP dans chacun de ces deux journaux. Le premier IDLE arrive dans la période de publication nominale du manager (2 s). Les contrôleurs publient en régime établi environ toutes les secondes (intervalle maximum observé sur les trois cycles environ 1,026 s), absence de WARNING/ERROR/STALE au cours des captures.

Autres observations nominales sur ces trois cycles : batterie 12,88–12,90 V, Dynamixel 9,1 V (33 °C pan, 32 °C tilt, couple non activé et Moving=False à chaque échantillon), QBoard2 feedback frais (38–43 ms au cycle 1 puis 32–90 ms et 33–89 ms), watchdog/rejets/échecs de commande nez et bouche à 0, aucun défaut de commande base ; CPU 3,8–26,2 %, RAM 13,1–13,5 %, GPU 0 %, VDD_IN 6,7–8,8 W. Aucun essai de déplacement, de couple actif ou de panne sur contrôleurs réels ; les diagnostics moteur ne qualifient pas les actionneurs en mouvement et l'arrêt des processus ne met pas nécessairement les actionneurs hors tension.

Découverte DDS : après START les deux commandes ros2 node list (avec daemon et en direct avec --spin-time 5) donnent exactement les 10 nodes attendus aux deux cycles. Après STOP, inventaire direct = /qbo_bringup_manager uniquement. Le problème de découverte directe du premier cycle ne se reproduit pas en augmentant le délai ; aucune modification du bringup requise. Conserver --no-daemon --spin-time 5 pour les inventaires indépendants, ne pas déduire une absence définitive d'une liste instantanée.

**Décision : démarrage nominal et arrêt contrôlé de MINIMAL, répétabilité des deux cycles sous un même manager, réouverture des ressources, transitions RUNNING/STOPPED/IDLE et découverte directe validés sur le robot.** Le contrôle indépendant final après arrêt du manager (node/service/processus) confirme l'absence de résidus. **Phase 3C.2 nominale clôturée et validée matériellement sur Qbo**, sans changement de code. Aucun nouveau START nécessaire pour cette clôture. Les scénarios de démarrage à froid, panne, périphérique indisponible, les tests de mouvement et intégration SBE restent hors de ce périmètre.

### Phase 3C.3 — Qualification progressive des autres profils (nominal validé)

Après clôture 3C.2, commencer par **VISION seul en complément de MINIMAL** (3C.3.1), puis VOICE_OUTPUT (3C.3.2), VOICE_INPUT (3C.3.3), CONVERSATION_ENGINE (3C.3.4), puis coexistence (3C.3.5). Découpage proposé, accord de poursuivre reçu de l'opérateur le 26 décembre 2026 ; chaque sous-étape reste soumise à sa validation. Aucun changement aux packages de contrôle, audio, vision ni SBE pour cette préparation. NAVIGATION reste désactivé ; ReSpeaker intégration MINIMAL ultérieure (phase 5).

Constat du dépôt : `profile_vision.launch.py` inclut `qbo_face_vision.launch.py` avec enable_follower=false et debug_image=false. Celui-ci lance `usb_cam` via `camera_with_calibration.launch.py` (/dev/cam_usb, 640×480, 30 Hz, calibration prévue), tracker à 2 s et reconnaissance à 3 s ; le follower conditionnel n'est pas lancé. Préflight à refaire sur les fichiers installés et le port USB avant START. Aucun mouvement demandé. Attendre diagnostics opérationnels MINIMAL (base de comparaison 13,152 s) avant START VISION, vérifier trois nodes additionnels, images/observations et reconnaissance dans des conditions statiques, diagnostics continus, pas de follower et pas de duplication des nodes MINIMAL. Faire STOP VISION puis vérifier maintien du profil MINIMAL et libération de la caméra avant STOP MINIMAL. Les avertissements éventuels (calibration caméra notamment) seront analysés selon leur impact ; ni le niveau RUNNING du launch ni une seule mesure ne qualifient à eux seuls la chaîne. Le protocole exact sera présenté avant réalisation, sans recueil d'images ni d'embeddings dans les journaux fournis.

Autres fichiers audités : `voice_output.launch.py` lance qbo_tts_pico ; `voice_input.launch.py` lance qbo_listen via /home/qbo-v2/venvs/whisper/bin/python -m qbo_driver.listen_whisper ; `conversation_engine.launch.py` lance qbo_aiml via /home/qbo-v2/venvs/aiml/bin/python -m qbo_driver.aiml. Vérifications séparées de ressources/interfaces et tests de coexistence à définir au fil des étapes, aucun lancement audio demandé maintenant. Le test de panne réelle et les scénarios de démarrage à froid restent pour des protocoles dédiés.

#### Protocole 3C.3.1 — VISION avec MINIMAL, sans follower (réalisé)

Périmètre : un démarrage et un arrêt de VISION via ManageProfile, sur MINIMAL nominal déjà disponible. Pas de modification de qbo_vision, pas de test de mouvement ou d'enrôlement de visage, pas de SBE, pas d'interface web, pas de profil audio ni de NAVIGATION. Maintenir les dispositions physiques déjà validées pour MINIMAL : support stable, roues et tête dégagées/soutenue si nécessaire, coupure de puissance accessible, aucun producteur tiers de commandes. Accepter le seul risque de recentrage au START MINIMAL déjà convenu ; si mouvement inattendu/danger, interrompre immédiatement et couper la puissance des actionneurs si nécessaire.

Préparation en lecture seule : vérifier branche, install/setup.bash, présence des packages qbo_bringup, qbo_vision et usb_cam dans l'environnement ROS, présence et permissions /dev/cam_usb et alias série. Comparer les trois launch files installés (`profile_vision.launch.py`, `qbo_face_vision.launch.py`, `camera_with_calibration.launch.py`) aux sources, contrôler enable_follower=false, debug_image=false, la condition de lancement du follower et le fichier de calibration 640×480. En cas de divergence, absence d'un prérequis, autre node ou port caméra occupé, ne pas lancer ; examiner avant correction.

Terminal 1 : lancer le manager seul via qbo_startup.launch.py, sortie tee -i. Terminal 2 : capturer /diagnostics (timeout 600 s, stockage local, arrêter la capture après STOP et publication IDLE ; aucun enregistrement d'image ni de résultat d'identité brut). START MINIMAL manuellement, attendre environ 20 s et confirmer le graphe nominal à 10 nodes ainsi que les 17 statuts significatifs opérationnels, en tenant compte des diagnostics à 1–2 Hz. Si prérequis incomplet, STOP MINIMAL et analyse, pas de START VISION. Requêtes START/STOP/STATUS journalisées et chronométrées, temps CLI et logs internes séparés.

START VISION manuellement, attendre environ 15–20 s puis contrôler : graphe attendu = 10 nodes MINIMAL/manager + /usb_cam, /qbo_face_tracker, /qbo_face_recognition (13 nodes ; aucun /qbo_face_following), deux profils RUNNING et aucun lancement doublé. Consulter les topics /camera_left/image_raw, /camera_left/camera_info, /qbo_face_tracking/face_observation et /qbo_face_recognition/result (inventaire / info, pas d'images, pas de collecte de données biométriques). Diagnostics attendus : manager/profil VISION, qbo_vision:face_tracker (tracker_active=true, video_stream=OK, publish_debug_image=false, frames_received/accepted en augmentation et aucun timeout persistant), face_recognition:*Face Recognition Status (SFace model loaded=Yes, Input/Embedding audit only=No, Private storage ready=Yes, Images/Observations received en augmentation, Inference errors à vérifier, Enrollment active=No). Un éventuel état SEARCH/NO_FACE sans visage est nominal si flux opérationnel. L'opérateur peut observer statiquement son visage dans le champ (repère ~1 m à hauteur de caméra, hors portée des actionneurs) pendant 10–15 s, sans déplacement de Qbo ; relever l'état du tracker et Identity state par les diagnostics uniquement, aucune commande de suivi ni capture d'image ou d'embeddings. Si avertissement calibration ou erreur de flux/ressource, conserver les journaux pour analyse ; ne pas modifier la configuration au cours de l'essai. Ne pas imposer 30 Hz exactement au tracker/reconnaissance ; les compteurs diagnostiques suffisent à qualifier la continuité de la chaîne dans cette phase.

STOP VISION manuellement, vérifier STATUS VISION=STOPPED et MINIMAL=RUNNING, graphe 10 nodes, aucune tâche VISION ni caméra occupée affichée par fuser -v, manager et diagnostics MINIMAL restant présents. Observer encore environ 5 s. STOP MINIMAL, vérifier manager seul, diagnostic IDLE, pas de détenteur des trois ports série et caméra (fuser -v sans -k, limite permissions) ; Ctrl+C du manager, contrôle final combiné nodes/service/processus avec découverte directe de 5 s et noms vision inclus. Transmettre manager.log, diagnostics.log, commands.log, verification_finale.log et observations physiques. Analyser les délais et les diagnostics au démarrage, pendant coexistence, après arrêt VISION et après STOP MINIMAL avant suite. Aucune conclusion matérielle anticipée.

##### Résultats 3C.3.1 sur Qbo — 26 décembre 2026

Référence fonctionnelle inchangée `d805672`, documentation `44fc303`. Quatre journaux reçus et analysés : `manager(2).log`, `commands(1).log`, `diagnostics(2).log`, `verification_finale(1).log` ; fichiers bruts non ajoutés au dépôt. L'opérateur confirme Qbo à l'arrêt et avoir été derrière l'ordinateur pendant l'observation, donc aucun visage devant la caméra. Le test vérifie l'intégration et la continuité du flux sans visage, pas une nouvelle qualification de reconnaissance d'identité.

MINIMAL PID launch 69721 et trois enfants, démarrés avant VISION. L'inventaire avant START VISION retrouve dix nodes attendus. START VISION reçu à 10:53:32,115 (heure locale, epoch 1798278812,115010289), launch PID 70435, enfants USB cam 70450, tracker 70507, recognition 70546. START/STATUS des deux profils success=true, RUNNING=2. Graphe attendu de 13 nodes obtenu : dix de MINIMAL/manager et /usb_cam, /qbo_face_tracker, /qbo_face_recognition. Aucun follower ni duplication MINIMAL ; les cinq topics attendus (image_raw, camera_info, face_observation, result, enrollment_progress) sont visibles, aucun debug_image. Logs caméra : /dev/video6 (alias résolu), 640×480, 30 FPS configurés, chemin calibration installé. Aucun avertissement de calibration constaté ; le WARN framerate 30 et le message swscaler conversion non accélérée sont journaux techniques sans défaillance observée. Ne pas déduire une cadence réelle de 30 Hz de la seule configuration.

| Événement | Temps depuis réception START VISION (s) |
|---|---:|
| Launch RUNNING | 0,504 |
| Journal démarrage USB cam 640×480 | 1,804 |
| Face tracker ready | 3,563 |
| Base privée chargée (30 embeddings) | 4,005 |
| Exact frame recognition input ready | 4,015 |
| Premier diagnostic profil VISION RUNNING | 1,181 |
| Premier diagnostic face_tracker opérationnel | 4,535 |
| Premier diagnostic face_recognition opérationnel | 4,871 |

START CLI VISION 2,580 s (inclut DDS). Tous les diagnostics MINIMAL avaient été observés à START MINIMAL+13,121 s, cohérents avec les trois cycles 3C.2. VISION a été demandé 41,810 s après réception START MINIMAL. Les temps de disponibilité sont des observations de première publication, non un seuil contractuel.

Capture : 1535 DiagnosticArray, 2556 statuts, tous niveau OK=0, dont 9 annonces de démarrage sans ID à exclure de la disponibilité. 20 couples significatifs (hardware_id,name), 13 hardware_id non vides : 17 couples MINIMAL de référence et 3 nouveaux (vision:qbo_bringup/profile/VISION, qbo_vision:face_tracker, face_recognition:qbo_face_recognition: Face Recognition Status). Les 53 tableaux values du tracker contiennent un marqueur de troncature CLI « ... » après 128 entrées. Le parseur a ignoré ce marqueur sans perdre le niveau ou les champs observés ; certains champs finaux, dont publish_debug_image, ne figurent pas dans le journal tronqué. L'absence du topic debug_image et les arguments launch false sont constatés séparément. Pour les captures suivantes, utiliser `ros2 topic echo --no-daemon --full-length /diagnostics diagnostic_msgs/msg/DiagnosticArray` (option présente dans ros2topic Humble) afin de conserver tous les champs.

| Élément | Dernière mesure / état observé |
|---|---|
| Face tracker | 53/53 diagnostics Operating normally, tracker_active=true, video_stream=OK, état SEARCH sur tous les échantillons |
| Images tracker | 1458 reçues, 1455 acceptées, 3 rejetées (99,79 % acceptées), 0 stream_timeouts, 0 tracking_losses, 0 loss_calibration |
| Journal d'avertissement tracker | 1 WARN « Video unavailable: Stale, future or non-monotonic frame » à START VISION+29,042 s ; les 3 rejets apparaissent au diagnostic +29,536 s, dernier champ last_frame_error=None ; aucun niveau WARN/ERROR/STALE observé sur les diagnostics périodiques ; flux valide ensuite |
| Face recognition | 53/53 diagnostics opérationnels, modèle SFace chargé, stockage privé disponible, 2 personnes et 30 embeddings, audit input/embedding désactivé |
| Réception recognition | 1447 images, 1454 observations, 0 input timeout ; NO_FACE, 0 inférences tentées, 0 erreurs ; aucun enrôlement |
| Détection d'identité | Non exercée : l'opérateur confirme être resté derrière l'ordinateur. Pas de preuve de nouvelle performance en reconnaissance ; aucune régression de la disponibilité de la chaîne observée |

Le rejet ponctuel des images est cohérent avec le garde-fou de contrat d'entrée du tracker déjà qualifié. La catégorie exacte parmi stale/future/non-monotonic n'est pas isolée par le log, ne pas l'attribuer à un défaut du bringup. La chaîne est restée en état opérationnel aux mesures à 1 Hz et les compteurs ont progressé. Aucune modification du package Vision. Réévaluer seulement si des rejets, timeouts ou erreurs persistants se reproduisent lors de la coexistence.

Coexistence : MINIMAL ne redémarre pas (même PID launch et enfants du début à la fin) ; tous ses diagnostics restent OK, environ 1 Hz pour les contrôleurs, 2 s manager/profils. CPU / RAM / puissance VDD_IN du Jetson, plages d'échantillons par période :

| Mesure | MINIMAL avant VISION | MINIMAL + VISION | MINIMAL après VISION |
|---|---|---|---|
| CPU % | 3,6–18,1 | 7,8–53,1 | 5,3–20,3 |
| RAM % | 13,2–13,5 | 13,5–14,9 | 13,3–13,5 |
| VDD_IN W | 6,7–7,8 | 7,3–11,8 | 6,8–9,2 |
| Température CPU °C | 51,2–52,5 | 51,6–57,6 | 52,9–55,8 |

GPU déclaré 0 % sur toute la capture ; consommation et température retombent progressivement après STOP VISION. Ces plages sont des observations sur ce test, non des seuils ni une mesure de charge isolée de Vision. QBoards opérationnelles (feedback tête frais), batterie 12,70–12,90 V pendant coexistence, Dynamixel couple désactivé et Moving=False sur toutes les mesures. Le test ne valide aucune capacité de mouvement.

STOP VISION reçu à 10:54:28,987, confirmation STOP à 10:54:29,290 (0,303 s interne ; CLI 4,212 s incluant DDS). SIGINT relayé aux 3 enfants, tous terminés proprement ; aucun SIGTERM/SIGKILL ni escalade. STATUS VISION=STOPPED et MINIMAL=RUNNING ; graphe revient à 10 nodes, fuser -v /dev/cam_usb sans détenteur affiché (limite permissions). Diagnostic manager redevient MINIMAL seul 0,005 s après confirmation STOP (coïncidence de la période d'émission), aucun diagnostic de VISION estampillé après STOP confirmé. MINIMAL reste opérationnel environ 56,7 s supplémentaires (jusqu'à réception STOP MINIMAL). STOP MINIMAL interne 0,854 s, CLI 1,920 s, trois enfants SIGINT sortis proprement. Diagnostic IDLE (0 profils suivis/actifs/erreurs none) 0,468 s après confirmation STOP MINIMAL, manager seul et fuser sans détenteur affiché pour les quatre ports. Ctrl+C manager, sortie propre. `verification_finale(1).log` confirme les trois sections vides (nodes, processus, service).

**Décision : phase 3C.3.1 validée sur le robot pour l'intégration technique nominale de VISION avec MINIMAL, démarrage, flux sans visage, diagnostics, arrêt indépendant, maintien MINIMAL et nettoyage final.** Pas de nouvelle validation d'identité ni de mouvement, et pas de qualification de défaillance/reconnexion. Aucun changement de code indiqué. Passer à VOICE_OUTPUT, VISION restant arrêté.

#### Protocole 3C.3.2 — VOICE_OUTPUT seul en complément de MINIMAL (réalisé)

Les sources `qbo_bringup/launch/voice_output.launch.py`, `qbo_driver/config/qbo_tts_pico.yaml`, `qbo_driver/qbo_driver/tts_pico.py` et `qbo_msgs/srv/Text2Speach.srv` montrent un node qbo_tts_pico, service /qbo_driver/say_to_TTS (Text2Speach : string sentence, bool success), topic /tts_active (Bool), diagnostic PicoTTS:qbo_tts_pico: TTS Status. Config source : langue fr-FR, backend PulseAudio, sink alsa_output.platform-sound.analog-stereo, force_default_pulse_sink=true, volume demandé 80 %, block_on_call=true, mouth_animation_enabled=false. Vérifier les fichiers réellement installés, les exécutables pico2wave/sox/paplay/pactl et la disponibilité du sink avant START ; relever le sink par défaut et le niveau existants avant/après, car le lancement peut modifier le sink par défaut et le volume PulseAudio. Ne pas modifier le contrôleur ni les réglages pendant la mesure ; si un changement global est constaté, documenter et décider avec l'opérateur de sa restauration si nécessaire.

Conditions : support et sécurité MINIMAL reconfirmés, absence de SBE, Vision, Listen, AIML, ReSpeaker et autres producteurs de commandes ; bouche animée désactivée. START MINIMAL et disponibilité nominale, puis START VOICE_OUTPUT. Attendre diagnostics TTS et présence du service (11 nodes attendus au total). Capturer /diagnostics sans troncature et /tts_active avec QoS compatible, effectuer une seule demande vocale courte en français par service, volume acceptable confirmé par l'opérateur. Relever success=true, son audible selon opérateur, transition false/true/false, métriques Accepted/Completed/Failed/Rejected, Last result, temps de synthèse/lecture, état idle après réponse, bouche désactivée. STOP VOICE_OUTPUT sans interrompre MINIMAL, absence du node/service et processus de lecture résiduels, puis STOP MINIMAL, IDLE et contrôles finaux. Commandes exactes exécutées le 26 décembre 2026 ; relevés ci-dessous. Ne pas qualifier TTS interrompu en lecture ou coexistence audio tant que leurs protocoles ne sont pas convenus.

##### Résultats 3C.3.2 sur Qbo — 26 décembre 2026

Sources transmises : `commands(2).log`, `manager(3).log`, `diagnostics(3).log`, `tts_active.log`, `verification_finale(2).log` ; l'opérateur confirme avoir entendu la phrase et indique avoir arrêté Qbo. La configuration TTS installée correspond au launch (PulseAudio, sortie analogique, 80 %, blocage sur appel, animation désactivée), les quatre binaires pico2wave/sox/paplay/pactl sont présents. Sink analogique déjà par défaut, 80 % des deux canaux (-5,81 dB), non muet ; mêmes paramètres après STOP, aucun flux audio avant/après. La sortie USB ReSpeaker existe également mais n'est pas utilisée pour ce TTS.

Manager seul PID 86083, MINIMAL launch PID 86398, trois enfants 86405/86407/86409 ; dix nodes après START MINIMAL et diagnostics complets observés à 13,140 s après réception de START. QBoard1 détectée ID 0 V5, QBoard2 ID 1 **V3**. START VOICE_OUTPUT à 11:35:07,568, launch PID 86979, qbo_tts_pico PID 86994 ; retour START RUNNING en 0,503 s au sens launch, prêt selon log node à +1,082 s (dictionnaire de prononciation 32 entrées), premier diagnostic TTS OK à +2,079 s. Graphe 11 nodes, service /qbo_driver/say_to_TTS disponible. Paramètres runtime mouth_animation_enabled=false et block_on_call=true confirmés.

Une demande (phrase française de test) via service Text2Speach success=true, audible selon opérateur. Temps CLI 6,190 s (inclut DDS et client) ; synthèse/traitement 0,306 s, lecture 5,019 s, normalisation Normalized, pic -6,05 → -3,00 dBFS, gain 3,05 dB. /tts_active (reliable/transient local) : false → true → false, trois messages sans transition parasite observée. Le diagnostic PicoTTS indique Accepted=1, Completed=1, Failed=0, Rejected=0, Last result=OK, Active=False, Queue depth=0, Volume error=None après parole. Pas de test de coexistence avec Listen à ce stade.

Capture complète sans troncature : 1299 DiagnosticArray valides, 2214 statuts au niveau OK, 0 WARN/ERROR/STALE ; 71 statuts PicoTTS OK, 7 annonces initiales à hardware_id vide incluses dans le total. MINIMAL conservé avec le même PID et ses diagnostics réguliers ; 124 statuts Mouth Controller OK (Firmware sample, Mode IDLE, Active mask 0, Animation session 0, Animation armed=False, Animation lease=False, Host command failures=0, Watchdog expired=False). Diagnostics TTS : Mouth animation enabled=False, état Disabled après lecture, aucune trame attendue/envoyée/ACK, END Not needed ; l'absence d'animation constatée par l'opérateur est conforme à cette configuration et non un défaut matériel démontré. Dynamixel Moving=False et couple désactivé sur toutes les mesures.

Ressources Jetson, plages d'échantillons par période (MINIMAL avant réception START VOICE_OUTPUT / jusqu'à confirmation STOP VOICE_OUTPUT / MINIMAL après STOP) : CPU 3,9–14,5 / 5,3–23,1 / 5,2–19,9 %, RAM 13,1–13,3 / 13,4–13,9 / 13,4–13,6 %, VDD_IN 6,7–8,9 / 6,8–8,5 / 6,8–8,5 W, CPU 51,4–53,1 / 51,5–53,0 / 51,7–53,3 °C. GPU déclaré 0 % sur toute la capture. Plages observées, sans mesure de coût isolé du TTS.

STOP VOICE_OUTPUT reçu 11:36:20,465 ; arrêt interne 0,303 s (CLI 2,537 s), SIGINT relayé et sortie propre du node sans escalade. STATUS VOICE_OUTPUT=STOPPED, MINIMAL=RUNNING, graphe 10 nodes, aucun processus TTS ni flux audio résiduel affiché. Manager annonce MINIMAL seul à +0,889 s après STOP confirmé. MINIMAL continue sans interruption puis STOP reçu 11:36:50,531, arrêt interne 0,954 s (CLI 2,545 s), SIGINT aux 3 enfants, sorties propres. Manager seul, fuser sans détenteur affiché pour les 3 ports (limite permissions), IDLE confirmé à +0,172 s après STOP MINIMAL. Le fichier verification_finale(2).log a toutefois été collecté alors que le manager PID 86083 était encore présent avec ses services ; manager(3).log se termine à STOP MINIMAL sans trace d'arrêt du manager. Aucun autre node ni processus listé. Ne pas confondre ce point avec un résidu de VOICE_OUTPUT : arrêt technique du profil réussi. Refaire le contrôle après Ctrl+C du terminal manager, sans redémarrage matériel, et conserver les résultats (ros2 node list --no-daemon --spin-time 5 ; pgrep -af qbo_bringup_manager ; ros2 service list --no-daemon --spin-time 5 | grep /qbo_bringup). Les trois sorties attendues sont vides ; l'opérateur a été sollicité.

**Décision : fonctionnement nominal de VOICE_OUTPUT + MINIMAL (animation désactivée), parole, diagnostics, arrêt indépendant et libération audio validés sur Qbo.** La clôture globale du cycle reste conditionnée à la vérification finale du manager. L'animation lumineuse de la bouche, l'interruption pendant lecture, les pannes et la coexistence avec Listen ne sont pas qualifiées par cet essai.

##### Écart de configuration bouche QBoard2 V3 — phase 3C.3.2 bis (correction qualifiée)

Constat statique sur 2c348e9 : `qbo_driver/config/qbo_tts_pico.yaml` laisse mouth_animation_enabled=false par défaut par souci de compatibilité des anciennes cartes. `qbo_driver/config/qbo_tts_pico_head_v3.yaml` existe et est installé par setup.py ; il contient uniquement mouth_animation_enabled=true, à charger **après** la configuration commune, conformément à son commentaire. `voice_output.launch.py` charge seulement le YAML commun et pronunciation_file, sans overlay V3. Les sources du contrôleur de bouche exposent mouth_ctrl/animation_frame sur la tête numérique V3, le TTS utilise /qbo_arduqbo/mouth_ctrl/animation_frame. MINIMAL lance déjà le contrôleur bouche activé ; le feedback V3 et l'état IDLE observés confirment sa présence, mais n'établissent pas que le service d'animation est prêt (à vérifier). Le launch autonome qbo_driver/audio_stack.launch.py utilise lui aussi le YAML commun sans overlay ; qbo_audio.launch.py utilise encore qbo_talk et non PicoTTS. Ces deux fichiers hors périmètre ne sont pas modifiés.

Décision approuvée par l'opérateur le 26 décembre 2026 : pour **ce Qbo équipé d'une QBoard2 V3**, charger le YAML complémentaire dans la liste parameters de qbo_bringup/launch/voice_output.launch.py, après qbo_tts_pico.yaml et avant le dictionnaire pronunciation_file. Laisser le YAML de base, les modèles, les services, le contrôleur de bouche, le SBE et les autres launch inchangés. Cette décision rend ce profil spécifique à la tête V3 qualifiée ; si un support V2 est requis, définir un opt-in de configuration au niveau du bringup plutôt que modifier le défaut commun. Pas de détection automatique ni logique redondante ajoutée. Essai 3C.3.2 bis dédié : confirmer la présence du YAML installé, paramètre effectif true, service animation_frame disponible, état initial bouche IDLE et sécurité sur support, faire une courte phrase (animation lumineuse uniquement), vérifier trames attendues et ACK, éventuels rejets/erreurs, END et retour à IDLE (lease/armed false) ainsi que /tts_active, parole, diagnostics et arrêt complet ; appréciation visuelle de l'opérateur. Seul fichier fonctionnel modifié : qbo_bringup/launch/voice_output.launch.py.

##### Mise en œuvre 3C.3.2 bis — activation de l'animation lumineuse de la bouche

L'ordre de chargement des paramètres est désormais : qbo_tts_pico.yaml (commun), qbo_tts_pico_head_v3.yaml (override), dictionnaire pronunciation_file (inchangé). Pas de détection automatique ni de modification des drivers ; le YAML complémentaire active uniquement mouth_animation_enabled, sans changer l'offset de 200 ms, les constantes attack/release 80/180 ms, la normalisation, le backend ou le volume. Le profil cible la tête V3 de ce robot. Validation statique avant livraison : syntaxe Python (AST), préservation de l'AST fonctionnel hors unique ajout du YAML, parsing YAML du profil commun et de la surcharge, fusion vérifiée (seul false → true pour mouth_animation_enabled). Tests statiques OK, pas d'exécution ROS ni de validation matérielle à ce stade.

Protocole matériel (réalisé) : Qbo sur support, roues et tête dégagées, possibilité d'arrêt d'urgence, volume de 80 % acceptable ; aucun autre profil ni producteur de commandes. Confirmer l'arrêt précédent par inventaire nodes/processus/service sans daemon avant compilation. Récupérer la branche en fast-forward et compiler uniquement qbo_bringup avec colcon build --packages-select qbo_bringup (installation classique). Vérifier que le launch installé contient le YAML complémentaire et que les deux YAML qbo_driver sont installés ; vérifier que la surcharge contient mouth_animation_enabled: true. Démarrer qbo_startup.launch.py, enregistrer manager.log, commands.log, diagnostics.log (echo --no-daemon --full-length), tts_active.log (reliable/transient local) ; START MINIMAL et attendre diagnostics matériels nominaux, QBoard2 V3, contrôleur bouche opérationnel IDLE, service /qbo_arduqbo/mouth_ctrl/animation_frame de type qbo_msgs/srv/MouthAnimationFrame présent. START VOICE_OUTPUT, vérifier 11 nodes, service TTS, paramètre effectif mouth_animation_enabled=True et block_on_call=True. Attendre /tts_active=false, faire prononcer une seule phrase via Text2Speach (sentence), success=true et observation auditive/visuelle simultanée (animation lumineuse, pas de commande de mouvement). Ne pas appeler directement animation_frame et ne pas activer Listen, SBE, Vision, AIML. Relever les paramètres PulseAudio avant/après.

Critères : /tts_active false → true → false ; TTS Accepted=1, Completed=1, Failed=Rejected=0, Last result=OK, animation enabled=True, Mouth animation state Finished, error None, Mouth frames expected et acknowledged >0, Mouth END ACK. Relever les trames skipped et not sent or not acknowledged et analyser leur contexte, ne pas imposer arbitrairement zéro en fin de lecture (offset 200 ms, durée du flux sonore bornée). L'animation devrait être visible selon opérateur, et le feedback QBoard2 doit revenir à Mode IDLE, Animation lease=False, Animation armed=False, niveau/masque 0, sans rejet de session, sans échec hôte ni Watchdog expired. Le diagnostic matériel est échantillonné, pas une preuve de mesure de latence visuelle. Un success TTS seul ne valide pas l'animation, qui est volontairement indépendante de l'audio en cas de défaut. Après fin de phrase et capture d'un état repos, STOP VOICE_OUTPUT, vérifier MINIMAL RUNNING et absence de processus TTS/flux audio, STOP MINIMAL, IDLE et Ctrl+C manager, vérifier avec découverte directe de 5 s que nodes, processus et service résiduels sont absents ; capture verification_finale.log uniquement après arrêt du manager. Qualification finale de la sous-phase et passage à VOICE_INPUT après analyse réelle des cinq logs et retour opérateur.

##### Résultats matériels 3C.3.2 bis — 26 décembre 2026

Sources : commands(3).log, diagnostics(4).log, tts_active(1).log, manager(4).log et verification_finale(3).log. L'opérateur confirme que la bouche s'anime correctement et Qbo est arrêté. Manager PID 94108, MINIMAL launch PID 94349, enfants 94350/94352/94354 ; 10 nodes au départ de la qualification, disponibilité complète observée à 13,127 s, QBoard2 V3 confirmée et service /qbo_arduqbo/mouth_ctrl/animation_frame de type qbo_msgs/srv/MouthAnimationFrame présent. Sink analogique à 80 % avant START VOICE_OUTPUT. START VOICE_OUTPUT reçu 11:53:28,486, launch PID 95467 et node PID 95474 ; launch RUNNING à +0,502 s, TTS prêt à +1,037 s, premier diagnostic TTS à +4,036 s. Graphe attendu de 11 nodes, paramètres effectifs mouth_animation_enabled=True et block_on_call=True. Dictionnaire de prononciation 32 entrées.

Une requête avec la même phrase que 3C.3.2, success=True, durée CLI 8,727 s (attente service comprise). Diagnostics TTS : synthèse/traitement 0,260 s, lecture 4,782 s, analyse enveloppe bouche 41,53 ms, pic audio -6,05 → -3,00 dBFS, gain 3,05 dB, Accepted=Completed=1, Failed=Rejected=0, Queue depth=0, Last result=OK, Active=False. /tts_active false → true → false. Diagnostic Mouth animation enabled=True, state=Finished, error=None, frames expected=119, acknowledged=115 (96,64 %), skipped=0, not sent or not acknowledged=4 (3,36 %), END=ACK. En régime de lecture, progression 25 trames acquittées par seconde (19, 44, 69, 94, 115). Les quatre non transmises ou non acquittées sont compatibles avec la fin de lecture et le décalage 200 ms, sans preuve de la cause exacte. Aucun changement de réglage nécessaire.

Les 145 diagnostics bouche QBoard2 sont OK : IDLE → SPEAKING durant les mesures, session non nulle, lease/armed True, niveau et masque variables ; retour IDLE, session 0, lease/armed False, niveau/masque 0, erreurs hôte/rejets session 0 et watchdog False. La confirmation visuelle de l'opérateur complète les ACK ; pas de mesure précise de latence visuelle. 1505 DiagnosticArray correctement décodés, 2554 statuts OK (8 annonces initiales à hardware_id vide incluses), 75 statuts PicoTTS OK ; pas de statut WARN/ERROR/STALE. **Observation distincte :** une erreur journalisée par imu_ctrl à 11:53:10,092 (« Unable to get IMU data from the base controller board »), avant START VOICE_OUTPUT ; les 145 diagnostics IMU sont OK, y compris les échantillons encadrant l'erreur. Pas de preuve de défaillance persistante ou de lien avec TTS, surveiller au prochain cycle, sans modification du contrôleur ni masquer cette erreur.

STOP VOICE_OUTPUT interne 0,352 s (CLI 2,007 s), SIGINT seul, sortie propre. MINIMAL conservé RUNNING, même PID, retour à 10 nodes et aucun flux audio affiché. STOP MINIMAL interne 0,353 s (CLI 1,681 s), SIGINT seul, trois sorties propres. Manager IDLE, puis verification_finale(3).log : trois rubriques nodes/processus/service vides ; le log manager s'achève après STOP MINIMAL, donc pas de ligne horodatée d'arrêt final, mais contrôle indépendant vide et confirmation opérateur. La réserve du cycle précédent est levée pour ce nouveau cycle (ne pas rétroattribuer un arrêt horodaté au test antérieur). Pas de contrôle fuser ni de nouvelle mesure du volume après STOP dans ce cycle, contrairement au premier cycle nominal. **Décision : phase 3C.3.2 bis validée matériellement dans le périmètre nominal VOICE_OUTPUT + MINIMAL V3, parole, animation, arrêt indépendant et nettoyage final ; qualification d'interruption en lecture et coexistence audio encore à réaliser.** Aucun autre changement nécessaire sur la bouche. L'opérateur demande d'intégrer ReSpeaker dans MINIMAL avant VOICE_INPUT, choix déjà approuvé dans la feuille de route ; préparer une qualification isolée de cette intégration.

#### Phase 5A anticipée — intégration de qbo_respeaker V0.2.2 dans MINIMAL (qualification nominale réalisée)

Le choix MINIMAL avait été validé en début d'audit. Le 26 décembre, après validation de VOICE_OUTPUT V3, l'opérateur demande de démarrer aussi ce node dans MINIMAL : avancer ce volet de phase 5 avant qualification séparée de VOICE_INPUT, sans mélanger les deux nouveaux essais. Les mentions de phase 5 ultérieure dans les protocoles précédents décrivent l'état historique, où ReSpeaker n'était pas inclus.

Mise en œuvre : `profile_minimal.launch.py` inclut désormais, après les deux includes existants inchangés, le launch autonome `qbo_respeaker/launch/respeaker.launch.py`, qui démarre exactement un exécutable respeaker_node, nommé /qbo_respeaker, avec config/respeaker.yaml. Ajout de qbo_respeaker à exec_depend dans package.xml pour déclarer cette nouvelle dépendance logicielle. La dépendance implique que le package soit installé et disponible dans l'overlay ROS ; elle n'implique pas que le périphérique USB soit présent. Aucun changement de qbo_respeaker, de Listen, de Talk, du manager, du SBE ou du firmware. Pas de nouveau délai de lancement, pas de duplication de config ou de contrôleur, pas de respawn ajouté. Vérifications statiques : syntaxe AST Python, deux includes d'origine identiques, un seul include ReSpeaker, launch et chemin installé confirmés, un node attendu, YAML polling_rate_hz=10, manifest XML avec seule dépendance d'exécution ajoutée ; toutes OK. Pas de lancement ROS ni validation matérielle réalisé ici.

Responsabilité : MINIMAL contient dorénavant le matériel de base, les diagnostics Orin et le contrôle USB acoustique (DoA, VAD, mute physique, maintien de LED_EFFECT=0). Le contrôleur ReSpeaker V0.2.2 gère lui-même la découverte, stabilisation 2 s et reconnexion USB ; l'absence de périphérique se traduit par des observations invalides et diagnostic d'erreur, pas par un ordre de relance du profil (ces cas après intégration restent à qualifier). /qbo_respeaker/doa (qbo_msgs/msg/SoundDirection), /qbo_respeaker/vad et /qbo_respeaker/mute (Bool) restent accessibles en MINIMAL sans Whisper ; valid=false en silence ou mute est attendu, ne pas confondre avec défaillance. VOICE_INPUT conserve la responsabilité de la capture audio PulseAudio et de la transcription via Whisper, aucun nouveau couplage ni décision comportementale. Le TTS utilise la sortie analogique, non le contrôle USB ; SBE consommera les observations et diagnostics, sans modification à cette étape. L'arrêt MINIMAL doit arrêter les quatre enfants et libérer la session USB (node appelle session.close, sans reset USB, unmute ou écriture LED à l'arrêt). Aucune garantie de latence ou de récupération supplémentaire sans mesure sur Qbo.

Qualification nominale isolée : Qbo sur support, roues/tête dégagées, arrêt d'urgence possible, ReSpeaker connecté et micro non muet selon opérateur, aucun probe USB concurrent, aucun autre profil. Vérifier la version 0.2.2 de qbo_respeaker installée, launch/config présents, import PyUSB via Python du système, périphérique USB 2886:001a et source PulseAudio ; compiler seulement qbo_bringup (installation classique), vérifier le nouvel include installé. Démarrer manager seul ; START MINIMAL et attendre les diagnostics complets, 11 nodes (les dix historiques + /qbo_respeaker). Capturer /diagnostics sans troncature et /qbo_respeaker/doa pendant ~30–45 s, quelques secondes de silence et quelques phrases face au robot, sans mouvement. Attendu : firmware 2.0.10, state ready, connected=True, mute_known=True, muted=False, led_off_confirmed=True, led_effect=0, acquisitions et cadence proche 10 Hz ; les diagnostics transitoires settling WARN sont normaux ; vérifier les compteurs d'erreurs/reconnexions, pas d'erreur persistante ; VAD/valid évoluent avec la voix (pas de mesure de précision angulaire). LED éteintes en régime nominal, aucun flux de capture audio créé par ce node. Surveiller en parallèle IMU et autres diagnostics MINIMAL, relever temps de disponibilité et consommation. STOP MINIMAL, vérifier sortie propre de 4 enfants et absence de processus/nodes ReSpeaker, IDLE, pas de détenteur série affiché, puis Ctrl+C manager et contrôle final vide. Pas de débranchement ni changement de mute pendant cette qualification nominale ; défaut USB, reconnexion et cohabitation Whisper seront testés séparément. Après validation, VOICE_INPUT démarrera avec MINIMAL élargi (12 nodes attendus au total, 11 après son STOP), DoA/VAD/mute restent disponibles.

##### Résultats matériels 5A anticipée — 26 décembre 2026

Sources : commands(4).log, diagnostics(5).log, doa(1).log, manager(5).log et verification_finale(4).log ; l'opérateur confirme le fonctionnement nominal. Commit de l'intégration 8f3547e. Manager PID 99515, START MINIMAL reçu à 12:02:44,462, launch PID 99726 et quatre enfants Orin 99733, ArduQbo 99735, Dynamixel 99737, ReSpeaker 99739. RUNNING launch en 0,503 s. ReSpeaker V0.2.2 démarre à +1,201 s, USB firmware 2.0.10 connecté à +1,333 s ; LED_EFFECT 4 → 0 confirmé à +3,489 s ; état acoustique ready à +3,512 s (2,179 s après connexion), premier diagnostic OK à +4,215 s. Disponibilité de tous les contrôleurs observée à +13,142 s, comparable aux cycles historiques 13,122–13,212 s. 11 nodes et trois topics /qbo_respeaker/doa, /qbo_respeaker/mute, /qbo_respeaker/vad. Pactl list short source-outputs vide : aucun flux de capture audio créé.

921 DiagnosticArray valides, 1521 statuts : 1519 OK (dont 13 annonces initiales à hardware_id vide), 2 WARN settling ReSpeaker, 0 ERROR/STALE. 92 statuts ReSpeaker dont 90 OK ready et 2 WARN de stabilisation (led_off_confirmed=False tant que pas de confirmation). Dernier : firmware 2.0.10, connected=True, mute_known=True, muted=False, led_off_confirmed=True, led_effect=0, état ready, 1 tentative/connexion, reconnections=0, failures=0, logging_failures=0, led_corrections=1, doa_samples=899, vad_samples=213 ; aucun historique d'erreur USB ni de journalisation. Les 81 diagnostics IMU sont OK ; pas de nouvelle erreur IMU dans manager(5).log. Dynamixel immobile et couple désactivé sur toutes les mesures. Jetson : CPU 4,3–21,6 %, RAM 13,4–13,7 %, VDD_IN 6,7–9,2 W, température CPU 51,5–53,2 °C, GPU déclaré 0 % ; plages observées pendant MINIMAL, ne pas les attribuer au seul ReSpeaker.

Capture /qbo_respeaker/doa : 429 messages complets sur 42,7999 s entre premier et dernier horodatages, cadence 10,0000 Hz ; intervalles min 78,49 ms, P95 100,62 ms, max 121,37 ms calculés sur stamps ROS, aucun non monotone ni supérieur à 200 ms. 429/429 connected=True, mute_known=True, muted=False, frame respeaker_link ; 133/429 VAD et valid true (31,00 %), 296 false, tous les angles ROS valides finis et invalides NaN, aucune incohérence. Pas de positions ni durées de parole documentées, ne pas déduire une précision angulaire ou sensibilité VAD de cette capture.

STOP MINIMAL reçu à 12:04:18,082, confirmé à 12:04:19,189 (1,105 s à partir de log Stopping ; CLI 4,677 s). SIGINT relayé aux quatre enfants, tous terminés proprement, aucune escalade. Manager IDLE à +0,002 s après confirmation STOP (coïncidence période), graphe manager seul, aucune ligne processus ReSpeaker ni détenteur série affichée (limite permissions fuser). verification_finale(4).log : trois rubriques nodes/processus/services vides ; manager(5).log ne contient pas la trace finale horodatée de sortie du manager, mais contrôle indépendant vide. **Décision : MINIMAL élargi avec ReSpeaker V0.2.2 validé sur Qbo en nominal, acquisition DoA/VAD/mute et correction LED, fonctionnement autonome du contrôle USB sans Whisper, arrêt complet.** Défaut USB, mute volontaire, reconnexion et cohabitation Whisper au sein de ce profil restent à qualifier distinctement. Pas de modification fonctionnelle nécessaire. Passer à 3C.3.3.

#### Protocole 3C.3.3 — VOICE_INPUT seul en complément de MINIMAL (réalisé)

voice_input.launch.py lance /home/qbo-v2/venvs/whisper/bin/python -m qbo_driver.listen_whisper avec listen_whisper.yaml. Vérifier le venv, les imports ROS/Whisper/CUDA et le fichier de configuration réellement installé ; capture PulseAudio sélectionnée selon le motif reSpeaker_XVF3800, 16 kHz, deux canaux ouverts, canal ASR index 1 ; modèle small, cuda, int8_float16 demandé par le code. L'application publie /listen (qbo_msgs/msg/ListenResult : sentence/confidence) et diagnostic qbo_listen sur /diagnostics ; abonnée à /tts_active avec QoS reliable/transient local, mais pas de TTS lancé dans cette sous-phase. Relever source PulseAudio par défaut et flux avant/après, car Listen peut modifier la source par défaut. Attendre le modèle chargé et la route vérifiée vers le ReSpeaker (Audio stream Active, Route verified=True, Frame age s frais), pas seulement RUNNING launch. Capturer plusieurs phrases d'essai et les diagnostics (Accepted utterances, Rejected, Dropped frames, Inference failures, Last confidence, Last inference s, Last real-time factor, Model load s, Audio reconnects), confirmer l'absence d'autre commande/parole Qbo. STOP VOICE_INPUT indépendamment de MINIMAL, vérifier flux source et processus libérés, STOP MINIMAL, IDLE et arrêt manager vérifié. Aucun débranchement ni test de coexistence TTS/Listen avant protocole dédié ; pas de modification de Listen. Qualification 5A nominale terminée. Protocole 3C.3.3 : Qbo sur support, roues/tête libres, arrêt d'urgence possible, micro non muet ; aucun profil autre que MINIMAL au départ (11 nodes, ReSpeaker ready). Relever les sources et flux PulseAudio, vérifier venv et imports sans charger le modèle, CUDA visible, configuration réellement installée. Capturer /diagnostics (echo --no-daemon --full-length) et /qbo_respeaker/doa avant/pendant/après VOICE_INPUT pour établir la continuité ; START VOICE_INPUT, 12 nodes attendus, /listen disponible et diagnostic qbo_listen prêt ; vérifier route PulseAudio et absence d'erreur persistante. Énoncer trois phrases simples non impératives à distance constante, séparées par plusieurs secondes de silence, capturer /listen avec timeout et relever confidence et temps d'inférence, ne pas imposer une correspondance textuelle stricte sur ponctuation/casse. Éviter les paroles avant la capture ; pas de test d'ordre, TTS, SBE ou mouvement. STOP VOICE_INPUT, observer encore au moins 10 s les diagnostics et DoA du même ReSpeaker (sans relance), 11 nodes, /listen et flux source Listen absents, MINIMAL RUNNING ; relever CPU/RAM/GPU et source par défaut avant/après, ne pas modifier la configuration système. STOP MINIMAL, attendre IDLE, vérifier fuser puis Ctrl+C manager et contrôle final indépendant vide. Transmettre manager.log, commands.log, diagnostics.log, doa.log, listen.log et verification_finale.log ; qualification réelle après analyse, aucun changement de code demandé pour cet essai.

#### Résultats 3C.3.3 — qualification nominale VOICE_INPUT + MINIMAL (26 décembre 2026)

Référence de travail consultée avant ce bilan : eafee9c (branche feat/bringup-reliability ; le SHA exécuté n'est pas enregistré dans les logs fournis). Source des observations : commands(5).log, manager(6).log, diagnostics(6).log, doa(2).log, listen.log et verification_finale(5).log fournis par l'opérateur. Horaires locaux Europe/Paris ; durées internes calculées à partir des logs ROS, à distinguer du temps de commande CLI (découverte DDS et réponse incluses). 

- START MINIMAL reçu à 12:16:21,906 : launch RUNNING à +0,503 s, ReSpeaker prêt à +3,280 s ; ensemble des diagnostics matériels observé à +13,160 s. Graphe de 11 nodes, manager inclus. START VOICE_INPUT reçu à 12:16:59,724 : launch RUNNING à +0,504 s, chargement Whisper commencé à +1,439 s, modèle chargé à +3,722 s (2,283 s de chargement), capture active à +3,962 s, premier diagnostic Listen à +4,724 s. Graphe de 12 nodes.
- 1 851 DiagnosticArray complets, 3 013 statuts : 3 011 OK, 2 WARN (ReSpeaker settling au démarrage), aucun ERROR/STALE. 107/107 statuts qbo_listen OK. 159 statuts IMU OK, pas de récurrence observée de l'erreur IMU isolée de 3C.3.2 bis.
- Listen : small, CUDA, int8_float16 ; source PulseAudio alsa_input.usb-Seeed_Studio_reSpeaker_XVF3800_4-Mic_Array_114993700254500439-00.iec958-stereo, source ID 1, capture stream ID 1, route vérifiée et stream actif. 3 segments acceptés, 50 rejetés, 0 frame perdue, 0 échec d'inférence, 0 reconnexion audio, 0 hard cap ; 8 frames inhibées à l'initialisation. File vide et état IDLE en fin de fenêtre ; dernière confiance à zéro après un rejet, à ne pas confondre avec la dernière phrase acceptée.
- Transcriptions : « Bonjour, que veuillez-vous ? » (0,672656 ; inférence 0,578 s ; speech ratio 0,71 ; 2 780 ms), « le ciel est bleu aujourd'hui » (0,779515 ; 0,527 s ; 0,70 ; 3 060 ms), « Je vérifie le microphone du robot. » (0,801575 ; 0,549 s ; 0,71 ; 3 740 ms). Première transcription différente de la phrase prévue « Bonjour Qbo » ; deux autres conformes hors casse/ponctuation. Pas d'enregistrement de référence : impossible d'évaluer précisément les erreurs ASR ou la cause des 50 rejets. À surveiller lors d'un futur audit Listen, sans modification à cette étape. Avertissement de dépréciation pkg_resources (webrtcvad) non bloquant.
- ReSpeaker : 170 statuts, dont 168 OK et 2 WARN settling, une seule connexion, aucun échec USB ni reconnect ; 1 677 échantillons, 307 VAD au dernier diagnostic. LED déjà éteintes, zéro correction. Même processus (PID 105797) tout au long de la capture. 1 393 messages DoA complets sur 139,39996 s (9,98566 Hz) ; 250 valides/VAD, 1 143 invalides, angles valides finis et invalides NaN, connected/mute_known vrais et muted faux pour tous les messages. Pas d'horodatage non monotone. Avant Listen : 61 messages à 10,00 Hz, P95 des intervalles 119,74 ms, max 120,99 ms ; pendant Listen : 1 121 à 9,98215 Hz, P95 113,64 ms, max 315,83 ms, un intervalle >200 ms et aucun >500 ms ; après Listen : 211 à 10,00027 Hz, P95 109,67 ms, max 121,08 ms. Cause du pic non établie. Coexistence nominale DoA/VAD et capture Whisper validée ; aucun test de précision angulaire, de mute volontaire, de retrait USB ni de TTS simultané.
- Ressources CPU avant/pendant/après Listen : 4,4–16 / 7,1–31,1 / 6–24,3 % ; RAM : 13,3–13,7 / 14–23,2 / 17,2–17,4 % ; GPU : 0 / 0–99,9 / 0 % ; VDD_IN : 6,7–9,9 / 7,1–12,7 / 6,9–8,1 W ; température CPU : 51,4–54,2 / 52,2–55,4 / 53,5–54,6 °C. Fenêtres échantillonnées, valeurs globales du système et non imputables exclusivement à Listen. RAM supérieure à l'initial après STOP, pas de preuve de fuite (cache et autres allocations possibles) ; à vérifier sur la répétition des cycles. Listen a sélectionné le ReSpeaker comme source PulseAudio par défaut et ce choix persiste après STOP ; effet de bord système du code Listen existant, non assimilable à un stream résiduel, aucune restauration imposée.
- STOP VOICE_INPUT reçu à 12:18:51,243, confirmé à 12:18:51,997 (0,754 s internes ; CLI 4,427 s). Retour à 11 nodes, absence de stream et de processus Listen, MINIMAL toujours RUNNING ; DoA maintenu environ 21 s avant STOP MINIMAL. STOP MINIMAL reçu à 12:19:13,135, confirmé à 12:19:13,488 (0,353 s internes ; CLI 1,207 s), manager IDLE observé après 1,148 s. Aucune occupation résiduelle des ports série affichée. verification_finale(5).log confirme les rubriques nodes/processus/services vides ; manager(6).log s'arrête après STOP MINIMAL et ne contient pas la trace finale de sortie du manager. Pas de preuve directe de disparition du topic /listen après STOP, mais node, processus et flux de capture absents.

**Décision : phase 3C.3.3 validée en nominal sur Qbo**, incluant coexistence de ReSpeaker (MINIMAL) avec VOICE_INPUT, démarrage du modèle, route et réception de transcriptions, STOP indépendant, continuité du socle puis arrêt complet. Validation explicitement limitée à l'intégration technique, non à la précision ASR. Opérateur d'accord pour clôturer ; aucun changement de code ni de dépendance requis. Coexistence Talk/Listen et scenarios de défaillance/reconnexion au sein de MINIMAL à qualifier séparément.

#### Protocole 3C.3.4 — CONVERSATION_ENGINE seul en complément de MINIMAL (réalisé)

Le launch conversation_engine.launch.py démarre /home/qbo-v2/venvs/aiml/bin/python -m qbo_driver.aiml, node /qbo_aiml. Il ne charge pas explicitement qbo_aiml.yaml ; valeurs par défaut du code actuel : engine_mode=v2, v2_response_policy=cycle, enable_llm_rewrite=false, v2_source_root=~/qbo_ws/src, modèle intfloat/multilingual-e5-small local et vérifié par empreintes, exécution CPU. RuntimeV2 vérifie la banque de 688 passages et calcule les embeddings au démarrage, sans téléchargement ; un launch RUNNING ne prouve donc pas le moteur READY. Ne pas modifier le launch ni vectoriser l'index lors de cette qualification, sauf décision ultérieure justifiée par une divergence constatée.

Protocole : robot sur support, roues/tête libres et coupure disponible ; environnement ROS sourcé, venv AIML et snapshot local disponibles, autres nodes/profils arrêtés. Démarrer le manager seul et capturer /diagnostics (echo --no-daemon --full-length). START MINIMAL, attendre diagnostics matériels et ReSpeaker OK (11 nodes). START CONVERSATION_ENGINE, attendre /aiml/generate_text et diagnostic « qbo_aiml: AIML Status », Mode=v2, Ready=True, State=READY, Bank passages=688, Last startup error=None ; constater 12 nodes et paramètres effectifs. Limite d'attente 120 s pour disponibilité AIML, sinon relever les logs et arrêter proprement. Appeler /aiml/generate_text (qbo_msgs/srv/GenerateText, type=conversation, context_json vide) avec des questions présentes dans la banque (qui es-tu, tu viens d'où, quelle est ta maison) ; attendre success=True et réponses textuelles pertinentes non vides (variantes cycle possibles). Une paraphrase non présente dans les exemples, « Peux-tu me dire qui tu es ? », est un contrôle exploratoire de la route sémantique : relever with_inference/inferences, réponse et éventuelle abstention, sans assimiler une abstention à un échec technique. Relever les compteurs requests, unsuccessful, internal_errors, last_error, model_verify_load_s, bank_s, mean_s, max_s et les ressources si disponibles. Ne pas lancer SBE, Listen, Talk, VISION ou NAVIGATION ; aucune action physique ni commande de mouvement, aucun appel vectorize_index. STOP CONVERSATION_ENGINE, vérifier disparition de /qbo_aiml, /aiml/generate_text et processus AIML, maintien des 11 nodes et diagnostics MINIMAL, puis STOP MINIMAL, IDLE et Ctrl+C manager. Contrôle final indépendant sans processus, nodes ni services résiduels. Transmettre manager.log, commands.log, diagnostics.log, verification_finale.log ; qualification réelle après analyse. 

#### Résultats 3C.3.4 — qualification nominale CONVERSATION_ENGINE + MINIMAL (26 décembre 2026)

Sources : commands(6).log, manager(7).log, diagnostics(7).log et verification_finale(6).log transmis par l'opérateur. Référence Git consultée avant le bilan : eefbce8 ; le SHA exécuté n'est pas enregistré dans les logs fournis. Heures Europe/Paris. Mesures internes distinctes des temps de commande ROS CLI (découverte DDS, démarrage du CLI, transport et réponse).

- START MINIMAL reçu à 12:48:35,302 ; launch RUNNING à +0,504 s, acquisition ReSpeaker active à +3,594 s, dernier premier diagnostic des contrôleurs matériels à +12,235 s. 11 nodes.
- START CONVERSATION_ENGINE reçu à 12:49:05,866 ; RUNNING à +0,503 s ; initialisation AIML à +0,955 s ; AIML V2 ready à +16,706 s ; premier diagnostic à +16,789 s et service ready à +16,790 s. 12 nodes ; services /aiml/generate_text et /aiml/vectorize_index (ce dernier présent mais non appelé). Modèle local multilingue E5-small, révision 4a4cddf9cf6d77a61cc1c73f824ec2127773db85 ; banque 688 passages, empreinte SHA256 9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7, batch 32, pas de réécriture LLM ni index legacy actif, réponse cycle. Vérification/chargement du modèle 5,410 s, calcul banque 10,120 s. 77/77 diagnostics AIML OK, READY=True, Last startup error=None ; pas de changement du launch nécessaire.
- Quatre requêtes traitées avec success=True, zéro erreur interne, trois correspondances sans inférence et une recherche sémantique. « qui es-tu » : réponse d'identité conforme, 0,537 ms interne (CLI 3,574 s) ; « tu viens d'où » : origine conforme, 0,498 ms (CLI 2,843 s) ; « quelle est ta maison » : réponse conforme, 0,534 ms (CLI 3,074 s). « Peux-tu me dire qui tu es ? » : réponse d'abstention « Je ne sais pas répondre à cette question. », 105,197 ms interne (CLI 2,918 s). Route sémantique effectivement exercée, mais paraphrase non reconnue ; limitation à documenter pour un audit AIML, pas un défaut d'intégration Bringup. Moyenne interne 26,691 ms, max 105,197 ms, requests=4, unsuccessful=0, inferences=1, internal_errors=0, last_error=None.
- 1 654 DiagnosticArray complets, 2 709 statuts : 2 708 OK, 1 WARN ReSpeaker settling, zéro ERROR/STALE. Manager 91/91 OK, 47/47 CONVERSATION_ENGINE OK. IMU 145/145 OK. ReSpeaker 154 statuts (153 OK, 1 WARN initial), une seule connexion, zéro échec USB ou reconnexion ; dernier diagnostic 1 529 échantillons DoA, 307 VAD, LED éteintes confirmées, aucun mute. Mesure de continuité diagnostique et compteurs uniquement, pas de capture DoA brute dans ce cycle.
- Ressources globales avant/pendant/après AIML (29/94/32 échantillons non vides) : CPU 3,8–19,7 / 5,4–99,9 / 4,9–20,1 % ; RAM 16,8–17,2 / 17,1–23,8 / 16,9–17,2 % ; GPU 0 % sur les trois fenêtres ; VDD_IN 6,7–8,7 / 6,8–14,4 / 6,8–8,6 W ; température CPU 51,5–53,0 / 52,5–60,5 / 52,5–54,0 °C. Retour RAM au niveau initial dans ce cycle, pas de conclusion universelle sur les fuites.
- STOP CONVERSATION_ENGINE reçu à 12:50:38,906, confirmé à 12:50:40,262 (1,355 s internes depuis Stopping, CLI 3,767 s). SIGINT, processus AIML terminé proprement, aucune escalade ; 11 nodes MINIMAL, aucun processus/service AIML résiduel. Maintien MINIMAL ~31,6 s jusqu'au STOP. STOP MINIMAL reçu à 12:51:11,817, confirmé à 12:51:12,171 (0,353 s internes depuis Stopping, CLI 4,172 s), tous les enfants terminés proprement, aucune escalade. Manager IDLE à +0,035 s après confirmation STOP puis jusqu'à la fin de la capture. Aucun détenteur série affiché (limite fuser), contrôle indépendant verification_finale(6).log vide pour nodes/processus/services. manager(7).log ne contient pas la trace finale de fermeture du manager.

**Décision : phase 3C.3.4 validée en nominal sur Qbo et clôturée avec accord de l'opérateur.** Tous les profils disponibles sont désormais qualifiés individuellement (NAVIGATION neutralisé). Cela ne requalifie ni la pertinence universelle de l'AIML, ni les diagnostics en cas de panne, ni la coexistence des profils. Conserver la séparation RUNNING launch / READY applicatif : le SBE décidera de l'usage des composants à partir de leur disponibilité et diagnostics. Aucune modification fonctionnelle.

#### Phase 3C.4 — coexistence des profils (nominal validé)

Ordre retenu : 3C.4.1 MINIMAL + VOICE_OUTPUT + VOICE_INPUT, 3C.4.2 ajout CONVERSATION_ENGINE avec appels manuels (pas de SBE), 3C.4.3 ajout VISION (sans follower ni mouvement) et arrêt global en cascade. Ne passer à l'étape suivante qu'après validation de l'opérateur.

##### Protocole 3C.4.1 — Talk/Listen et ReSpeaker (réalisé)

Constat statique : voice_output.launch.py utilise qbo_tts_pico.yaml puis l'overlay tête V3, service /qbo_driver/say_to_TTS (qbo_msgs/srv/Text2Speach : sentence, success), block_on_call=true ; sortie analogique PulseAudio, volume configuré 80 %. Talk publie /tts_active (std_msgs/Bool, reliable/transient_local) true pendant la lecture, false en fin de lecture ; Listen souscrit au même topic, ferme sa porte de traitement (invalidation des générations audio et vidage de queue), mais garde la capture ouverte ; garde supplémentaire tts_ignore_ms=500 après le retour false. Mute physique et DoA/VAD ReSpeaker restent indépendants. Aucun réglage, modification SBE/Listen/Talk ni changement de volume prévu.

Conditions : Qbo sur support, roues/tête libres et coupure accessible, micro non muet ; un seul manager démarré à vide, aucun autre node/profil en dehors de ceux demandés. Capture des diagnostics avant le START MINIMAL jusqu'à IDLE final. START MINIMAL, attendre ~20 s (11 nodes, diagnostics matériels OK) ; START VOICE_OUTPUT (12 nodes, TTS OK, bouche V3 enabled), puis START VOICE_INPUT (13 nodes, attendre route vérifiée et capture active). Démarrer Talk avant Listen pour vérifier réception du false latched par ce dernier. Relever paramètres effectifs tts_ignore_ms, block_on_call, mouth_animation_enabled, source/sink PulseAudio, streams. Aucun SBE, AIML, VISION, NAVIGATION ni publication de mouvement.

Harnais scripts/audit_phase3c41.py lancé avec python3, --on-robot et --log-file vers un nouveau fichier audio_probe.log : n'active ni n'arrête de profils, crée uniquement un node d'observation temporaire (14 nodes pendant le test) et émet deux demandes TTS explicites. Délai de disponibilité de 45 s, vérification des quatre diagnostics, des profils actifs et de l'unicité des publishers /tts_active et /listen. Journal JSON-lines sur fichier (les diagnostics ne saturent pas l'affichage des consignes), horodaté simultanément en temps monotone relatif et temps Unix de réception ; /diagnostics (Listen, TTS, USB, manager), /tts_active, /listen, DoA (statistiques d'horodatages et compteurs). Retenir les limitations DDS : timestamps de réception, pas de mesure précise de la garde de 500 ms ; diagnostic ~1 Hz. 
1. Phrase humaine témoin « Le jardin est calme ce matin. », silence ensuite (fenêtre 12 s).
2. Phrase TTS distinctive « Le perroquet bleu regarde la lune... » : opérateur silencieux, observer bouche, aucun résultat Listen pendant l'appel et 3 s après. Le script invite ensuite à prononcer « La fenêtre est ouverte ce matin. » dans une fenêtre de 12 s.
3. Deuxième phrase TTS : pendant les premières secondes seulement, opérateur prononce une fois « Les nuages sont blancs. », puis silence. Aucune transcription de cette phrase ou de la voix Qbo dans la fenêtre bloquée ; après fin et 3 s, invite à dire « Les étoiles brillent dans le ciel. » dans une fenêtre de 12 s.
4. Pour chaque cycle : retour TTS success, false/true/false, au moins un diagnostic TTS inhibited=True pendant la lecture, compteur Inhibited frames en hausse, stream actif et route vérifiée, même stream et source, retour TTS inhibited=False, réponse humaine après lecture ; absence de résultats Listen dans fenêtre silencieuse/inhibée, zéro nouvelle erreur d'inférence/reconnexion/perte de trame, DoA présent durant lectures et ensemble des stamps monotones, connected/mute_known vrais et muted faux. Relever les débits DoA, écarts maximaux, ressources, animations bouche/ACK ; validation après revue des journaux et confirmation audibilité/animation/phrases par opérateur, pas à partir du seul code de sortie. Le code 0 signifie critères automatiques satisfaits (non validation matérielle à lui seul) ; 1 contrôle non satisfait ; 2 interruption/timeout. Ne pas relancer immédiatement sur échec ; arrêter proprement et analyser. Contrôle syntaxique Python seul effectué lors de la préparation, aucune exécution ROS ni validation matérielle anticipée.
5. STOP VOICE_OUTPUT en premier (état TTS au repos après retour de l'appel), vérifier Listen et ReSpeaker restent actifs, 12 nodes et route active, pas de processus/sink-input TTS résiduels ; STOP VOICE_INPUT, vérifier 11 nodes, aucun stream/processus Listen résiduel ; STOP MINIMAL, manager IDLE, fuser ports série, puis Ctrl+C manager et contrôle indépendant final. Transmettre manager.log, commands.log, diagnostics.log, audio_probe.log, verification_finale.log ; observer et signaler que les deux lectures et l'animation ont bien été perçues. Les effets de bord de sélection de la source/sink PulseAudio par défaut sont relevés, non modifiés par le harnais.

##### Résultats 3C.4.1 — coexistence Talk/Listen/ReSpeaker (26 décembre 2026)

Sources : commands(7).log, manager(8).log, diagnostics(8).log, audio_probe.log et verification_finale(7).log fournis par l'opérateur. Référence de travail consultée 19b2804 (SHA exécuté non enregistré dans les logs). Opérateur confirme les deux lectures audibles avec animation bouche et arrêt de Qbo. Le harnais a terminé avec code 1 : 25/26 contrôles vrais, seul overlap.human_after_tts=false ; clarification explicite de l'opérateur après analyse : il a prononcé « Les nuages sont blancs » pendant la seconde lecture mais **n'a pas prononcé « Les étoiles brillent dans le ciel » après celle-ci**. Le contrôle correspondant est donc non exercé, pas une preuve de défaut ASR ni un succès à comptabiliser. Les deux courts segments rejetés après le TTS (480 et 500 ms) ne sont pas attribués à une phrase qui n'a pas été prononcée.

- START MINIMAL 1798289579,148, launch RUNNING +0,503 s, ReSpeaker acoustic ready +3,324 s, premiers diagnostics matériels complets +12,154 s, 11 nodes. START VOICE_OUTPUT 1798289612,932, launch RUNNING +0,503 s, premier diagnostic TTS +3,034 s, 12 nodes. START VOICE_INPUT 1798289628,162, RUNNING +0,504 s, premier diagnostic +3,854 s, modèle small CUDA int8_float16 load 1,445 s, 13 nodes ; node temporaire d'observation seulement durant l'essai. Paramètres effectifs conformes : tts_ignore_ms=500, block_on_call=True, mouth_animation_enabled=True.
- 3 127 DiagnosticArray complets, 5 058 statuts : 5 057 OK, 1 WARN settling ReSpeaker, zéro ERROR/STALE. 193/193 Listen, 189/189 Talk et 148/148 manager OK. IMU 256/256 OK. Stream Listen ID 3, source ID 1 (ReSpeaker XVF3800), route vérifiée et capture active, aucune reconnexion ni trame perdue, aucun échec d'inférence, aucun hard cap. Dernier diagnostic Listen : 2 segments acceptés, 27 rejets sur toute la fenêtre, 892 trames inhibées (8 initialisation + 437 + 447).
- Phrase témoin « Le jardin est calme ce matin. » confidence 0,857, durée 2 620 ms, inférence 0,546 s. Après première lecture « La fenêtre est ouverte ce matin. » confidence 0,891, durée 2 740 ms, inférence 0,569 s. Les deux transcriptions sont conformes. Après deuxième lecture : aucune phrase volontaire émise ; Listen IDLE et TTS inhibited=False observés à t=64,943 s après front false à 63,596 s, puis traitement de deux segments rejetés à ~68,943/74,943 s, zéro échec d'inférence. La reprise de traitement est démontrée ; la transcription humaine après cette lecture reste non exercée.
- TTS 1 : success=True, true/false séparés de 8,243 s (lecture interne 8,242 s), 437 trames inhibées, aucun résultat Listen sur fenêtre d'inhibition/silence. Animation bouche 201/206 trames ACK, 5 non envoyées ou non acquittées, END ACK, Finished, aucune erreur. TTS 2 : success=True, true/false séparés de 8,434 s (lecture interne 8,433 s), 447 trames inhibées, aucun résultat Listen pendant lecture/guard/silence malgré la phrase humaine que l'opérateur confirme avoir prononcée. Bouche 206/210 ACK, 4 non envoyées ou non acquittées, END ACK, Finished, aucune erreur. Talk 2 acceptées, 2 complétées, zéro failed/rejected. Les volumes, source et sink installés n'ont pas été changés par le protocole.
- DoA : 812 observations, 10,00004 Hz, médiane des intervalles 99,998 ms, max 121,427 ms, 263 VAD ; stamps monotones, connected/mute_known vrais et muted faux. Pendant TTS 1 : 82 observations, 10,00018 Hz, max 121,215 ms ; pendant TTS 2 : 85 observations, 9,99996 Hz, max 120,995 ms. ReSpeaker 266 diagnostics (265 OK et 1 WARN settling), 1 connexion, 0 échec USB/reconnexion, 2 647 échantillons et 900 VAD au dernier diagnostic, LED éteintes confirmées. La continuité DoA/VAD et le contrôle USB ne sont pas perturbés en nominal.
- Ressources globales MINIMAL seul avant / Talk+Listen+MINIMAL / MINIMAL seul après : RAM 16,8–17,1 / 17,5–23,1 / 17,0–17,2 % ; CPU 4,1–19,2 / 6,8–26,4 / 5,7–28,0 % ; GPU 0 / 0–99,8 / 0 % ; VDD_IN 6,7–9,8 / 7,1–12,7 / 6,8–8,5 W ; température CPU 51,6–53,8 / 52,4–54,9 / 53,2–54,2 °C. Fenêtres échantillonnées entre START/STOP ; retour RAM proche du niveau initial. Après STOP Talk, Listen seul avec MINIMAL encore actif (21 échantillons, GPU pic 99,9 %, RAM 22,6–22,8 %).
- STOP VOICE_OUTPUT : reçu 1798289804,959, confirmé 1798289805,364 (0,405 s depuis demande, CLI 3,483 s) ; retour 12 nodes avec Listen RUNNING, stream maintenu. STOP VOICE_INPUT : reçu 1798289825,961, confirmé 1798289826,667 (0,705 s depuis demande, CLI 4,049 s), retour 11 nodes, capture libérée. STOP MINIMAL : reçu 1798289847,433, confirmé 1798289847,838 (0,404 s depuis demande, CLI 2,475 s), manager IDLE à +0,632 s. Enfants terminés proprement, pas d'escalade ; contrôle indépendant verification_finale(7).log vide. manager(8).log n'enregistre pas la trace finale de fermeture du manager.

**Décision : coexistence technique nominale Talk/Listen/ReSpeaker, inhibition et reprise de traitement, animation et arrêts validés.** 25/26 contrôles automatiques satisfaits ; dernier stimulus humain non présenté selon l'opérateur. Ne pas transformer le code 1 en 0 rétroactivement ; pas de retest 3C.4.1 bis séparé à la demande de l'opérateur. Reporter le contrôle de transcription post-deuxième TTS à 3C.4.2, au sein d'échanges question-réponse. Aucune modification du fonctionnement de Qbo.

##### Préparation 3C.4.2 — question/réponse vocale avec AIML, sans SBE (protocole initial)

Les quatre profils sont démarrés explicitement par l'opérateur (MINIMAL → VOICE_OUTPUT → VOICE_INPUT → CONVERSATION_ENGINE). Qbo sur support, roues et tête dégagées, coupure disponible, micro physiquement non muet ; aucune activation de SBE, VISION, NAVIGATION ni commandes de mouvement. 14 nodes attendus (manager inclus) après disponibilité AIML, 15 lors de l'observation. Aucun changement de launch, paramètres ou code de production. Vérifier TTS/Listen/ReSpeaker nominal et AIML V2 READY, bank 688, /aiml/generate_text disponible.

Harnais scripts/audit_phase3c42.py (python3, --on-robot, --log-file vers conversation_probe.log) réutilise les abonnements et horodatages du harnais 3C.4.1 (paramètres optionnels pour nom du node, profils attendus, diagnostic AIML ; valeurs par défaut inchangées). Il ne démarre/arrête rien et ne remplace pas le SBE ; pendant trois fenêtres de dialogue bornées, il reçoit le premier /listen non vide, transmet **le texte réellement transcrit sans le réécrire** au service /aiml/generate_text (type=conversation, context_json vide), relève le retour puis transmet la réponse réellement reçue (non vide, 600 caractères max) au service /qbo_driver/say_to_TTS. Aucun autre service de commande, pas de vectorisation, pas d'écoute/chaînage autonome hors des fenêtres. Trois invites de 15 s chacune, une relance bornée en l'absence de transcription (stimulus non prouvé), interruption au premier contrôle technique non conforme ; timeout de disponibilité 120 s. Questions de référence présentes dans la banque AIML : « Qui es-tu ? », « Tu viens d'où ? », « Quelle est ta maison ? ». Attendre le signal PARLE MAINTENANT ; rester silencieux pendant chaque réponse et trois secondes supplémentaires de mesure après retour TTS. La deuxième et la troisième transcription (après chacune des deux précédentes réponses) vérifient précisément le contrôle reporté de 3C.4.1. Ne pas forger une transcription ou substituer la question attendue en cas d'erreur.

Critères : trois échanges complets (question réellement reconnue + AIML success avec réponse pertinente + TTS success audible), zéro transcription pendant réponse et fenêtre silencieuse suivante, observation TTS inhibited True puis False, trames inhibées en hausse et stream/source inchangés, pas de nouvelle perte de trame, reconnexion ou erreur d'inférence/AIML/TTS, DoA continu et stamps monotones, aucun mute, animation bouche confirmée. Trois requêtes AIML et trois TTS complétés supplémentaires ; analyser la pertinence des réponses manuellement (notamment abstention AIML malgré success) et ne pas assimiler l'échec de reconnaissance ou stimulus absent à un défaut Bringup. Mesures : texte réel, confidence, temps prompt/transcription, temps aller-retour du service AIML, temps de lecture et statistiques DoA ; diagnostic ~1 Hz et timestamps de réception, pas de mesure précise de la garde de 500 ms. Code 0 = critères automatiques satisfaits (pas une validation matérielle à lui seul), 1 = contrôle non satisfait ou stimulus incomplet, 2 = interruption/timeout. Syntaxe des deux harnais vérifiée uniquement, exécution ROS non effectuée dans l'environnement de préparation.

STOP CONVERSATION_ENGINE (13 nodes), STOP VOICE_OUTPUT (12 nodes), STOP VOICE_INPUT (11 nodes), STOP MINIMAL (manager seul), constater capture libérée, ports série libres et IDLE, Ctrl+C manager, contrôle indépendant nodes/processus/services vide. Capture complète /diagnostics du manager à IDLE final ; transmettre manager.log, commands.log, diagnostics.log, conversation_probe.log, verification_finale.log ; confirmer les trois questions effectivement prononcées et les réponses audibles/animation. Analyse et décision avant ajout VISION (3C.4.3).


##### Résultats 3C.4.2 — trois échanges vocaux (26 décembre 2026)

Sources : qbo_phase3c42_k6Vf5Q.zip (essai interrompu), qbo_phase3c42_uVyXDh.zip (redémarrage, diagnostics et arrêt), qbo_phase3c42_retry_97J5uI.zip (harnais relancé durant la seconde session). Référence exécutée cc3d2a4 dans commands.log. Les horodatages du retry concordent avec les diagnostics de la seconde archive ; ce ne sont pas trois essais indépendants. L'opérateur confirme les trois échanges entendus, une latence perceptible et Qbo arrêté.

**Premier essai : non validé, deux anomalies distinctes.** Le manager a accepté les quatre START (RUNNING du launch ne garantit pas la disponibilité matérielle/logicielle). Le diagnostic AIML V2 est resté UNAVAILABLE, Ready=False, Bank passages=0 (128 ERROR). Le journal manager à 1798291207,594 indique exactement `AIML V2 unavailable: Untracked or changed legacy reads: qa_battery_ch.json`, puis service V2 indisponible. Le harnais n'a pas franchi ready() ; quatre transcriptions Listen reçues, aucun appel AIML du harnais, TTS Accepted=Completed=0 dans les diagnostics de cette archive. Aucun défaut de liaison Listen/AIML : le harnais attendait le moteur. Cause du changement/non-suivi de qa_battery_ch.json non établie ; ne pas modifier la banque ni son contrôle d'intégrité dans cet audit. Au second démarrage, AIML READY, 688 passages, requête CLI « qui es-tu » success avec réponse attendue. À surveiller aux futurs démarrages.

- Alimentation avant coupure : 8 WARN Low battery, 156 ERROR Empty battery, tension mesurée 11,50→11,20 V, External Power=False. Dernier diagnostic batterie à 1798291337,816, tension 11,20 V. Pas de trace d'arrêt complet, pas de journal persistant du boot précédent selon l'opérateur. Coupure propre commandée par QBoard3 au seuil déclaré de 11 V plausible et cohérente avec l'état critique, mais franchissement du seuil et cause exacte non enregistrés. Ne pas attribuer automatiquement le refus AIML à la batterie. 3 294 OK, 8 WARN et 284 ERROR parmi les statuts exploitables (156 batterie, 128 AIML).
- Observation opérateur complémentaire : lors d'un premier test, une réponse était perceptible par la LED mais l'amplificateur était éteint, donc aucun retour sonore sur HP. Ce constat matériel n'est pas horodaté et ne peut pas être associé au TTS (compteur zéro) de l'archive interrompue ; ne pas le compter comme échange audible. Contrairement à un retour logiciel TTS success ou à un signal LED, l'audibilité doit être confirmée physiquement. Ajouter ampli allumé/volume adapté aux conditions initiales.
- Deuxième session : tension mesurée 13,00–13,44 V, External Power=True. 615 ERROR batterie « Power PC Off » malgré Jetson fonctionnel, entre 1798295275,924 et transition Battery OK à 1798295890,925 (Power PC=True, 13,35 V), puis OK jusqu'à STOP MINIMAL. Selon l'opérateur, branchement de l'alimentation externe démarre le Jetson avant appui sur le BP QBoard3 ; si cette carte ne sait pas que le PC est allumé, le retrait de l'alimentation l'arrête sans transfert sur la batterie. Explication cohérente, non testée ici : incohérence d'état QBoard3 à traiter dans un audit dédié avant bascule secteur/batterie et démarrage à froid. Ne pas débrancher l'alimentation pour le prochain essai, ni contourner les protections. Les diagnostics de configuration ne doivent pas masquer cet ERROR. 15 037 OK, 2 WARN USB settling et 615 ERROR batterie dans les statuts exploitables ; deux messages IMU isolés dans manager.log (un avant le retry, un au STOP MINIMAL), pas de défaillance IMU publiée en diagnostic dans cette session. Pas de nouvelle intervention sur les contrôleurs.
- Second START MINIMAL 1798295262,863, launch +0,509 s, ReSpeaker acoustic ready +3,366 s. TTS prêt +1,052 s après START VOICE_OUTPUT ; Whisper prêt +4,209 s après START VOICE_INPUT. AIML V2 prêt +18,064 s après START CONVERSATION_ENGINE, service +18,124 s. Les quatre profils RUNNING durant le retry, aucun error_profile. 14 nodes attendus ; diagnostic prêt du harnais obtenu +3,547 s, durée totale 69,146 s. La garde de ready() ne couvrait pas la batterie : en conséquence, la présence de l'ERROR au début du retry est consignée, pas assimilée à un système intégralement OK.

| Échange | Question de référence | Transcription réelle | Confidence | Invitation→Listen | Inférence Whisper | AIML RTT | TTS (demande→active) | Lecture |
|---|---|---|---:|---:|---:|---:|---:|---:|
| 1 | Qui es-tu ? | Qui es-tu ? | 0,6795 | 5,410 s | 0,514 s | 0,002409 s | 0,320252 s | 4,536 s |
| 2 | Tu viens d'où ? | Tu viens de jouer ? | 0,7355 | 10,138 s | 0,504 s | 0,151371 s | 0,161875 s | 2,482 s |
| 3 | Quelle est ta maison ? | qu'elle est ta maison | 0,6903 | 7,093 s (2e invitation) | 0,513 s | 0,178548 s | 0,166046 s | 2,469 s |

Réponses AIML : 1 « Moi, c'est Qbo, un robot compagnon qui aime les échanges. » ; 2 et 3 « Je ne sais pas répondre à cette question. » Trois appels success et trois TTS réalisés ; 1 réponse pertinente à la question de référence, 2 abstentions sur le texte réellement transcrit (pas une erreur de lancement). Le harnais conserve mot pour mot les résultats Listen. Le délai invitation→transcription inclut préparation/réaction de l'opérateur, parole, segmentation et inférence, et n'est pas une latence mesurée depuis la fin de parole ; première fenêtre de 15 s sans résultat au tour 3, total invitation initiale→Listen 24,286 s. Inférence sur les 3 énoncés : 0,504–0,514 s, AIML RTT 2–179 ms, réception Listen→TTS active 323/314/345 ms. Garde de 3 s après chaque TTS volontairement imposée par le harnais. Latence perçue essentiellement en amont de Listen et temporisations ; ne pas changer les composants au titre du Bringup. Qualification linguistique séparée.

- 40/40 contrôles automatiques satisfaits (10 par tour (30 au total) + 10 globaux), 3 échanges, 4 appels AIML post-redémarrage (dont le CLI direct), interne errors=0, 3 TTS Accepted=Completed=3, Failed=Rejected=0. 3 transcriptions acceptées et 84 rejets sur toute la longue session Listen après redémarrage, aucun échec d'inférence, perte de trame, reconnexion, hard cap ; stream 1/source 1 et route vérifiée. Aucune transcription durant les 3 lectures et les fenêtres silencieuses suivantes, TTS inhibited True puis False, 251+149+148=548 nouvelles trames inhibées. Les 2e et 3e transcriptions démontrent la reprise après chacune des réponses précédentes : contrôle reporté de 3C.4.1 exercé.
- Animation bouche : 107/107, 57/62, 57/62 trames ACK, Finished, END ACK pour les 3 réponses, zéro erreur TTS. Audibilité confirmée par l'opérateur pour le retry ; animation vérifiée par diagnostics, sans présumer une confirmation visuelle spécifique à chacun des trois échanges.
- ReSpeaker : 685 observations, 10,00002 Hz, intervalle médian 100,000 ms, max 121,511 ms, 45/25/25 observations durant les trois lectures respectivement. Stamps monotones, connected/mute_known vrais, muted faux, aucun échec USB/reconnexion. Ressources sur 69 échantillons pendant le retry : RAM 28,1–29,3 %, CPU 7,5–30,8 %, GPU 0–99,8 %, VDD_IN 7,2–14,3 W, CPU 56,2–58,2 °C. Sur toute la seconde session : RAM 11,3–29,3 %, CPU 4,4–99,9 %, GPU 0–99,9 %, VDD_IN 6,7–17,8 W, CPU 54,4–62,9 °C, incluant chargement et tests préalables ; valeurs échantillonnées, pas de mesure de pic absolu.
- STOP CONVERSATION_ENGINE interne 1,456 s (CLI 4,063 s), VOICE_OUTPUT 0,303 s (CLI 1,376 s), VOICE_INPUT 0,754 s (CLI 2,836 s), MINIMAL 0,654 s (CLI 3,987 s). Manager IDLE à +0,480 s après STOP MINIMAL ; verification_finale.log : nodes, processus et service résiduels vides. Trace finale de fermeture manager non présente dans manager.log ; contrôle indépendant et opérateur confirment l'arrêt.

**Décision : 3C.4.2 clôturée pour la coexistence technique vocale et la reprise Listen après les réponses, non-régression nominale des profils lors du retry ; pas de qualification sémantique complète, ni qualification du démarrage avec batterie critique, de la QBoard3 ou de l'intégrité de la banque AIML.** 1 réponse pertinente sur 3, 2 abstentions ; anomalie alimentation et intégrité conservées comme limites, conditions préalables renforcées pour 3C.4.3. Aucune modification du code de production.

##### Préparation 3C.4.3 — cinq profils, visage visible et arrêt global (protocole réalisé)

Objectif : reproduire trois échanges vocaux avec VISION en charge réelle (visage présent devant la caméra, inférence SFace), comparer les mesures à 3C.4.2, contrôler le graphe (17 nodes sans le harnais, 18 pendant le harnais) et l'arrêt global via SIGINT du manager. VISION a déjà été qualifié individuellement sans visage ; cette fois tester le traitement concomitant, pas une nouvelle campagne de précision faciale. Aucun SBE, NAVIGATION, follower, commande de déplacement, apprentissage ou changement de paramètres. qbo_face_vision.launch.py force start_enabled=True pour le tracker, profile_vision.launch.py transmet enable_follower=false/debug_image=false.

Conditions : support stable, roue/tête dégagées, recentrage MINIMAL déjà autorisé, coupure disponible, source externe stable et maintenue durant tout le test, QBoard3 logique PC et Qboard ON diagnostic Battery OK avant les autres profils (ne pas débrancher l'alimentation et ne pas changer le seuil de protection), ampli allumé, micro non muet, opérateur habitué au protocole ; /dev/cam_usb présent. Lancer manager seul et capture /diagnostics (timeout 900 s, --full-length, --no-daemon). START MINIMAL ; contrôler batterie et autres diagnostics avant tout autre START. START VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE puis VISION, attendre chaque disponibilité réelle comme auparavant ; vérifier graphe et absence de follower. Prendre position devant la caméra à hauteur de visage, environ 0,8–1 m, sans déplacements de tête/base demandés. Réutiliser les mêmes trois questions de référence, rester visible et silencieux pendant chaque réponse, attendre PARLE MAINTENANT pour les questions.

Harnais : `python3 ~/qbo_ws/src/qbo_bringup/scripts/audit_phase3c42.py --on-robot --vision --log-file "$LOGDIR/conversation_probe.log"`. Option nouvelle, mode historique sans --vision inchangé fonctionnellement. Sous --vision, ready exige cinq profils, readiness audio/AIML originale et diagnostics récents OK face_tracker + qbo_face_recognition + batterie, tracker actif/video OK, SFace et stockage privés disponibles, base présente, aucun enrollment, présence unique des publishers image/observation, follower absent, Power PC/Power Qboard/External Power=True ; le harnais n'abonne pas les images et ne produit pas de commande Vision. Une anomalie batterie fraîche/stale durant les callbacks interrompt le test ; arrêt manuel des profils/manager requis. Relever les compteurs diagnostiques par tour : frames acceptées, images/observations reçues, tentatives d'inférence et embeddings utilisables en hausse, aucune nouvelle erreur d'inférence, timeout stream/input ni diagnostic non OK des trois statuts, readiness conservée. État d'identité enregistré sans nom. Si aucun visage exploitable (taille minimale 80 px), essai incomplet, pas preuve de défaut du bringup ; ne pas abaisser le seuil ni activer follower. Aucun test simulé n'est qualification Qbo ; contrôle syntaxique Python du harnais seulement à sa préparation.

Attendus : 3 échanges complets, 70 contrôles automatiques si tous les tours sont parcourus (40 audio + 10 par tour vision/alimentation), code 0, audibilité et animation constatées par opérateur, cohérence des réponses à analyser ; diagnostics et compteurs de vision permettant d'établir la charge réelle pour chaque échange ; comparer temps AIML/Listen/TTS, DoA, RAM/CPU/GPU, puissance/température aux échantillons 3C.4.2. Pas de seuil arbitraire de performance ou de reconnaissance d'identité ; si code 1/2, conserver logs et analyser sans enchaîner un autre dialogue. Ne pas lancer/arrêter de profil depuis le harnais.

Arrêt global : une fois le dialogue terminé et TTS inactif, demander STATUS des profils et vérifier le graphe. Ctrl+C au terminal manager (tee -i pour conserver les logs), sans STOP préalables, afin d'exercer shutdown_all et l'ordre dépendants avant MINIMAL. Ne pas provoquer une panne matérielle ni tuer un contrôleur. Vérifier messages d'arrêt de chacun, aucun launch/enfant résiduel, nodes/services directs vides, fuser -v sur ports série et /dev/cam_usb (sans -k), absence de stream audio Qbo. Captures via tee manager.log, commands.log, diagnostics.log, conversation_probe.log, verification_finale.log. Confirmer audibilité/animation/visage dans le champ et arrêt réel. Qualification matérielle et suite seulement après analyse et accord de l'opérateur.


##### Résultats 3C.4.3 — cinq profils avec reconnaissance visuelle réelle et arrêt global (26 décembre 2026)

Source : qbo_phase3c43_ei2XPa.zip fourni par l'opérateur, cinq fichiers commands.log, conversation_probe.log, diagnostics.log, manager.log, verification_finale.log. Commit exécuté f5f05a6 (branche feat/bringup-reliability). L'opérateur estime l'essai conforme et souhaite clôturer l'audit. Le log summary contient 70/70 contrôles vrais, trois échanges terminés en 40,409 s ; le code numérique de sortie n'a pas été enregistré dans commands.log, mais l'état de tous les contrôles est explicite.

- START MINIMAL 1798297233,371, launch RUNNING +0,503 s ; premier diagnostic ReSpeaker ready +4,034 s, carte batterie en fonctionnement. 11 nodes. START VOICE_OUTPUT 1798297374,227, RUNNING +0,502 s, premier diagnostic TTS +3,078 s. START VOICE_INPUT 1798297380,794, RUNNING +0,503 s, premier diagnostic Listen +3,841 s. START CONVERSATION_ENGINE 1798297392,722, RUNNING +0,503 s ; service AIML READY +17,560 s. START VISION 1798297419,538, RUNNING +0,502 s ; /dev/cam_usb -> video6, tracker premier diagnostic ERROR +4,027 s, récupération OK +8,043 s. Graphe de 17 nodes avant le probe, les cinq profils RUNNING ; aucun follower/SBE ni navigation. ready() du script +1,761 s.
- 3 554 DiagnosticArray exploitables, 5 680 statuts : 5 675 OK, 1 WARN USB settling et 4 ERROR face_tracker « Video stream timeout or unavailable », tous au démarrage Vision. Le timeout initial est réel (stream_timeouts=1) ; pas de nouvelle occurrence dans le dialogue ni après. Les 972 statuts pendant les 40,409 s du probe sont tous OK. Batterie 277 mesures avec valeurs : 12,90–13,50 V, External Power=True, Power PC=True, Power Qboard=True ; 13,42–13,50 V durant le probe ; aucune erreur batterie. Pas de reproduction du défaut QBoard3 de 3C.4.2, mais bascule secteur/batterie non essayée.

| Tour | Question de référence | Transcription réelle | Confidence | Invitation→Listen | Whisper inférence | AIML RTT | Listen→TTS active | Lecture |
|---|---|---|---:|---:|---:|---:|---:|---:|
| 1 | Qui es-tu ? | qui y est-tu? | 0,561 | 4,282 s | 535 ms | 207 ms | 365 ms | 2,473 s |
| 2 | Tu viens d'où ? | Tu viens d'où ? | 0,782 | 4,437 s | 561 ms | 3 ms | 268 ms | 3,866 s |
| 3 | Quelle est ta maison ? | quel est ta maison? | 0,679 | 4,940 s | 511 ms | 161 ms | 324 ms | 2,478 s |

- Une réponse pertinente sur trois (« Je suis un robot Qbo adapté et développé par Sylvain. » au tour 2), deux abstentions sur les textes transmis, aucun appel en erreur. Trois questions reconnues au premier stimulus ; latence invitation→texte meilleure sur cet échantillon que lors du retry précédent, sans pouvoir déduire une amélioration intrinsèque du modèle (interaction et segmentation différentes). AIML 3 requests/0 internal_errors/0 unsuccessful, banque 688. Listen→TTS active 268–365 ms contre 314–345 ms sans Vision ; aucune dégradation systématique démontrée sur ces trois mesures. 3 TTS terminés, bouche Finished, END ACK, 57/62, 92/96, 57/62 trames ACK ; validation par diagnostics (pas de mesure acoustique ni nouvelle confirmation visuelle individuelle horodatée). L'opérateur juge l'essai conforme.
- ReSpeaker : 395 observations, 10,00011 Hz, intervalle médian 99,996 ms, maximum 128,364 ms ; 25/39/25 observations pendant les lectures, aucun reconnect/failure USB, connecté/non muet, stamps monotones. Listen : 150+218+148=516 trames inhibées supplémentaires, zéro transcription dans fenêtres de lecture et garde ; stream 3/source 1 sans changement, aucune perte de trame, erreur d'inférence, reconnexion ou hard cap, trois transcriptions dans le probe et une autre après celui-ci hors fenêtre (non envoyée à AIML). 25 rejets sur la session dont 2 dans le probe. Pas d'inhibition persistante.
- Vision pendant les tours (compteurs aux bornes diagnostiques) : 249/307/237 frames acceptées et 21/31/27 tentatives d'inférence et embeddings utilisables en hausse (793 frames, 79 inférences sur fenêtres par tour). Identity state RECOGNIZED aux trois fins de tour. Sur le probe complet, premier/dernier diagnostic exploitable : 695→1670 frames acceptées, 90 rejets constants, 9→99 inférences/embeddings, zéro erreur d'inférence et timeout input, stream_timeouts=1 inchangé ; 2 pertes tracking antérieures au dialogue, 4 resets input constants durant celui-ci. 3 confirmations et 2 révocations d'identité cumulées au dernier diagnostic du probe ; ne pas assimiler l'état reconnu à une validation biométrique d'identité continue. Coût reconnaissance sur fenêtre diagnostique finale du probe : total mean 29,486 ms, p95 37,493 ms, max 45,530 ms ; source age mean 115,363 ms. À la fin de la session caméra, 2451 frames reçues, 2361 acceptées, 90 rejetées, 106 inférences utilisables/0 erreur, 74 small face rejections, identité UNKNOWN ; pertes/revocations et temps de démarrage à suivre côté Vision, pas de changement dans ce chantier.

| Ressource échantillonnée | 3C.4.2 (69 échantillons, quatre profils) | 3C.4.3 (41 échantillons, cinq profils) |
|---|---:|---:|
| RAM | 28,1–29,3 % | 30,9–31,1 % |
| CPU | 7,5–30,8 % | 23,2–48,7 % |
| GPU | 0–99,8 % | 0–99,8 % |
| VDD_IN | 7,2–14,3 W | 8,2–13,2 W |
| Température CPU | 56,2–58,2 °C | 58,4–61,0 °C |

Durant la seconde session complète 3C.4.3 (288 échantillons Orin, chargements inclus) : RAM 16,1–31,1 %, CPU 4,3–99,5 %, GPU 0–99,8 %, VDD_IN 6,8–18,4 W, CPU 53,7–63,8 °C. Cette charge ne justifie pas une nouvelle optimisation Bringup ; pics GPU et charges de lancement à surveiller. Ce sont des valeurs échantillonnées sur des fenêtres différentes, pas des pics absolus ni une qualification thermique/endurance.

**Arrêt global réel** : SIGINT manager, Shutdown requested, puis VISION 0,303 s → CONVERSATION_ENGINE 1,306 s → VOICE_INPUT 0,704 s → VOICE_OUTPUT 0,353 s → MINIMAL 0,453 s. Durée du premier log Stopping (1798297519,951) au dernier Profile stopped (1798297523,075) : 3,124 s. Les dix processus enfants mentionnés dans manager.log terminent proprement, All profiles stopped, manager process has finished cleanly (PID 47573), pas d'escalade SIGTERM/SIGKILL observée. Le contrôle final direct ne relève aucun node, processus, service ni détenteur des trois ports série et de la caméra (limites de visibilité et permissions fuser). Arrêt global manager qualifié sur Qbo, distinct de la cascade automatique après une panne réelle, qui n'a pas été provoquée.

**Décision : 3C.4.3 et phase 3C nominale clôturées.** Coexistence effective des cinq profils sur Qbo en démarrage manuel, Vision en inférence réelle, audio/DoA et arrêt global validés. Quatre diagnostics Vision ERROR transitoires avant disponibilité, sans défaut subsistant pendant le dialogue. Précision linguistique, biométrie, fonctionnement en mouvement, défaillances matérielles, bascule QBoard3 et démarrage systemd/SBE ne sont pas requalifiés. Aucun changement de code de production dans la clôture documentaire.

## 7. Bilan de qualification et limites de clôture

**Décision de clôture :** l'audit du noyau technique Bringup en exploitation manuelle nominale est clôturé à la demande de l'opérateur. Ce périmètre est une base utilisable pour poursuivre le projet Qbo, et ne constitue pas la qualification finale de toutes les situations du cahier des charges initial. Aucun test simulé n'est compté comme validation matérielle.

| Critère initial | État au 26/12/2026 |
|---|---|
| Compilation ciblée / installation | Validée sur l'environnement Qbo existant (build classique sans --symlink-install ; dépendances et installation propre à partir de zéro non requalifiées). |
| Démarrage à froid du système | Non testé dans les conditions définies ; redémarrage après coupure batterie en 3C.4.2 n'est pas un test de démarrage systemd à froid. |
| Unicité manager | Refus double lancement et réacquisition du verrou sous le même compte/HOME validés ; pas de verrou inter-utilisateurs ou distribué. |
| Démarrage avec périphérique indisponible | Non qualifié sur Qbo dans le cadre Bringup. RUNNING signifie processus launch vivant, jamais disponibilité matérielle. |
| Reconnexion USB | ReSpeaker qualifié individuellement précédemment ; campagne dégradée avec Bringup non effectuée. |
| Arrêt et relance | Trois cycles MINIMAL, arrêts individuels et arrêt global réel des cinq profils validés, sans résidu détecté ; reprise après ERROR vérifiée sur fixtures, pas par panne matérielle. |
| Défaillance d'un enfant / parent | Fixtures Linux/ROS Launch : sortie enfant n'implique pas la sortie du launch ; sortie parent détectée, groupe nettoyé, cascade des dépendants et reprise explicite testées. Défaillance réelle d'un contrôleur matériel non provoquée. |
| Synchronisation SBE / diagnostics | Contrat technique stabilisé (service et diagnostics) ; consommation, arbitrage et reprise SBE non requalifiés. |
| Interface web indépendante | Orientation approuvée ; réalisation, contrôle d'accès et service à traiter dans le chantier interface/SBE. |
| Coexistence nominale | 70/70 sur les cinq profils, précédés de 40/40 audio, mesures détaillées ci-dessus ; précision ASR/AIML, reconnaissance faciale et mouvement ne sont pas requalifiés. |
| Sécurité de mouvement | NAVIGATION réservé, follower non lancé, tests sur support ; MINIMAL peut recentrer la tête, protection physique nécessaire ; pas de qualification du déplacement. |
| Documentation | README opérationnel, AUDIT (historique/mesures) et Systemd_setup actualisés ; anciennes versions conservées intégralement dans docs/archive, documentation matérielle et D435 préservées. |
| Revue du diff et fusion | Diff depuis 39f56a4 au commit testé f5f05a6 : 28 commits, 31 fichiers, périmètre qbo_bringup et nettoyage SMACH qbo_interface autorisé. Aucun changement dans les contrôleurs, driver, vision, respeaker, SBE ou interfaces messages. Clôture documentaire seule ensuite. Fusion nominale explicitement autorisée le 26/12/2026 ; les qualifications restantes sont reportées et ne sont pas assimilées à des succès. |

### Suite recommandée (hors clôture du noyau nominal)

1. Auditer la QBoard3 et valider alimentation/BP/bascule secteur-batterie/arrêt propre avec protocole dédié ; ne pas tester par coupure improvisée.
2. Préparer l'interface web de maintenance indépendante et sa sécurité d'accès ; utiliser le service Bringup, pas un double orchestrateur. Revoir la consommation des diagnostics par SBE (absence/fraîcheur/ERROR des contrôleurs et états du launch).
3. Qualifier les scénarios dégradés sur Qbo, périphérique absent, panne de node/launch et récupération USB ; arrêter les dépendants en cas de perte du prérequis technique ; ne pas déclencher de redémarrage implicite. Ne pas masquer les anomalies QBoard3, IMU, démarrage Vision ou intégrité AIML ; les traiter dans leur package si nécessaire.
4. Versionner et tester systemd (environnement réellement sourcé, HOME, overlay usb_cam, audio utilisateur, accès USB, journaux persistants et stop ordonné) et démarrage à froid sans SBE/mouvement automatique ; valider ensuite séparation interface/SBE.
5. L'opérateur autorise l'intégration du périmètre nominal manuel sur main ; conserver explicitement les essais restants pour les chantiers suivants. La version logicielle reste 0.1.1, la documentation est versionnée 1.0.0 ; une éventuelle nouvelle version logicielle sera décidée séparément.

## 8. Journal des évolutions

| Date | Étape | Résultat |
|---|---|---|
| 2026-12-25 | 0 | Audit statique du commit 39f56a4 et feuille de route |
| 2026-12-25 | 1A | État initial au repos mesuré |
| 2026-12-25 | 1B | Bringup Manager autonome et arrêt au repos validés |
| 2026-12-25 | 2A | Branche et documentation initiale validées (546a2ee) |
| 2026-12-25 | 2B | Retrait SMACH (ef16be6), compilation classique de 2 packages, aucun résidu détecté, manager autonome et arrêt au repos validés |
| 2026-12-25 | 2C | Consolidation du point d'entrée et des dépendances (9e4e157), refus et arrêt au repos validés sur Qbo |
| 2026-12-25 | 3A | Supervision Linux (7c6414f), 12/12 tests sur Qbo en 4,033 s ; non-régression ROS à vide et absence de résidus validées |
| 2026-12-26 | 3B.1 | Décisions 3B approuvées ; 30/30 sur Qbo en 4,293 s ; double lancement refusé, commandes et réacquisition du verrou conformes (0738369) |
| 2026-12-26 | 3B.2 | Cascade, reprise explicite et diagnostics (725255f) ; 41 tests sur Qbo confirmés, nouvelles clés IDLE observées, incident daemon CLI résolu sans changement de code |
| 2026-12-26 | 3C.1 | Harnais réel ROS 2 Launch (0790c9d), 3/3 scénarios, code 0, groupes communs et aucun résidu ; escalade nominale à 5 s à traiter ; sécurité MINIMAL à valider |
| 2026-12-26 | 3C.1 bis | Option non interactive (d805672), 42/42 tests en 5,471 s, 3/3 scénarios réels ROS Launch, arrêt nominal 5,116 s → 0,101 s, aucun résidu ; validée sur Qbo sans contrôleur matériel |
| 2026-12-26 | 3C.2 premier cycle | MINIMAL nominal sur Qbo : 1557 statuts OK, disponibilité complète observée à 13,212 s, STOP interne 1,055 s, aucun processus résiduel ; répétabilité, découverte directe et diagnostic IDLE post-STOP à compléter |
| 2026-12-26 | 3C.2.3 | Deux cycles supplémentaires nominaux sous le même manager, 4041 statuts OK sur trois cycles, disponibilité 13,122–13,212 s, STOP interne 0,553–1,055 s, graphe 10/1, IDLE post-STOP confirmé ; contrôle final indépendant vide reçu, phase 3C.2 nominale validée |
| 2026-12-26 | 3C.3.1 | VISION + MINIMAL : 13 nodes, 2556 statuts OK, disponibilité VISION 4,871 s, arrêt interne 0,303 s sans interruption MINIMAL, aucun résidu ; aucun visage visible et pas d'inférence, intégration nominale validée |
| 2026-12-26 | 3C.3.2 | VOICE_OUTPUT + MINIMAL : 11 nodes, 2214 statuts OK, TTS prêt à 1,082 s, lecture 5,019 s audible, transition false/true/false, STOP interne 0,303 s ; profils arrêtés, contrôle final manager à refaire ; overlay bouche V3 identifié |
| 2026-12-26 | 3C.3.2 bis | e6f0e4b : 2554 statuts OK, TTS/mouth validés, 115/119 trames ACK, END ACK, retour IDLE, STOP 0,352 s, contrôle final vide ; erreur IMU isolée avant VOICE_OUTPUT à surveiller |
| 2026-12-26 | 5A anticipée | 8f3547e : ReSpeaker V0.2.2 dans MINIMAL, 11 nodes, 1519 OK + 2 WARN settling, 429 messages à 10 Hz, zéro erreur USB, STOP 1,105 s, contrôle final vide ; nominal validé avant VOICE_INPUT |
| 2026-12-26 | 3C.3.3 | VOICE_INPUT + MINIMAL/ReSpeaker : 107/107 Listen OK, 3011 OK + 2 WARN settling, 1393 DoA à 9,99 Hz, 3 transcriptions acceptées (1 différente de la phrase prévue), 50 rejets à surveiller, zéro erreur d'inférence/USB, STOP internes 0,754/0,353 s, contrôle final vide ; intégration nominale validée |
| 2026-12-26 | 3C.3.4 | CONVERSATION_ENGINE + MINIMAL : 77/77 AIML OK, 2708 OK + 1 WARN settling, 688 passages, service prêt en 16,790 s, 4 requêtes traitées (3 conformes, 1 abstention sémantique), zéro erreur interne, STOP 1,355/0,353 s, contrôle final vide ; qualification individuelle nominale clôturée |
| 2026-12-26 | 3C.4.1 | Talk/Listen/ReSpeaker : 25/26 contrôles, code 1 (dernière phrase non prononcée, contrôle reporté), 5057 OK + 1 WARN settling, 2 TTS OK et END ACK, 884 trames inhibées, 812 DoA à 10 Hz, zéro erreur USB/inférence, arrêts 0,405/0,705/0,404 s, contrôle final vide ; coexistence technique validée |
| 2026-12-26 | 3C.4.2 | Retry cc3d2a4 : 40/40, 3 échanges (1 réponse pertinente, 2 abstentions), 548 trames inhibées, 685 DoA 10 Hz, réponse TTS active 314–345 ms après Listen, 3 END ACK, aucun résidu ; coupure batterie / état QBoard3 et refus initial d'intégrité AIML documentés, reprise technique validée ; 3C.4.3 préparée avec option --vision |
| 2026-12-26 | 3C.4.3 | f5f05a6 : 70/70, 5 profils / 17 nodes, 79 inférences/embeddings sur 3 tours, 516 trames inhibées, 395 DoA à 10 Hz, 972 statuts OK pendant le dialogue ; 4 ERROR Vision transitoires au démarrage ; arrêt global 3,124 s, aucun résidu détecté ; nominal manuel validé |
| 2026-12-26 | Clôture documentaire | Guide d'exploitation actualisé, historiques archivés, bilan et limites explicités ; aucune fusion à cette étape ni changement de code de production |

| 2026-12-26 | Autorisation d'intégration | Accord explicite de l'opérateur pour fusionner feat/bringup-reliability sur main ; comparaison 39f56a4 → 0bed500 : 29 commits, 43 fichiers, exclusivement qbo_bringup et qbo_interface. Depuis f5f05a6, uniquement documentation ; système/dégradé restent non qualifiés. |

Le journal des évolutions et les protocoles détaillés sont centralisés dans ce document. Voir [README.md](README.md) pour l'exploitation actuelle, [Systemd_setup.md](Systemd_setup.md) pour le futur chantier système, et [docs/archive/README.md](docs/archive/README.md) pour les anciennes procédures conservées.
