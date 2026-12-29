# D2 — SBE énergétique installé : observation, décision, comportement

## Objectif et périmètre

Après C1/D1 réel PASS, basculer au lancement opérationnel de qbo_social.
Version package 0.2.0 (setup.py et package.xml alignés) candidate
à la validation sur Qbo. Les probes qui créent les nœuds restent
des tests historiques, pas le mode de fonctionnement quotidien.

Le lancement normal `qbo_social/social.launch.py` :
- event_adapter (énergie seule, une souscription diagnostics) ;
- world_model (énergie seule, mémoire SQLite quotidienne activée) ;
- system_mode_manager (décisions uniquement) ;
- behavior_engine (propositions de comportement énergétique seulement).

Il n'instancie ni Action Executor, ni clients de pilotage, ni
déplacement, charge automatique, HA ou changement de profil. Les
modes et règles legacy restent dans leurs classes, non instanciés
par le lancement normal ; les exécutables individuels en mode legacy
ne sont pas qualifiés. Le précédent argument params_file n'est
plus utilisé par ce lancement : les drapeaux sûrs sont explicites
et ne peuvent pas être remplacés par un ancien YAML social.
Le point d'entrée historique qbo_bringup/qbo_system.launch.py
redirige vers ce lancement (anciens arguments acceptés mais sans
effet). qbo_startup, manager, profils, interface, firmware et seuils
matériels ne sont pas modifiés.

Le lancement effectue d'abord un preflight ROS (aucun autre SBE
visible ni éditeur d'intentions/propositions). Si un nœud de la
chaîne s'arrête, le launch arrête ses autres nœuds. Ce preflight
est une vérification de découverte ROS, pas un verrou distribué ;
ne pas lancer des commandes concurrentes ni un ancien launch.
Le service indépendant qbo_social_energy.service utilise le même
launch et un preflight avant le démarrage. Il est aligné sur
l'environnement (utilisateur, workspace, domaine 0,
ROS_LOCALHOST_ONLY=0) des services Bringup/interface existants.
Le service ne dépend pas d'un profil actif et ne commande pas
Bringup ; en IDLE les observations peuvent être insuffisantes.
Restart=always avec limitation du nombre de redémarrages.
Arrêt propre SIGINT, fermeture bornée du writer ; les composants
techniques indépendants ne sont pas arrêtés. Le service n'est ni
installé ni activé automatiquement par le build.

## Comportement (vrai Behavior Engine existant)

Le Behavior Engine consomme uniquement les décisions C1
`/qbo_social/energy_decision`. Il vérifie le contrat et l'âge
du message ; décision périmée après 3 s => information insuffisante
sans réemploi d'une ancienne proposition. Il ne refait pas
l'arbitrage du mode, ne lit pas les diagnostics ou SQLite.
Le helper EnergyBehavior est une fonction de comportement
testable indépendamment de ROS.

- Topic SocialEvent /qbo_social/energy_behavior (ENERGY_BEHAVIOR_UPDATED,
  source behavior_engine) : état, candidat, causes, recommandation,
  explication française, fraîcheur, disposition.
- Topic BehaviorIntent /qbo_social/energy_proposal : proposition
  non exécutable séparée de /qbo_social/intent_raw ET /qbo_social/intent.
  ENERGY_REQUEST_RECHARGE, ENERGY_OPERATOR_ATTENTION,
  ENERGY_VERIFY_OBSERVATIONS, ENERGY_SAVING_RECOMMENDATION.
  Payload executable=false, observation_only=true, speech_allowed=false,
  action_executed=false. Aucune action enregistrée comme réalisée.
- Réutilisation de la trace existante /qbo_social/decision_trace
  (préfixe OBSERVATION_ONLY, speech_allowed=false), et journal uniquement
  quand l'état du comportement change. Heartbeat du statut, pas
  de spam d'intentions. Les propositions ne sont pas des annonces.
- Une proposition par épisode. Informations insuffisantes :
  grâce par défaut 15 s avant proposition de vérification. Récurrence
  non critique : cooldown par défaut 120 s. Nouvelle alerte critique
  immédiate sans cooldown ; retour à la normale en confirmation
  ne déclenche pas une nouvelle proposition. Charge déclarée :
  surveillance, pas de demande de recharge supplémentaire.
- Pas de demande d'activation de profil automatique. Aucun appel de
  TTS/AIML. Les comportements sociaux historiques ne sont pas réactivés.

Mémoire journalière ~/.local/share/qbo/energy/energy.sqlite3,
session daily, 10 s et transitions, rétention 90 j (B3).
Les bases audit_b3 et audit_c1 restent séparées. La mémoire stocke
les observations qualifiées, pas encore les propositions ; les
traces de décisions/comportements sont disponibles sur ROS et dans
le journal système. Le writer n'est pas une source de données
courantes ; une panne de stockage reste visible et isolée.
Courant batterie, SOC, puissance totale et autonomie non mesurés.

## Validation logicielle

96 tests PASS en développement : 80 précédents, 14 tests behavior
isolés à partir des décisions C1, 2 tests de raccordement avec
doubles ROS/launch (vérification du vrai Behavior Engine, des
endpoints isolés et du launch sûr). Syntaxe Python vérifiée ;
aucun ROS Humble réel ni systemd Qbo n'a été exécuté en développement.
Qualification du package installé et du service requise sur Qbo.
Aucune simulation injectée sur le réseau du robot.

## Mise en service (Qbo, opérateur)

Conserver Qbo immobile, roues dégagées/inhibition et MINIMAL seul.
Depuis la branche feat/sbe-energy-reliability, mettre à jour et
compiler uniquement les deux packages dont les points d'entrée
ont changé. Ne pas redémarrer les services Bringup/interface.
Le test runtime ne crée aucun node de la chaîne SBE ni commande.

    cd ~/qbo_ws
    source /opt/ros/humble/setup.bash
    source ~/qbo_usb_cam_ws/install/setup.bash
    source install/setup.bash
    colcon build --packages-select qbo_social qbo_bringup --symlink-install
    source install/setup.bash
    export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
    ros2 run qbo_social energy_runtime_check --preflight

Installer la première fois le service sans l'activer au boot :

    sudo install -m 0644 ~/qbo_ws/src/qbo_social/systemd/qbo_social_energy.service /etc/systemd/system/qbo_social_energy.service
    sudo systemctl daemon-reload
    sudo systemctl start qbo_social_energy.service
    ros2 run qbo_social energy_runtime_check --seconds 60 --expect-minimal

Attendus : quatre nœuds uniques, endpoints attendus, un seul
abonnement SBE /diagnostics, historique daily actif avec écritures
supplémentaires et session visible sur disque, couverture NORMAL
>=95% (décisions et comportements), aucune proposition pendant le
nominal, zéro intention exécutable ou Action Executor. Le contrôle
reste passif et ne ferme pas la session quotidienne ; le service
reste actif après le test. Le graphe ROS ne prouve pas l'inhibition
physique. Une alerte réelle invalide l'essai nominal, ne pas
provoquer de décharge ni surchauffe.

    systemctl is-active qbo_social_energy qbo_bringup qbo_interface
    journalctl -u qbo_social_energy -n 50 --no-pager

En cas de FAIL, conserver traces ; arrêt uniquement du SBE :

    sudo systemctl stop qbo_social_energy.service

Après résultat réel PASS, décider l'activation boot séparément
(`sudo systemctl enable qbo_social_energy.service`). Ne pas
lancer qbo_system/social.launch.py en parallèle du service.

## Suite

Qualifier le comportement sur alimentation externe réellement
disponible selon la procédure normale validée par l'opérateur,
sans navigation/mise en charge automatique. Puis réintroduire
l'Action Executor avec une liste d'actions autorisées strictement
limitée à l'annonce/interaction énergétique, confirmation
d'exécution séparée, sans pilotage de profils ou moteurs.
La version quotidienne D2 est passive pour les actions mais le
Behavior Engine réel prend déjà des décisions de proposition.
