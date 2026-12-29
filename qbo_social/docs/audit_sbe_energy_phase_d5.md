# D5 — Qbo demande sa recharge

## Périmètre et choix

D4 boot réel PASS. L'opérateur choisit VOICE_OUTPUT disponible après
MINIMAL, plutôt que de devoir lancer la voix à l'apparition de l'alerte.
Le chemin critique ne dépend ni de VOICE_INPUT, AIML, Home Assistant ni
du réseau. L'écoute et AIML V2 restent pour la prochaine phase, afin
d'intégrer les interactions naturelles sans masquer la demande urgente
en cas d'indisponibilité d'un profil. Pico TTS et l'animation de bouche
existants sont réutilisés ; aucun mouvement tête/base, navigation,
commande de charge, nouveau seuil matériel ni arrêt automatique.

## Profils au boot

- D4 autorise MINIMAL une seule fois par boot Linux. Avec le drop-in
  `20-energy-voice-output.conf`, le même premier manager autorise une
  porte dépendante VOICE_OUTPUT pour 300 s. Aucun autre profil autorisé.
  La porte n'est qualifiée READY qu'avec MINIMAL seul RUNNING, aucun
  profil en erreur, suivi cohérent, navigation désactivée. Le Behavior
  Engine envoie BOOTSTRAP_PROFILE avec identifiant, l'Action Executor
  appelle ManageProfile (BOOTSTRAP_PROFILE:<id>), le manager consomme
  avant de lancer, après vérification native de la dépendance.
- START/STOP/RESTART manuel annule les portes pendantes. Aucun
  réarmement après STOP, erreur ou redémarrage de service. Si le
  manager redémarre dans le même boot, aucune nouvelle autorisation.
  VOICE_OUTPUT reste actif après lancement, jusqu'à STOP opérateur ;
  coût énergétique à qualifier plus tard. Pour arrêter MINIMAL,
  arrêter d'abord VOICE_OUTPUT (dépendances manager préservées).
- Le web accepte uniquement la topologie D5 qualifiée en complément
  de D2/D4 : les cinq nœuds, deux topics d'annonce, deux abonnements
  complémentaires de l'exécuteur, exactement Bringup et TTS comme
  clients de l'exécuteur. Aucun intent générique ni client moteur.

## Mesurer, analyser, agir

Les diagnostics et règles énergétiques existants ne sont pas modifiés.
Le SBE conserve ses propositions passives, et produit séparément une
intention d'annonce, sans texte arbitraire, sur
`/qbo_social/energy_announcement_intent`. L'exécuteur n'accepte que
les types/identifiants/horodatages qualifiés, un unique Behavior Engine,
une décision actuelle fraîche et un profil voix effectivement actif.
Les phrases locales sont fixes (pas de génération AIML à ce stade).

- LOW_BATTERY avec BATTERY_CONTROLLER_LOW, source BATTERY et
  REQUEST_RECHARGE : « Ma batterie est faible. Peux-tu me brancher sur
  mon chargeur ? Sans recharge, je risque de m'arrêter. »
- CRITICAL avec BATTERY_CONTROLLER_EMPTY : « Mon contrôleur signale
  une batterie critique. Je risque de m'arrêter. Vérifie mon alimentation,
  s'il te plaît. » Cette alerte n'est pas une prédiction de temps restant.
- CRITICAL thermique : phrase distincte demandant une intervention,
  pas une demande de recharge.
- Charge déclarée (même tension basse avec charge cohérente), NORMAL
  et EXTERNAL_POWER : pas de nouvelle demande de recharge. La charge
  déclarée n'est pas un courant mesuré. Les contradictions et informations
  insuffisantes restent visibles; pas d'annonce automatique répétée.

Une demande est proposée par épisode, escalade critique indépendante.
Si la voix n'est pas encore active, l'intention attend la disponibilité
du profil tant que l'état reste qualifié. Après émission, l'exécuteur
attend brièvement TTS et une décision à jour (30 s pour une requête
seule). Si charge ou état incompatible apparaît avant l'envoi, annule.
Une parole déjà confiée à Pico n'est pas rétractable par cette couche ;
une seule future TTS en cours, prochaine alerte prioritaire si besoin.
Délai de réponse 125 s, pas de réessai après timeout/refus/erreur.
Ledger local SQLite `~/.local/state/qbo_social/energy_speech.sqlite3`
enregistre avant l'appel la tentative par boot et type, 120 s de
cooldown même après redémarrage SBE, critique distinct de faible.
Le ledger n'est pas la mémoire des mesures; un échec du stockage
empêche les répétitions non maîtrisées, le résultat est signalé.
La non-répétition en épisode stable demeure dans EnergyBehavior. Une
annonce perdue n'est pas réessayée automatiquement; une nouvelle
situation ou escalade peut déclencher une nouvelle proposition.

Résultats sur `/qbo_social/energy_announcement_result` : REQUESTED,
TTS_CONFIRMED (réponse success du service), TTS_FAILED, CANCELED,
EXPIRED, REFUSED, SUPPRESSED, INDETERMINATE. Chaque résultat est journalisé.
Pico est configuré block_on_call=true ; sa réponse positive indique
le résultat déclaré par TTS, pas que l'opérateur a effectivement entendu.
audible_confirmed reste null. Les décisions et propositions énergétiques
restent distinctes de l'action et de la charge externe.

## Validation logicielle

115 tests Social (8 A3 + 107 énergie dont doubles ROS/launch),
16 tests de porte/claim, 37 tests politiques manager et dépendances
avec doubles ROS/messages, 11 tests interface : 179 PASS. Les replays
isolés couvrent faible, critique, thermique, charge, absence de données,
anti-répétition persistante, ordre profils, refus manuel et annulation
avant TTS en cas de recharge. Le vrai code BehaviorEngine → ActionExecutor
→ client TTS est exercé avec doubles ROS. Ce n'est pas une preuve de
démarrage, d'audibilité ni de charge physique sur Qbo.

## Installation réelle — opérateur présent

Robot immobile, roues dégagées/inhibition et alimentation suffisante.
Ne jamais provoquer décharge ou surchauffe pour tester une règle.
Arrêter MINIMAL via web (si d'autres profils sont actifs, les arrêter
d'abord); vérifier IDLE, puis arrêter les services concernés.

    cd ~/qbo_ws/src
    git pull --ff-only --no-recurse-submodules
    sudo systemctl stop qbo_social_energy.service qbo_bringup.service qbo_interface.service
    cd ~/qbo_ws
    source /opt/ros/humble/setup.bash
    source ~/qbo_usb_cam_ws/install/setup.bash
    source install/setup.bash
    colcon build --packages-select qbo_bringup qbo_social qbo_interface
    source install/setup.bash

Installer seulement si build réussi, préserver le drop-in D4 :

    sudo install -D -m 0644 src/qbo_bringup/systemd/qbo_bringup.service.d/20-energy-voice-output.conf /etc/systemd/system/qbo_bringup.service.d/20-energy-voice-output.conf
    sudo install -m 0644 src/qbo_social/systemd/qbo_social_energy.service /etc/systemd/system/qbo_social_energy.service
    sudo systemctl daemon-reload
    sudo systemctl reboot

Au retour SSH, ne pas démarrer de profil ni armer le checker :

    cd ~/qbo_ws
    source install/setup.bash
    systemctl is-active qbo_bringup qbo_social_energy qbo_interface
    journalctl -b -u qbo_bringup.service --no-pager | grep -E 'boot admission|bootstrap authorization consumed|Profile (MINIMAL|VOICE_OUTPUT)'
    ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --wait-ready 300

Attendus : deux profils exclusivement, une tentative origin=BOOT pour
chacun, MINIMAL avant VOICE_OUTPUT, TTS unique/service annoncé, aucune
parole nominale imprévue. La durée d'attente et la fenêtre nominale
sont séparées, aucun START direct. Contrôler web actif, STOP manuel
VOICE_OUTPUT si nécessaire (pas de relance), START manuel selon besoin.

## Essai audible sans falsifier la batterie

Le service de test de Behavior Engine est désactivé par défaut. Activer
explicitement le paramètre, contrôler le paramètre bloquant Pico et
lancer le vérificateur : la phrase dit clairement qu'il s'agit d'un
essai, pas d'une batterie faible réelle. Une seule demande, en mode
nominal confirmé, voix prête. Désactiver le paramètre ensuite même si
le test échoue :

    ros2 param get /qbo_tts_pico block_on_call
    ros2 param set /qbo_social_behavior_engine energy_announcement_test_enabled true
    ros2 run qbo_social energy_announcement_check
    ros2 param set /qbo_social_behavior_engine energy_announcement_test_enabled false

Attendus : RESULT PASS, REQUESTED puis TTS_CONFIRMED pour un même
announcement_id et TEST uniquement. L'opérateur confirme séparément
avoir entendu la phrase. Un FAIL n'autorise aucun réessai automatique.
Ne pas simuler de diagnostics batterie sur le ROS réel. Les situations
faible/critique sont qualifiées sur code isolé ; une alerte spontanée
réelle sera consignée si elle se produit en exploitation surveillée.
Ne pas attendre une coupure matérielle pour la provoquer.

## Suite

Étendre progressivement le plan de profils autorisés au boot à
VOICE_INPUT et CONVERSATION_ENGINE, revoir les interfaces écoute → SBE
→ AIML V2 → SBE → TTS et les priorités/cooldowns de conversation,
avec mesure de consommation des combinaisons de profils. Les demandes
énergétiques urgentes restent qualifiées et indépendantes de l'AIML.

## Résultat Qbo — D5, démarrage et essai audible (PASS)

29 décembre 2026, robot réel après reboot, sur batterie. Le journal CET
confirme MINIMAL et VOICE_OUTPUT armés à 14:13:11, puis consommation
unique origin=BOOT de MINIMAL à 14:13:22 et de VOICE_OUTPUT à 14:13:24,
dans cet ordre. Les deux profils sont constatés par l'opérateur.
Contrôle passif 13:15:16 UTC sur 60 s :

- 121 décisions NORMAL, 122 comportements NORMAL, 100 % nominal.
- Aucun intent générique, aucune proposition/annonce imprévue ni
  nouvelle demande de bootstrap. Unique Pico TTS et service annoncé.
- Mémoire daily ouverte, sans perte, 22 échantillons dont 19 VDD_IN
  valides ; min/moyenne d'échantillons/max 6,8/7,9947/12,4 W.
  Combinaisons vide, MINIMAL, MINIMAL + VOICE_OUTPUT observées.
  15 intervalles, 6 transitions, 1 initial ; zéro donnée inventée.
  Les chiffres n'isolent pas encore la consommation propre du TTS.
- RESULT PASS.

Première interrogation ROS du paramètre block_on_call : Node not found,
puis node présent, paramètre listé et Boolean True. Découverte momentanée
du graphe/CLI ; pas de défaut TTS durable observé. Test explicitement
autorisé à 13:19:06 UTC : un unique TEST, REQUESTED puis TTS_CONFIRMED
pour le même identifiant ; RESULT PASS. Le paramètre de test a été
remis à false. L'opérateur confirme avoir entendu Qbo. Les états faible
et critique restent qualifiés par rejeu isolé, sans injection de
diagnostics ni décharge réelle.

D5 validée pour le boot vocal, passage de l'intention au TTS et parole
physiquement entendue. L'opérateur souhaite maintenant une interaction
bilatérale avec contexte de question et mémoire locale des échanges :
AIML V2 doit interpréter les réponses et proposer une formulation, tandis
que le SBE conserve l'état du dialogue et l'autorité matérielle.
