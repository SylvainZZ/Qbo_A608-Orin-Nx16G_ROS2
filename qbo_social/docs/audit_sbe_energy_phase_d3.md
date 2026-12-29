# D3 — MINIMAL : démarrage SBE autorisé et reprise manuelle

## Référence réelle D2, 29 décembre 2026

Le contrôle installé D2 a validé les quatre nœuds, leurs endpoints et les
heartbeats du World Model, du System Mode Manager et du Behavior Engine.
Il a échoué avant la fenêtre nominale, faute de MINIMAL. Le journal Bringup
confirme le STOP demandé à 11:45:16 (heure locale) et l'arrêt propre des
quatre processus MINIMAL à 11:45:17. Ensuite, seuls des STATUS sont reçus,
sans START. Le verrou web D2 refusait toute mutation en présence du SBE ;
le délai de disparition/découverte DDS peut également expliquer un refus
transitoire. Le journal ne montre pas d'échec de démarrage. La qualification
nominale D2 sur le package installé n'est donc pas acquise.

## Chaîne réelle D3

- Bringup reste le seul propriétaire des processus, des dépendances et du
  verrou manager. Il accepte une demande ARM_MINIMAL_BOOTSTRAP uniquement
  quand aucun profil n'est suivi. Autorisation temporaire de 120 s monotones,
  identifiant unique, jamais armée après redémarrage manager.
- Event Adapter et World Model transportent le diagnostic manager existant
  (un abonnement SBE à /diagnostics). Le System Mode Manager qualifie
  le contexte IDLE (profils actifs, suivis, en erreur tous vides, diagnostic
  OK, MINIMAL disponible, NAVIGATION désactivé). Il n'invente aucune
  observation batterie avant le démarrage des contrôleurs.
- Le vrai Behavior Engine propose BOOTSTRAP_MINIMAL une fois par identifiant
  sur /qbo_social/bootstrap_intent, si un unique exécuteur attendu est
  découvert. L'intention énergétique reste séparée et non exécutable.
- Le vrai Action Executor est lancé avec energy_bootstrap_only=true :
  seul client /qbo_bringup/manage_profile, seul abonnement bootstrap.
  Aucun client historique TTS, suivi, navigation, affichage, HA. Il envoie
  BOOTSTRAP_MINIMAL:<id>, jamais de START/STOP/RESTART générique, et publie
  REQUESTED puis LAUNCH_CONFIRMED, REFUSED_OR_FAILED, REFUSED ou INDETERMINATE
  sur /qbo_social/bootstrap_result. Délai de réponse 20 s sans réessai.
  Confirmation du lancement par le manager ne prouve pas la disponibilité
  matérielle ; hardware_ready est null. La décision énergétique est
  indépendante et nécessite les diagnostics qualifiés.
- La porte manager consomme l'autorisation **avant** de lancer un processus.
  Une erreur ne provoque aucun réessai. Un START, STOP ou RESTART manuel
  annule une autorisation encore en attente ; STATUS ne l'annule pas.
  Un STOP manuel après le bootstrap ne provoque aucun redémarrage automatique.
  Les demandes sont sérialisées par le manager. La navigation reste désactivée.
- L'interface accepte le graphe exact D2 passif ou D3 restreint ainsi que
  l'absence de SBE, tout en refusant les graphes partiels, dupliqués,
  les endpoints inattendus et les clients non qualifiés. L'authentification,
  la confirmation, les diagnostics, le marqueur d'incertitude et les
  règles manager restent inchangés. Le graphe DDS n'est pas une
  authentification, ni une preuve physique de sécurité.
- Pas de réduction automatique de profil, déplacement, recharge, commande
  HA ni parole. L'armement explicite de qualification ne constitue pas
  encore une stratégie d'armement automatique au boot.

## Validation logicielle (hors robot)

100 tests qbo_social (8 A3 + 92 énergie, dont doubles ROS/launch),
6 tests porte, 22 tests de politique manager exécutés sur code réel avec
doubles ROS/messages, 10 tests interlock interface ; PASS. Les tests de
politique réels sur Qbo et la qualification DDS/systemd/HTTPS restent à
faire. Aucune action sur le robot depuis l'environnement de développement.

## Mise en service, opérateur présent

Qbo immobile, roues dégagées/inhibition. Vérifier le Bringup IDLE, sans
profil suivi, avant arrêt/redémarrage des services. Si MINIMAL est déjà
actif ne pas l'arrêter uniquement pour ce test : faire d'abord le contrôle
passif et reporter l'essai de bootstrap. Aucun essai de décharge profonde.

    cd ~/qbo_ws/src
    git pull --ff-only --no-recurse-submodules
    (cd qbo_social && python3 -B test/test_probe_energy_a3.py && python3 -B -m unittest discover -s test -p 'test_energy*.py')
    (cd qbo_bringup && python3 -B test/test_minimal_bootstrap.py && python3 -B -m unittest discover -s test -p 'test_manager_process_policy.py')
    (cd qbo_interface && python3 -B test/test_sbe_interlock.py)

Une fois IDLE confirmé :

    sudo systemctl stop qbo_social_energy.service qbo_bringup.service
    cd ~/qbo_ws
    source /opt/ros/humble/setup.bash
    source ~/qbo_usb_cam_ws/install/setup.bash
    source install/setup.bash
    colcon build --packages-select qbo_bringup qbo_social qbo_interface
    source install/setup.bash
    sudo install -m 0644 src/qbo_social/systemd/qbo_social_energy.service /etc/systemd/system/qbo_social_energy.service
    sudo systemctl daemon-reload
    sudo systemctl start qbo_bringup.service
    sudo systemctl restart qbo_interface.service
    sudo systemctl start qbo_social_energy.service

Attendre la découverte du graphe complet (5 nœuds SBE et 2 indépendants).
Robot sur batterie, MINIMAL absent, opérateur prêt, demande explicite :

    ros2 run qbo_social energy_runtime_check --arm-minimal --seconds 60 --expect-minimal

Ce mode arme uniquement : aucune commande START directe du vérificateur.
Attente découverte/heartbeats jusqu'à 60 s puis autorisation ; fenêtre
jusqu'à 145 s pour consommation/lancement et stabilisation du mode, puis
60 s d'observation nominale. L'essai exige une seule intention, un seul
retour LAUNCH_CONFIRMED, aucune répétition, mode NORMAL >=95 %, mémoire
daily sans perte et mesures réelles.

Si MINIMAL est déjà actif, le mode suivant est uniquement passif :

    ros2 run qbo_social energy_runtime_check --seconds 60 --expect-minimal

Après un FAIL ou une interruption, ne pas réarmer automatiquement.
Si nécessaire annuler une autorisation encore pendante (ne stoppe pas
un profil déjà démarré) :

    ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'DISARM_MINIMAL_BOOTSTRAP', target_nodes: []}"

Relever le journal des deux services et l'état de l'interface.
Pour qualifier le contrôle manuel avec D3, vérifier STATUS web, puis
effectuer STOP MINIMAL en présence de l'opérateur (seulement après fin
du nominal). Consulter l'absence de relance et redémarrer manuellement
MINIMAL via l'interface. Respecter les confirmations. Si un marqueur
d'incertitude existe, réconcilier via la procédure web validée, ne pas
supprimer le marqueur. L'armement au boot ne sera décidé qu'après
qualification réelle de ce cycle.

## Résultat réel D3 — bootstrap autorisé (PASS, premier essai)

Retour opérateur du 29 décembre 2026 à 11:19:25 UTC sur Qbo, batterie,
packages compilés sans symlink-install et trois services actifs.
Version qualifiée : 222c3ad. Commande :

    ros2 run qbo_social energy_runtime_check --arm-minimal --seconds 60 --expect-minimal

- Les cinq nœuds installés et endpoints de l'exécuteur restreint sont
  conformes ; heartbeats World Model, manager décisionnel et Behavior Engine
  présents ; un unique Bringup Manager disponible.
- Autorisation à usage unique acceptée (120 s), puis une intention autonome
  et un retour REQUESTED suivi de LAUNCH_CONFIRMED. Le vérificateur n'a
  envoyé aucun START direct. Le lancement est confirmé mais ce retour ne
  constitue pas, à lui seul, une qualification matérielle.
- Fenêtre nominale de 60 s : 121 décisions NORMAL sur 121 et 122
  comportements NORMAL sur 122, aucun avertissement/proposition énergétique,
  aucune intention générique exécutable, aucune répétition de bootstrap.
  Contrats passifs de décision et de comportement conservés.
- Historique daily actif, même session, aucune perte et écritures en
  progression ; 16 enregistrements dont 9 échantillons Jetson valides,
  5 transitions, 10 intervalles et 1 initial. Ensembles de profils observés :
  vide et MINIMAL. Aucun échantillon inventé, session ouverte lisible sur disque.
  VDD_IN Jetson min/moyenne d'échantillons/max : 6,8 / 7,1778 / 9,1 W.
  La moyenne n'est pas pondérée dans le temps ; pas de Wh de démarrage,
  puissance totale, SOC ou autonomie résiduelle déduits.
- RESULT PASS. Le SBE reste installé et actif à la fin du contrôle.

Restent à qualifier ensemble : reprise manuelle via HTTPS (STATUS, STOP,
absence de relance et START), puis autorisation automatique au démarrage
à froid avec politique de non-relance après STOP manuel. Ne pas confondre
l'armement explicite déjà validé et le démarrage automatique permanent.
Pas de modification comportementale ni de fusion dans main à ce stade.

## Résultats réels D3 — priorité manuelle web (29 décembre 2026)

- Première situation : MINIMAL lancé depuis l'interface. L'armement
  explicite par le vérificateur a été refusé avec « Bringup accepted the
  one-shot authorization: FAIL ». Résultat nominal FAIL attendu : il ne
  faut ni démarrer une seconde fois MINIMAL ni autoriser un bootstrap
  quand un profil est suivi.
- Deuxième situation à 11:40 UTC : départ IDLE, armement accepté, une
  intention de bootstrap et LAUNCH_CONFIRMED. STOP volontaire de MINIMAL
  depuis le web pendant la qualification, avec le SBE actif.
  Le vérificateur nominal a échoué avant sa fenêtre d'observation,
  conformément à l'interruption volontaire. La dernière décision et le
  dernier comportement sont INSUFFICIENT_INFORMATION, avec données
  batterie, puissance et températures indisponibles (null),
  active_profiles vide, autorisation CONSUMED et ready=false.
  Aucun nouvel armement ni relance autonome n'est observé dans ce retour.
- Conclusion : refus du double démarrage, priorité STOP manuel et
  invalidation des observations après arrêt confirmés sur Qbo. Le
  résultat nominal D3 précédemment PASS reste distinct de ces deux
  essais volontairement non nominaux. Le message générique du
  vérificateur sur une autorisation possiblement restante ne signifie
  pas qu'elle est encore armée : la dernière observation la montre
  CONSUMED pour le second essai.
- Dernière confirmation à demander : possibilité de START MINIMAL
  manuellement après retour IDLE, SBE toujours actif. Si le bouton
  demeure bloqué après actualisation des diagnostics, relever le motif
  web exact (ne pas contourner le verrou). Ensuite contrôle passif
  nominal sans --arm-minimal. Aucun changement de code dans ce relevé.

## D3 — reprise manuelle et charge déclarée, validation complémentaire

Le 29 décembre 2026 à 12:29 UTC, l'opérateur a démarré MINIMAL depuis
l'interface, le SBE restant actif. Le contrôle `--expect-minimal`
(attend NORMAL sur batterie) a donné FAIL avant sa fenêtre parce que
Qbo était réellement branché au chargeur. Diagnostics cohérents :
13,24 V, External Power=true, Power PC=true, Power Qboard=true,
Charge Mode=1, Status=15, VDD_IN 6,9 W, TJ 56,2 °C, MINIMAL seul.
Décision CHARGING, recommandation MONITOR_DECLARED_CHARGE, aucune
contradiction, aucun courant batterie mesuré ; l'opérateur confirme
le chargeur branché.

À 12:33 UTC, le contrôle passif sans attente de mode a donné PASS
sur 60 s : 121 décisions CHARGING et 121 comportements CHARGING,
aucune proposition, aucun bootstrap ni intention générique, mémoire
daily sans perte. 458 échantillons dont 153 puissances Jetson valides,
min/moyenne d'échantillons/max 6,8/6,9654/10,0 W. La session était
toujours ouverte. Aucun courant/SOC/autonomie inventé.

La reprise manuelle après STOP est donc confirmée par l'opérateur
(START MINIMAL depuis le web avec SBE actif), en complément du STOP
et du refus de double démarrage précédents. D3 est validée sur ces
scénarios réels. D4 peut être préparée ; aucune charge automatique
ni annonce vocale n'a été exécutée.
