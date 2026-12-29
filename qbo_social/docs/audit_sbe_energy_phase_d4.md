# D4 — démarrage autonome à la mise sous tension

## Objectif et prérequis

D3 a qualifié le bootstrap sur Qbo, le refus de double lancement, la
priorité STOP/START depuis le web, le suivi NORMAL sur batterie et
CHARGING (déclaration cohérente, chargeur confirmé par opérateur).
La mémoire daily reste indépendante. D4 ne démarre que MINIMAL, en
réutilisant Event Adapter → World Model → System Mode Manager →
Behavior Engine → Action Executor restreint → Bringup Manager.
Aucun nouveau moteur, aucun profil supplémentaire, aucun mouvement,
aucune navigation ou commande réelle de charge/HA. La QBoard3 reste
seule responsable de ses protections matérielles ; en cas de coupure
le redémarrage dépend du bouton physique, selon l'opérateur.

## Autorisation de boot, pas de commande START

- Le manager reste IDLE par défaut. Une option explicite systemd
  `QBO_MINIMAL_BOOTSTRAP_ON_BOOT=1` est apportée par le drop-in versionné
  `qbo_bringup/systemd/qbo_bringup.service.d/10-minimal-bootstrap.conf`.
  Sans installation du drop-in, aucun armement automatique.
- À la première construction du manager (verrou exclusif déjà acquis),
  un claim est créé de façon exclusive et synchronisée, au nom du UUID
  Linux de `/proc/sys/kernel/random/boot_id`, sous
  `~/.local/state/qbo_bringup/boot_claims/`. Même un premier manager
  démarré sans l'option consomme l'opportunité du boot. Un claim existant,
  une identité invalide ou un stockage indisponible ne permettent pas
  d'armement. Les anciens claims restent de petites traces locales.
  Ne jamais supprimer un claim pour forcer un démarrage.
- Si l'option est installée avant le prochain boot, claim acquis et
  launch MINIMAL disponible, le manager arme la porte D3 une seule fois
  pour 180 s monotones. L'armement manuel D3 garde 120 s. Le manager
  n'appelle pas START au boot. Le SBE attend les diagnostics qualifiés
  IDLE puis propose une intention ; seul Action Executor envoie la
  demande spécifique portant l'autorisation. Le manager consomme
  avant de lancer, comme D3. Pas de réarmement automatique sur erreur,
  expiration, redémarrage du manager ou du SBE, ni STOP volontaire.
  Un START/STOP/RESTART manuel annule une autorisation pendante.
- Diagnostic complémentaire : minimal_bootstrap_origin = NONE / BOOT /
  OPERATOR et minimal_bootstrap_boot_policy = ARMED_THIS_BOOT /
  DISABLED_THIS_BOOT / ALREADY_CLAIMED_THIS_BOOT / NOT_ELIGIBLE_THIS_BOOT /
  CLAIM_UNAVAILABLE. Journal manager : `MINIMAL boot admission:` puis
  `MINIMAL bootstrap authorization consumed; one start attempt (origin=BOOT)`.
  Un redémarrage de manager peut perdre la porte en mémoire, mais pas
  l'opportunité déjà consommée pour ce boot.
- Le claim est une protection d'orchestration locale, pas une sécurité
  DDS ou une protection électrique. L'interface conserve le contrôle
  manuel ; elle peut fonctionner sans SBE et sans HA.
- Le contrôle runtime supporte désormais trois attentes explicites :
  `--expect-minimal` (NORMAL batterie), `--expect-charging` (CHARGING
  déclaré) et `--expect-operating` (NORMAL/CHARGING/EXTERNAL_POWER,
  MINIMAL seul et source cohérente). `--wait-ready` permet d'attendre
  jusqu'à 300 secondes. Le contrôle normal est passif ; l'option
  `--arm-minimal` est un armement opérateur séparé, jamais requis au boot.

## Validation logicielle

105 tests Social (8 A3 + 97 tests énergie, dont doubles ROS/launch),
16 tests de porte/claim (6 D3 + 10 D4, concurrence Linux réelle),
34 tests des politiques manager et dépendances avec doubles ROS/messages.
La syntaxe Python est vérifiée. Ces résultats ne qualifient pas un
démarrage systemd/ROS réel sur le robot. Aucun changement de firmware
ou de configuration électrique.

## Installation puis essai réel regroupé

L'opérateur reste présent, roues dégagées/inhibition, alimentation
suffisante (chargeur si nécessaire). Arrêter MINIMAL depuis le web,
vérifier IDLE et absence de profil suivi/erreur, puis stopper les
services SBE et Bringup. Ne pas interrompre un autre profil en cours.
Exécuter depuis le workspace Qbo :

    cd ~/qbo_ws/src
    git pull --ff-only --no-recurse-submodules
    sudo systemctl stop qbo_social_energy.service qbo_bringup.service
    cd ~/qbo_ws
    source /opt/ros/humble/setup.bash
    source ~/qbo_usb_cam_ws/install/setup.bash
    source install/setup.bash
    colcon build --packages-select qbo_bringup qbo_social
    source install/setup.bash

Installer les fichiers, sans démarrer le manager dans le boot courant
après l'activation du drop-in :

    sudo install -m 0644 src/qbo_bringup/systemd/qbo_bringup.service /etc/systemd/system/qbo_bringup.service
    sudo install -D -m 0644 src/qbo_bringup/systemd/qbo_bringup.service.d/10-minimal-bootstrap.conf /etc/systemd/system/qbo_bringup.service.d/10-minimal-bootstrap.conf
    sudo install -m 0644 src/qbo_social/systemd/qbo_social_energy.service /etc/systemd/system/qbo_social_energy.service
    sudo systemctl daemon-reload
    sudo systemctl enable qbo_bringup.service qbo_social_energy.service qbo_interface.service
    systemctl is-enabled qbo_bringup.service qbo_social_energy.service qbo_interface.service
    sudo systemctl reboot

Redémarrage contrôlé Linux (nouveau boot ID, pas de coupure brutale).
Au retour SSH, ne pas lancer MINIMAL manuellement ni armer le checker :

    cd ~/qbo_ws
    source install/setup.bash
    systemctl is-active qbo_bringup.service qbo_social_energy.service qbo_interface.service
    journalctl -b -u qbo_bringup.service --no-pager | grep -E 'MINIMAL boot admission|MINIMAL bootstrap authorization consumed|Profile MINIMAL'
    ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --wait-ready 210

Attendus : ARMED_THIS_BOOT, une consommation origin=BOOT et lancement
MINIMAL, contrôle passif PASS et mémoire daily ouverte. Sur batterie
on peut remplacer --expect-operating par --expect-minimal ; sur
chargeur strictement en charge, --expect-charging.

Dernier essai de reprise manuelle sans réinitialiser Linux, à effectuer
après PASS et rester présent : arrêter MINIMAL depuis le web ; attendre
IDLE et absence de relance. Redémarrer seulement SBE, attendre le
graphe complet ; MINIMAL doit rester arrêté. Si nécessaire pour
qualifier le claim, redémarrer Bringup uniquement lorsqu'il est IDLE,
attendre le graphe complet ; le journal doit montrer
ALREADY_CLAIMED_THIS_BOOT (aucun nouvel armement). Relancer MINIMAL
depuis le web et refaire un contrôle passif nominal. Conserver les
journaux. L'opérateur peut grouper le test de non-relance dans une
seule session.

En cas d'erreur, ne pas réarmer automatiquement. Garder la main via
l'interface. Pour suspendre l'autonomie de boot sans supprimer les
claims, désarmer la porte pendante via la commande documentée dans
[COMMANDES_TERMINAL.md](COMMANDES_TERMINAL.md), retirer uniquement le
drop-in installé, puis daemon-reload. Ne pas redémarrer le manager
pendant un profil actif sans décision explicite.

## Suite énergétique : agir en conséquence

D4 prépare la disponibilité quotidienne des mesures et du SBE. Le
prochain objectif prioritaire est de traiter l'intention réelle de
demande de recharge, déjà produite dans les scénarios LOW_BATTERY,
et les alertes critiques. Qbo doit comprendre qu'une batterie faible
non rechargée peut entraîner son arrêt, demander une intervention
avant la protection matérielle, distinguer demande/annonce/charge
déclarée, et éviter les répétitions. Examiner la chaîne AIML V2/TTS
et l'Action Executor avec liste d'actions autorisées et confirmation.
Ne pas inventer SOC ou durée restante, ne pas décharger volontairement
la batterie, ne pas déclencher charge automatique ni déplacement.
D4 ne prétend pas que Qbo parle déjà ou garantit la prévention de la
coupure : la demande n'est encore qu'une proposition énergétique.

## Résultat Qbo — démarrage réel D4 (PASS)

29 décembre 2026, reboot contrôlé sur batterie, opérateur présent.
Journal local (CET) : 13:50:41 ARMED_THIS_BOOT, 13:50:52 un seul
bootstrap consommé origin=BOOT, 13:50:53 lancement MINIMAL confirmé.
L'opérateur constate MINIMAL dans le web, sans commande manuelle.
Contrôle passif 12:52:11 UTC : 122/122 décisions et 122/122
comportements NORMAL en 60 s ; aucune proposition, aucun bootstrap
supplémentaire, aucun intent générique ; historique daily ouvert,
17 échantillons dont 14 VDD_IN valides, 6,8/7,9286/11,5 W
(min/moyenne d'échantillons/max), profils vide puis MINIMAL, aucune
donnée inventée ni perte d'écriture. RESULT PASS.
La non-relance après STOP a été qualifiée D3 ; le cas de redémarrage
des services dans le même boot D4 est couvert par tests isolés, à
confirmer en réel séparément. D4 a qualifié le boot Linux sur Qbo.
D5 est autorisée : l'opérateur choisit VOICE_OUTPUT toujours disponible
après MINIMAL, puis souhaite réintégrer écoute et AIML progressivement.
