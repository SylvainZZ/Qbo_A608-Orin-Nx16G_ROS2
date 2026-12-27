# qbo_bringup — intégration systemd

**État au 27 décembre 2026 : phase 4, unités candidates à qualifier sur Qbo.**
Le démarrage/arrêt manuel du Bringup et le pilotage des cinq profils via
l'interface HTTPS sont déjà qualifiés. Aucun démarrage automatique matériel,
aucune activation systemd ni validation à froid n'est revendiquée à ce stade.
Voir [README.md](README.md), [AUDIT.md](AUDIT.md) et
[la documentation qbo_interface](../qbo_interface/README.md).

## Inventaire réel et architecture validée

Le 27 décembre, l'opérateur confirme les anciennes unités
`qbo_bringup.service` et `qbo_bringup.timer` **disabled / inactive** ;
jtop est actif. Le service historique utilise qbo-v2, HOME, le workspace,
DISPLAY=:0.0, les dépendances fortes réseau et jtop et un journal
temporaire ; WantedBy=none. Le timer déclenche le service après 20 s.
L'inventaire du 26 décembre avait relevé KillMode=control-group,
KillSignal=SIGTERM et TimeoutStopSec=90 s ; ces paramètres historiques
ne sont pas les valeurs retenues. Les anciens exemples sont conservés
mais signalés obsolètes dans [docs/archive/README.md](docs/archive/README.md).

Le compte qbo-v2 a UID/GID 1000, groupes audio, dialout, video, render,
i2c, gpio, jtop notamment. RuntimePath=/run/user/1000, Linger=no.
PulseAudio 15.99.1 et son socket utilisateur sont actifs, ainsi que
pipewire.service. Serveur réel PulseAudio natif
`/run/user/1000/pulse/native` ; sortie analogique platform-sound,
entrée USB ReSpeaker XVF3800. Ces observations avec session utilisateur
active ne prouvent pas encore le fonctionnement sans session graphique.

Deux unités système versionnées, à copier explicitement (non installées
ou activées par Colcon) :

- [systemd/qbo_bringup.service](systemd/qbo_bringup.service) : lance
  uniquement `qbo_startup.launch.py` ; manager initialement IDLE 0/5,
  sans profil, sans SBE. Dépendance faible au gestionnaire utilisateur
  UID 1000 ; ordre après celui-ci et jtop si présent, pas de Requires
  réseau, jtop, audio ou DISPLAY. PulseAudio utilise le runtime du
  même utilisateur, sans changement de backend ni du pilote.
- [qbo_interface.service](../qbo_interface/systemd/qbo_interface.service) :
  lance uniquement `qbo_interface.launch.py`. Attente réseau pour
  l'adresse HTTPS précise déjà configurée ; ordre après Bringup si les
  deux sont démarrés ensemble (arrêt inverse), **aucune dépendance
  Requires/Wants/BindsTo au Bringup**. Accessible sans manager ; si
  l'adresse configurée n'est pas encore présente, le serveur réessaie
  via systemd, sans ouvrir de listener wildcard.
- Pas de timer ; les deux unités seront attachées à multi-user.target
  après qualification. Le SBE (`qbo_system.launch.py`) n'est pas prévu
  au boot. Aucun profil restauré ou démarré par systemd. Les demandes
  manuelles restent exclusivement du ressort de l'opérateur et du manager.

Même compte et mêmes overlays (Humble, qbo_usb_cam_ws, qbo_ws) que les
essais manuels ; HOME explicite, ROS_DOMAIN_ID=0 / ROS_LOCALHOST_ONLY=0
(domaine nominal, pas le domaine synthétique 77). Le mode LAN et les
secrets existants restent dans le HOME privé et ne sont ni recréés ni lus
dans les unités. Pas de modification pare-feu, firmware, contrôleurs,
SBE ou API ROS. Ne pas lancer des copies manuelles de ces deux nodes
lorsque systemd les gère. Les modèles sont spécifiques à Qbo et UID 1000.

Le bash utilise exec et `ros2 launch --noninteractive` (option vérifiée
dans ros2launch Humble), nécessaire pour que le launch transmette le
SIGINT à son enfant sans terminal. KillMode=mixed envoie SIGINT au
processus principal plutôt que simultanément à tout le cgroup.
Le launch du manager comporte déjà sigterm_timeout=100 s et
sigkill_timeout=10 s pour la supervision des cinq profils ; systemd
accorde 120 s. L'interface dispose de 30 s. Le nettoyage final du cgroup
constitue un filet de sécurité, pas une preuve d'arrêt ordonné ; vérifier
les journaux. Restart=always après 10 s couvre aussi un launch qui sort
sans erreur après perte du node ; un stop explicite ne redémarre pas
l'unité. Après redémarrage du manager, retour IDLE, pas de relance de
profils. En cas de perte d'une réponse de commande, le verrou durable
de l'interface et sa procédure de réconciliation restent applicables.

Sources de comportement : [ros2launch Humble](https://github.com/ros2/launch_ros/blob/humble/ros2launch/ros2launch/command/launch.py),
[ExecuteLocal Humble](https://github.com/ros2/launch/blob/humble/launch/launch/actions/execute_local.py),
[systemd.kill](https://manpages.ubuntu.com/manpages/jammy/man5/systemd.kill.5.html),
[loginctl Jammy](https://manpages.ubuntu.com/manpages/jammy/man1/loginctl.1.html).

## Installation locale (sans activation au boot)

Condition : profils arrêtés, SBE arrêté, arrêter les anciens launchs
manuels par Ctrl+C, aucun node applicatif résiduel, port 8080 libre.
Ne pas tuer arbitrairement un processus si une de ces conditions échoue.
Ne pas provoquer de coupure QBoard3/Jetson.

```bash
cd ~/qbo_ws/src
git status --short
git pull --ff-only origin feat/interface-independence
git log -1 --oneline
source /opt/ros/humble/setup.bash
source ~/qbo_usb_cam_ws/install/setup.bash
source ~/qbo_ws/install/setup.bash
unset ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
ros2 node list --no-daemon --spin-time 5
ss -ltnp | grep ':8080' || true
```

Pas de recompilation : seulement modèles d'unités et documentation
depuis le commit 3B qualifié ; l'installation ROS existante doit être
celle déjà qualifiée. Si la compilation n'est pas à jour, la faire
classiquement avant la suite. Conserver les modifications locales.

Une fois le graphe vide et le port libre, sauvegarder les unités
historiques en dehors du dépôt (noter le chemin affiché) :

```bash
cd ~/qbo_ws/src
backup=$(sudo mktemp -d /var/backups/qbo-systemd-XXXXXX)
sudo cp -a /etc/systemd/system/qbo_bringup.service /etc/systemd/system/qbo_bringup.timer "$backup/"
echo "Sauvegarde : $backup"
sudo install -m 0644 qbo_bringup/systemd/qbo_bringup.service /etc/systemd/system/qbo_bringup.service
sudo install -m 0644 qbo_interface/systemd/qbo_interface.service /etc/systemd/system/qbo_interface.service
sudo systemd-analyze verify /etc/systemd/system/qbo_bringup.service /etc/systemd/system/qbo_interface.service
```

Si verify renvoie une erreur, s'arrêter là. Sinon :

```bash
sudo systemctl daemon-reload
sudo systemctl disable qbo_bringup.timer
systemctl --user is-enabled pulseaudio.socket
sudo loginctl enable-linger qbo-v2
systemctl --user enable --now pulseaudio.socket
loginctl show-user qbo-v2 -p Linger -p RuntimePath
systemctl is-enabled qbo_bringup.service qbo_interface.service qbo_bringup.timer
```

Noter l'état précédent de pulseaudio.socket pour le retour arrière.
Linger permet au gestionnaire utilisateur et au socket PulseAudio de
vivre sans session graphique ; l'appartenance au groupe audio est
existante. Ces commandes ne démarrent pas les profils, mais modifient
la persistance du gestionnaire utilisateur. Attendu Linger=yes,
les deux services Qbo et le timer toujours disabled. Si l'audio ou la
validation d'unité échoue, ne pas passer à l'activation.

## Qualification groupée sur Qbo (services encore disabled)

1. `sudo systemctl start qbo_interface.service` ; ouvrir l'URL HTTPS
   habituelle, connexion par mot de passe, manager absent, pas de
   commande de profil disponible.
2. `sudo systemctl start qbo_bringup.service` ; laisser l'interface
   ouverte. Attendre IDLE 0/5 et service découvert. Le graphe ne doit
   contenir que qbo_interface_web et qbo_bringup_manager. Exécuter
   `python3 ~/qbo_ws/src/qbo_interface/scripts/probe_phase3b2.py`
   (sans --exercise : 22 contrôles, aucune mutation valide ;
   le probe révoque la session navigateur). Reconnexion dans le navigateur.
3. Essai réel groupé, seulement Qbo sur support stable, roues dégagées,
   zone libre, SBE arrêté, aucun autre opérateur ni follower, opérateur
   présent. Depuis l'interface, demander START des cinq profils
   MINIMAL, VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE, VISION,
   attendre chaque réponse et diagnostic RUNNING. Observer les
   diagnostics et le graphe ROS ; vérifier l'audio avec `pactl list
   short sources`, `pactl list short sinks`, `pactl list short
   source-outputs` et les logs Listen/TTS ; présence du launch ou
   des périphériques ne prouve pas une transcription/parole effective.
   Ne pas lancer de mouvement ou de follower. En cas de refus, ne
   pas enchaîner aveuglément ; examiner le manager.
4. Si les cinq profils sont suivis RUNNING, garder les conditions
   physiques précédentes et l'interface ouverte. Arrêter **seulement**
   le service manager avec `time sudo systemctl stop qbo_bringup.service`.
   Vérifier dans le journal que les dépendants sont arrêtés avant
   MINIMAL, pas d'escalade forcée ni de résidu, interface toujours
   accessible (le manager devient indisponible). Ne pas interrompre
   un arrêt normal avec kill ou une coupure d'alimentation.

```bash
ros2 node list --no-daemon --spin-time 5
systemctl is-active qbo_bringup.service qbo_interface.service
sudo journalctl -u qbo_bringup.service -b --no-pager -n 150
pgrep -af 'qbo_bringup_manager|ros2 launch qbo_bringup|qbo_interface_web' || true
```

Attendu manager inactive, interface active, seul node interface,
journal All profiles stopped, MINIMAL dernier, pas de processus
launch/profil résiduel. Examiner les journaux du cgroup, ne pas assimiler
la seule disparition DDS à la preuve de nettoyage.

5. `sudo systemctl start qbo_bringup.service` ; retour IDLE 0/5
   et service redécouvert, sans profil restauré. Ensuite
   `sudo systemctl restart qbo_interface.service`, reconnecter le
   navigateur (session précédente révoquée) ; manager inchangé IDLE.
   Vérifier le port HTTPS, les deux nodes et les journaux :

```bash
systemctl is-active qbo_bringup.service qbo_interface.service
systemctl is-enabled qbo_bringup.service qbo_interface.service qbo_bringup.timer
ros2 node list --no-daemon --spin-time 5
ss -ltnp | grep ':8080'
sudo journalctl -u qbo_bringup.service -u qbo_interface.service -b --no-pager -n 120
```

Le retour doit contenir les sorties réelles, les temps de stop et
éventuels WARN/ERROR (aucun secret). Qualification manuelle à confirmer
avant enable ; journal et graphe ne sont pas un test de la chaîne
audio complète. Ne pas exécuter de reboot si un profil reste actif
ou en état incertain.

## Activation et qualification après accord sur les résultats

Seulement après validation des étapes précédentes, manager IDLE,
SBE arrêté, aucun profil actif :

```bash
sudo systemctl enable qbo_bringup.service qbo_interface.service
systemctl is-enabled qbo_bringup.service qbo_interface.service qbo_bringup.timer
```

Les deux enabled, timer disabled. Redémarrage Linux contrôlé seulement
avec accord et alimentation stable (pas de coupure physique improvisée
ni modification QBoard3). Vérifier depuis un navigateur avant lancement
manuel de ROS : HTTPS accessible, IDLE 0/5, aucun SBE. Puis SSH :
`systemctl is-active`, `ros2 node list --no-daemon --spin-time 5`,
`loginctl list-sessions`, `loginctl show-user qbo-v2 -p Linger -p RuntimePath`,
`pactl info`, `journalctl -b -u qbo_bringup.service -u qbo_interface.service`.
Le probe HTTPS sans --exercise doit réussir 22/22. Un boot Linux
contrôlé n'est pas une qualification de coupure physique ni de QBoard3.
Si une session graphique est auto-ouverte, ne pas déclarer la
qualification audio sans session graphique ; vérifier ultérieurement
si nécessaire. La persistance des journaux entre boots reste à vérifier
(`journalctl --list-boots` ; journald n'est pas reconfiguré ici).

## Retour arrière

Profils IDLE, SBE arrêté ; arrêter les nouveaux services proprement,
désactiver les deux et le timer. Restaurer les deux fichiers historiques
depuis le répertoire de sauvegarde (remplacer CHEMIN_SAUVEGARDE par le
chemin réellement noté) ; retirer uniquement la nouvelle unité web.

```bash
sudo systemctl disable --now qbo_interface.service qbo_bringup.service
sudo systemctl disable --now qbo_bringup.timer
sudo cp -a CHEMIN_SAUVEGARDE/qbo_bringup.service CHEMIN_SAUVEGARDE/qbo_bringup.timer /etc/systemd/system/
sudo rm /etc/systemd/system/qbo_interface.service
sudo systemctl daemon-reload
sudo loginctl disable-linger qbo-v2
```

Si pulseaudio.socket était auparavant disabled et a été activé pour
cette phase, le désactiver sans --now (`systemctl --user disable
pulseaudio.socket`) ; ne pas couper une session audio en cours.
Conserver secrets, certificats et marqueur de commande incertaine.
Les anciennes unités restent désactivées. Retour au lancement ROS
manuel documenté, sans timer ni activation du SBE.

## Vérifications avant qualification

Vérification statique hors robot : les deux unités passent
systemd-analyze verify (systemd 257) et bash -n des ExecStart ;
assertions de chemins/ordre des overlays, signaux, modes de kill,
domaine ROS, compte, launchs et absence de dépendance forte.
Ce banc ne dispose ni de ROS Humble ni de Qbo : exécution des services,
audio sans session graphique, arrêt ordonné sous systemd et démarrage
à froid restent à qualifier sur Qbo. Aucun résultat matériel n'est
déduit de la validation statique.
