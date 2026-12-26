# qbo_bringup — intégration systemd (à qualifier)

**État au 26 décembre 2026 : démarrage manuel.** L'audit technique nominal de qbo_bringup est clôturé ; aucun service/timer systemd n'a été activé ni modifié par l'audit. Cette page ne constitue pas un protocole d'installation ou d'activation. Pour l'utilisation actuelle, suivre [README.md](README.md), et pour l'historique [AUDIT.md](AUDIT.md).

## Installation rencontrée sur Qbo

La phase 1A a constaté les unités `qbo_bringup.service` et `qbo_bringup.timer` présentes, inactives/désactivées. Selon l'opérateur, le démarrage automatique a été désactivé lors des travaux SBE. L'unité historique source Humble et le workspace puis lance `qbo_startup.launch.py`. Elle utilise le compte qbo-v2, HOME=/home/qbo-v2, WorkingDirectory=/home/qbo-v2/qbo_ws, Restart=on-failure, RestartSec=10 s, KillMode=control-group, KillSignal=SIGTERM, TimeoutStopSec=90 s, StartLimitIntervalSec=0 ; dépendances réseau et jtop. Ce sont les paramètres observés lors de l'inventaire, pas des recommandations validées.

Depuis la consolidation 2C, `qbo_startup.launch.py` lance **uniquement** le manager IDLE. `qbo_system.launch.py` lance explicitement le SBE et peut lui permettre de demander des profils ; il ne démarre plus le manager et n'est pas le mode maintenance. Les deux anciennes stratégies « Social-only » et « Full » ne constituent plus des procédures adaptées.

## Contrôles en lecture seule

```bash
systemctl is-enabled qbo_bringup.service qbo_bringup.timer
systemctl is-active qbo_bringup.service qbo_bringup.timer
systemctl cat qbo_bringup.service qbo_bringup.timer
systemctl list-timers --all | grep qbo
systemctl show qbo_bringup.service -p User -p ExecStart -p WorkingDirectory \
  -p Restart -p KillMode -p KillSignal -p TimeoutStopUSec
journalctl -u qbo_bringup.service --no-pager -n 100
journalctl --list-boots
```

Aucun de ces contrôles n'active de service. Les logs ayant confirmé un journal non persistant lors de la coupure de 3C.4.2, la conservation de journaux entre boots sera à définir et vérifier avec l'opérateur.

## Cible à définir lors du chantier système

1. Un service manager seul, exécuté sous le compte de l'opérateur (non root), avec environnement ROS/overlays, HOME/état du verrou, périphériques et session utilisateur explicitement vérifiés. Au boot, manager IDLE : aucun profil matériel ni mouvement sans décision autorisée.
2. Interface web indépendante, capable de superviser et demander des profils directement via ManageProfile ; accès authentifié et commandes autorisées, pas d'exposition publique. Sa réalisation reste hors de cet audit.
3. SBE lancé distinctement seulement après autorisation. Ne pas dupliquer la gestion des processus ou les règles de reprise au niveau du service système.
4. Vérifier la disponibilité de l'overlay usb_cam, droits USB, modèles et venv (qbo-v2), audio PulseAudio/PipeWire sans session graphique. Ne pas imposer DISPLAY/réseau/jtop par habitude ; retenir seulement des dépendances nécessaires, et mesurer leur effet.
5. Décider ensemble de la stratégie de restart du manager et du système (pas de reprise autonome de profils sur redémarrage du manager). Tester les signaux et l'ordre réel : la qualification manuelle SIGINT ne garantit pas que KillMode=control-group ou SIGTERM systemd respecte l'ordre dépendants avant MINIMAL. Le délai de stop doit permettre le nettoyage ; tester avant activation.
6. QBoard3 : vérifier état logique du PC, alimentation stable, bascule et arrêt propre avec protocole spécifique ; ne pas provoquer de coupure par débranchement improvisé.
7. Versionner unité(s) et éventuel timer seulement après accord sur l'architecture. Tester d'abord démarrage manager seul, journalisation, arrêt/reprise sans profil, puis profils et environnement réellement disponibles avec conditions de sécurité. Enfin démarrage à froid et arrêt global systemd, en documentant résultats et absence de résidus.

**Aucune commande enable/start/restart d'ancienne unité n'est recommandée à cette étape.** Ne pas confondre l'arrêt nominal manual 3,124 s et une qualification systemd. Les anciens exemples (dont instructions d'activation) sont intégralement conservés, mais signalés obsolètes dans [docs/archive/README.md](docs/archive/README.md).
