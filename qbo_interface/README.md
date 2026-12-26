# qbo_interface — Interface homme-machine Qbo

Version package **0.2.0** — phase 1, migration web en lecture seule, qualification sur Qbo validée le 2026-12-26 (serveur seul, sans profil ni SBE).

La base est le commit `6aa3a66` de `main`, après intégration du Bringup.
La version historique de l'interface reste intacte dans `qbo_social`.
Le nouveau serveur est une application ament_python autonome : seul le node
`qbo_interface_web` est lancé. Les messages `qbo_msgs` sont nécessaires,
mais aucun node ou package d'exécution de `qbo_social` ou de `qbo_bringup`
ne doit être lancé pour utiliser la page.

## Architecture de cette phase

- `app_qbo.py` : collecte passive ROS 2, executor mono-thread distinct, snapshots.
- `web_server.py` : HTTP et WebSocket aiohttp, lecture seule. Pas de client
  de service, d'intent publié ni de gestion de profils.
- `static/` : HTML/CSS/JS et les cinq images historiques conservées ;
  commandes visibles, désactivées côté navigateur **et côté serveur**.
- Les observations SBE historiques demeurent facultatives et provisoires.
  L'absence de données initiales est indiquée. La fraîcheur, le regroupement
  par catégorie et les états des profils seront qualifiés dans les phases suivantes.

## Installation et premier test manuel

Plateforme de référence : Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
Ne pas lancer les services systemd existants, le SBE, l'ancienne interface,
le manager ou les profils pour le test de phase 1. Préserver les modifications
locales ; ne pas utiliser de reset, clean ou checkout forcé.

Sur Qbo, après vérification de Git et du graphe ROS :

```bash
cd ~/qbo_ws
source /opt/ros/humble/setup.bash
source ~/qbo_usb_cam_ws/install/setup.bash
source ~/qbo_ws/install/setup.bash
python3 -c 'import aiohttp; print(aiohttp.__version__)'
colcon build --packages-select qbo_interface
source ~/qbo_ws/install/setup.bash
ros2 pkg executables qbo_interface
cd /tmp
ros2 launch qbo_interface qbo_interface.launch.py
```

Si `aiohttp` est absent, vérifier la dépendance système `python3-aiohttp`
avant compilation/exécution. Les fichiers web proviennent du share installé,
indépendamment du répertoire courant. Le port est configurable via
`config/interface.yaml` (par défaut 8080). L'écoute est volontairement limitée
à **127.0.0.1** jusqu'à la qualification de la sécurité réseau.

### Conflit de métadonnées Python après montée de version

Sur Qbo, le premier lancement de 0.2.0 après compilation classique a échoué
avec `StopIteration` dans le wrapper console_scripts. Les métadonnées
installées de 0.1.1 (sans entry point) coexistaient avec 0.2.0 ; Python
sélectionnait 0.1.1 malgré le nouveau wrapper. Ce n'était pas une erreur
aiohttp ou ROS. Voir la qualification dans [AUDIT.md](AUDIT.md).

En cas de reproduction seulement, dans un environnement ROS sourcé et
serveur arrêté, vérifier depuis /tmp :

```bash
cd /tmp
python3 - <<'PY'
from importlib.metadata import distributions, distribution
for d in distributions():
    if d.metadata.get("Name", "").replace("-", "_") == "qbo_interface":
        print(d.version, d._path, list(d.entry_points))
d = distribution("qbo_interface")
print("Sélection :", d.version, d._path, list(d.entry_points))
PY
```

Si les deux egg-info exacts sont présents dans l'installation du package
et que 0.1.1 est sélectionné, sauvegarder uniquement l'ancien dossier hors
du workspace (ne pas supprimer les autres packages, ne pas toucher à src) :

```bash
p="$HOME/qbo_ws/install/qbo_interface/lib/python3.10/site-packages"
backup="$HOME/qbo_package_backups/qbo_interface_$(date +%Y%m%d_%H%M%S)"
if [ -d "$p/qbo_interface-0.1.1-py3.10.egg-info" ] && \
   [ -d "$p/qbo_interface-0.2.0-py3.10.egg-info" ]; then
    mkdir -p "$backup" &&
    mv -- "$p/qbo_interface-0.1.1-py3.10.egg-info" "$backup/"
fi
```

Répéter la vérification : seule 0.2.0 doit être sélectionnée, avec
`qbo_interface_web = qbo_interface.app_qbo:main`. Sur Qbo, cette
correction a suffi sans recompilation ni modification du code.
Ne rien déplacer si le diagnostic est différent.

## Accès et vérification manuelle

Depuis le poste opérateur, si l'accès SSH est disponible :

```bash
ssh -N -L 18080:127.0.0.1:8080 qbo-v2@ADRESSE_IP_QBO
```

Ouvrir `http://127.0.0.1:18080`. Ne pas exposer le port sur Internet ni
utiliser l'ancienne interface sur ce même port.

Depuis un deuxième terminal SSH sur Qbo :

```bash
source /opt/ros/humble/setup.bash
source ~/qbo_ws/install/setup.bash
ros2 node list --no-daemon --spin-time 5
ros2 node info /qbo_interface_web
ss -ltnp | grep ':8080'
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase1.py
```

Le probe HTTP/WebSocket ne transmet aucune intention ou commande matérielle ;
il envoie uniquement un message de test non opérationnel après avoir vérifié
le mode lecture seule. Il attend un graphe sans autres nodes applicatifs.
Vérifier manuellement l'affichage, les deux onglets et l'inaccessibilité
des commandes. Arrêter le launch avec Ctrl+C, vérifier que le processus,
le node et l'écoute TCP ont disparu, puis relancer et répéter le probe.
Le 2026-12-26, le probe a obtenu 18/18 avant et après relance (code 0),
avec reconnexion automatique et absence de processus résiduel rapportées. Voir [AUDIT.md](AUDIT.md).

## Tests automatisés hors robot

```bash
cd ~/qbo_ws/src/qbo_interface
python3 -m unittest discover -s test -p test_phase1_web.py -v
```

Le test frontend facultatif (Node.js >= 18) :

```bash
node --test test/test_phase1_dashboard.js
```

Les tests HTTP/WebSocket utilisent aiohttp et des données synthétiques, sans
ROS ni matériel. Ils ne constituent pas une qualification du robot.
Les tests de phase 1 ne valident pas encore la supervision des diagnostics,
l'authentification réseau, le pilotage des profils ni systemd.
