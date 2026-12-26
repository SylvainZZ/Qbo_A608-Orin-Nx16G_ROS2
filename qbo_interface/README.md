# qbo_interface — Interface homme-machine Qbo

Version package **0.2.0** — phase 1 validée sur Qbo le 2026-12-26 ;
phase 2A : réception ROS réelle de diagnostics synthétiques qualifiée sur
Qbo (13/13, code 0, le 2026-12-26). Arrêt final sans résidu confirmé ;
essais avec les contrôleurs réels à qualifier séparément. La version d'installation reste 0.2.0 pendant cette
itération ; suivre le commit Git.

La base est le commit `6aa3a66` de `main`, après intégration du Bringup.
La version historique de l'interface reste intacte dans `qbo_social`.
Le nouveau serveur est une application ament_python autonome : seul le node
`qbo_interface_web` est lancé. Les messages `qbo_msgs` sont nécessaires,
mais aucun node ou package d'exécution de `qbo_social` ou de `qbo_bringup`
ne doit être lancé pour utiliser la page.

## Architecture actuelle

- `app_qbo.py` : collecte passive ROS 2, executor mono-thread distinct, snapshots.
- `diagnostics.py` : cache natif des diagnostics, fraîcheur et mesures (phase 2A).
- `web_server.py` : HTTP et WebSocket aiohttp, lecture seule. Pas de client
  de service, d'intent publié ni de gestion de profils.
- `static/` : HTML/CSS/JS et les cinq images historiques conservées ;
  commandes visibles, désactivées côté navigateur **et côté serveur**.
- Les observations SBE historiques demeurent facultatives et provisoires.
  L'absence de données initiales est indiquée. La fraîcheur des diagnostics
  natifs est implémentée en 2A ; les panneaux détaillés et les états des
  profils seront qualifiés dans les phases 2B et 2C.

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

## Phase 2A — Diagnostics natifs (lecture seule)

Le cache conserve le dernier diagnostic par couple `(hardware_id, name)`
avec niveau ROS, message exact, paires clé/valeur d'origine, ancienneté monotone,
état effectif et indicateur d'expiration. Le paramètre de démarrage
`diagnostic_stale_after_s` vaut 10.0 s (lecture seule après lancement) ;
les données arrivées il y a au moins ce délai deviennent STALE. Le niveau
natif est conservé. Un STALE annoncé par un producteur est distinct d'une
expiration locale ; un niveau invalide n'est jamais présenté comme OK.
Le seuil reste à mesurer et confirmer sur les vrais producteurs.

La table historique est une synthèse des diagnostics **reçus** : ERROR
frais, puis WARN frais, puis STALE, INVALIDE, OK. Elle signale aussi les
tâches STALE/invalides présentes. Ce n'est pas une preuve de couverture
complète des contrôleurs ni d'arrêt volontaire. Les noms ROS d'origine
restent intacts dans le snapshot. Les panneaux détaillés repliables
sont prévus en 2B.

Les mesures ne sont extraites que des tâches natives récentes et valides
du Jetson et de QBoard3. Une mesure absente, invalide ou expirée vaut
null ; pas d'estimation d'autonomie ou de charge. Les indicateurs
External Power / Power PC / Power Qboard sont fournis dans le snapshot
JSON, sans nouvelle commande ni modification matérielle.
Voir [AUDIT.md](AUDIT.md) pour le contrat et les limites.

### Qualification du chemin ROS 2 → WebSocket sans matériel

Conditions : arrêter l'interface précédente par Ctrl+C. Aucun profil,
Bringup, SBE ou ancien serveur ne doit être lancé ; robot immobile et en
sécurité. Utiliser uniquement le domaine DDS de test 77, en localhost,
dans les deux terminaux. Le probe refuse de publier si les variables ne
sont pas correctes ou si le graphe ne correspond pas au serveur seul et
au probe. La découverte DDS doit converger vers le graphe exact pendant
au moins une seconde (observations toutes les 0,2 s, délai maximal 8 s).
Le probe journalise les nodes, subscribers, publishers et nombre de
subscriptions appariées à chaque changement pendant cette attente.
Aucune publication durant l'attente, puis contrôle strict avant chaque
publication (doublons et endpoints inattendus refusés). Les diagnostics
sont synthétiques, sans action matérielle.

Après récupération Git et compilation classique ciblée (voir ci-dessus),
lancer depuis un premier terminal sourcé :

```bash
ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 ros2 launch qbo_interface qbo_interface.launch.py
```

Dans un second terminal sourcé :

```bash
ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 ros2 node list --no-daemon --spin-time 5
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase1.py 2>&1 | tee /tmp/qbo_interface_phase1_regression.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Le graphe doit contenir seulement /qbo_interface_web et le premier probe
doit obtenir 18/18 sur un **serveur fraîchement lancé** (cache vide),
code 0. Exécuter ensuite le probe 2A une seule fois dans cette session :

```bash
ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 python3 scripts/probe_phase2a.py 2>&1 | tee /tmp/qbo_interface_phase2a_probe.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 13/13, code 0, obtenu sur Qbo le 2026-12-26. Aucune valeur
de ce test n'est une mesure réelle du robot.

**Important :** le cache conserve les derniers diagnostics même après
l'arrêt de leur publisher ; ils deviennent STALE et les mesures null.
Le probe phase 1 lancé après le probe 2A doit donc refuser le contrôle
"no hardware diagnoses" (17/18 observé). Le probe 2A répété sans redémarrage
refuse également son état initial non vide. Ce sont des préconditions
du protocole, pas des régressions. Il n'est pas nécessaire de répéter
un probe réussi. Pour toute nouvelle séquence, relancer d'abord le
serveur dans le domaine 77 ; suivre l'ordre phase 1 puis phase 2A.

Le domaine 77 et ROS_LOCALHOST_ONLY=1 sont réservés aux essais
synthétiques, pas à l'exploitation ordinaire. Les variables doivent
être identiques pour le launch et le probe, et être fixées avant
leur démarrage. En cas de graphe vide dans le domaine 77, vérifier
l'environnement du processus serveur (PID relevé avec ss/pgrep) et
la découverte avec ros2 node list --no-daemon --spin-time 5 dans le
même domaine. Ne pas assouplir les protections du probe.

En fin de test, arrêter le launch par Ctrl+C, vérifier l'absence de
processus et d'écoute 8080. Si les variables de test ont été exportées
dans les terminaux, les retirer (si elles étaient absentes avant le test) :

```bash
unset ROS_DOMAIN_ID ROS_LOCALHOST_ONLY
```

Le cache synthétique ne doit pas être conservé pour l'exploitation
ordinaire. Aucun profil n'est à démarrer à ce stade. Les essais avec
les vrais contrôleurs restent à définir/valider séparément.

## Tests automatisés hors robot

```bash
cd ~/qbo_ws/src/qbo_interface
python3 -m unittest discover -s test -p 'test_phase*.py' -v
```

Le test frontend facultatif (Node.js >= 18) :

```bash
node --test test/test_phase1_dashboard.js
```

Les tests HTTP/WebSocket utilisent aiohttp et des données synthétiques, sans
ROS ni matériel. Ils ne constituent pas une qualification du robot.
Les tests de phase 1 ne valident pas encore la supervision des diagnostics,
l'authentification réseau, le pilotage des profils ni systemd.
