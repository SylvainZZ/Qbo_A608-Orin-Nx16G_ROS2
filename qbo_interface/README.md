# qbo_interface — Interface homme-machine Qbo

Version package **0.2.0** — phase 1 validée sur Qbo le 2026-12-26 ;
phase 2A : réception ROS réelle de diagnostics synthétiques qualifiée sur
Qbo (13/13, code 0, le 2026-12-26). Arrêt final sans résidu confirmé ;
phase 2B : panneaux de diagnostics repliables qualifiés en observation
sur Qbo avec MINIMAL (8/8, code 0, le 2026-12-26 ; phase 1 : 18/18).
Correction des annonces historiques qualifiée en observation sur Qbo
le 2026-12-27 (probes 18/18 et 8/8, 13 annonces confirmées).
Phase 2C validée dans son périmètre nominal le 2026-12-27 :
MINIMAL RUNNING observé, STOP 9/9, manager périmé 8/8, retour IDLE
8/8, interface seule/cache vide 18/18 et 8/8 (accord opérateur).
Phase 3A : découverte du service ManageProfile et STATUS explicite
qualifiés sur Qbo le 2026-12-27 (36/36, commit testé `6e3bbae`).
Phase 3B.1 : autorisation temporaire de maintenance qualifiée sur Qbo
le 2026-12-27 (13/13 + 22/22, expiration et verrouillage confirmés).
Phase 3B : pilotage START/STOP/RESTART et accès HTTPS LAN par mot de
passe qualifiés sur Qbo le 2026-12-27 (47/47, code 0, commit `7dd1f87`).
Phase 4 : qualifiée nominalement sur Qbo le 2026-12-27. Arrêt ordonné sous
systemd (3,743 s), redémarrage Linux après correction jtop et démarrage à
froid confirmés, MINIMAL démarré manuellement après boot ; probe HTTPS
final en IDLE **22/22** et bandeau validé (commit testé `5e65906`).
Fusion sur main autorisée.
La version d'installation reste 0.2.0 ; suivre le commit Git.

La base est le commit `6aa3a66` de `main`, après intégration du Bringup.
La version historique de l'interface reste intacte dans `qbo_social`.
Le nouveau serveur est une application ament_python autonome : seul le node
`qbo_interface_web` est lancé. Les messages `qbo_msgs` sont nécessaires,
mais aucun node ou package d'exécution de `qbo_social` ou de `qbo_bringup`
ne doit être lancé pour utiliser la page.

## Architecture actuelle

- `app_qbo.py` : collecte ROS 2, executor mono-thread distinct, snapshots,
  client ManageProfile (STATUS et pilotage technique à la demande).
- `diagnostics.py` : cache natif des diagnostics, fraîcheur et mesures (phase 2A),
  identifiant local de lot reçu (2C).
- `bringup.py` : projection passive des diagnostics du manager et des profils
  pour le panneau technique ; aucune dépendance d'exécution à qbo_bringup.
- `profile_status.py` : pont borné et asynchrone entre HTTP et l'executor ROS,
  un seul emplacement pour STATUS et commandes, distinct de la supervision passive.
- `web_server.py` : HTTP/HTTPS et WebSocket aiohttp, snapshots en lecture seule. POST dédiés à
  STATUS et au pilotage authentifié ; aucune publication d'intent ou action shell.
- `maintenance.py`, `network.py` : autorisation locale et connexion LAN HTTPS.
- `command_marker.py` : marqueur persistant de résultat incertain, sans réessai.
- `static/` : HTML/CSS/JS et les cinq images historiques conservées ;
  commandes matérielles historiques désactivées côté navigateur **et côté serveur** ;
  pilotage des profils dans le panneau Bringup Manager.
- Les observations SBE historiques demeurent facultatives et provisoires.
  L'absence de données initiales est indiquée. La fraîcheur des diagnostics
  natifs est validée en 2A ; les panneaux détaillés sont implémentés en 2B.
  La supervision des profils (2C) reste indépendante du SBE, dont
  les observations historiques sont regroupées dans une section repliée.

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
`config/interface.yaml` (par défaut 8080). Sans configuration LAN, écoute
**127.0.0.1** ; accès direct HTTPS IPv4 privé sur accord explicite (voir phase 3B).
Les protocoles historiques 1 à 3B.1 ci-dessous concernent leurs commits qualifiés ;
le probe 3B regroupé remplace leurs parcours manuels sur la version actuelle.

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
restent intacts dans le snapshot. En phase 2B, l'ancienne table par
hardware_id est remplacée par les panneaux décrits ci-dessous.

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

## Phase 2B — Panneaux repliables et diagnostics réels (lecture seule)

Le Dashboard regroupe les diagnostics par familles (électronique, Pan &
Tilt, Jetson, vision, audio/conversation, autres diagnostics découverts).
Les familles et chaque contrôleur sont repliés au départ (2C,
auparavant les familles étaient ouvertes) ; les deux niveaux sont
actionnables au clavier via details/summary natif.
Les comptes des états observés restent visibles lorsqu'un panneau est
replié. Les détails révèlent nom natif, hardware_id, état effectif,
niveau ROS natif, âge en secondes, distinction STALE producteur /
péremption locale, message et toutes les paires clé/valeur d'origine.
Un diagnostic inconnu, y compris sans hardware_id, reste consultable.
Les annonces initiales vérifiables sont présentées dans « ANNONCES DE
DÉMARRAGE (HISTORIQUE) », replié par défaut : hardware_id vide, STALE
par expiration locale, niveau natif OK, message exact `Node starting up`,
aucune paire clé/valeur et exactement une autre entrée de même nom natif,
identifiée et plus récente. Leur niveau natif, message et âge restent
visibles dans le détail. Elles ne s'ajoutent pas au compteur STALE des
autres diagnostics. Aucun diagnostic n'est supprimé du cache ou du
WebSocket. Un cas ambigu, frais, non conforme ou un véritable défaut
reste dans sa famille habituelle. Si le diagnostic identifié expire
après STOP, il garde son propre état STALE.

Le catalogue est une aide à la présentation basée sur les noms des tâches
connues, pas une liste des nodes lancés. Les tâches connues non reçues
restent explicitement « Non reçu », même à côté d'une tâche OK.
En 2B les diagnostics du manager/profils étaient affichés dans
« AUTRES DIAGNOSTICS ». À partir de 2C ils sont consultables dans
« DIAGNOSTICS NATIFS » du panneau Bringup dédié, sans doublon.
Les valeurs désactivées annoncées par Arduqbo sont consultables dans
System, sans déduire un état comportemental ni réimplémenter le manager.
Le panneau technique affiche également CPU Load et les trois indicateurs
d'alimentation réellement fournis par QBoard3 ; la jauge de charge sans
mesure et le champ Runtime non publié ont été retirés. À la déconnexion
WebSocket, la vue des diagnostics est atténuée et indiquée comme historique.

### Qualification manuelle sur Qbo avec MINIMAL

Domaine ROS 2 habituel uniquement (pas de variables de test 77).
Le nouveau probe 2B ne publie aucun diagnostic, ne dépend pas de ROS et
n'envoie aucune commande (lecture du snapshot WebSocket uniquement).
N'exécuter aucun probe synthétique phase 2A en présence de MINIMAL
ou du SBE. Les anciens services systemd restent inactifs ; se référer
à [qbo_bringup/README.md](../qbo_bringup/README.md) et
[Systemd_setup.md](../qbo_bringup/Systemd_setup.md). Ne rien activer
automatiquement.

1. Récupérer et compiler qbo_interface classiquement ; démarrer uniquement
   l'interface, dans le domaine habituel et après avoir sourcé Humble
   et les deux overlays habituels. Vérifier le graphe (seul node
   qbo_interface_web). Faire une fois le probe_phase1.py sur cache vide
   (18/18 attendu), ouvrir le navigateur via le tunnel SSH existant,
   vérifier les familles/replis en absence de diagnostics. L'onglet
   Actions reste bloqué.
2. Après vérification que le manager n'est pas déjà démarré
   (anciens services/timer inactifs), dans un terminal ROS sourcé
   séparé, lancer uniquement le manager IDLE :
```bash
ros2 launch qbo_bringup qbo_startup.launch.py
```
3. Vérifier que les diagnostics du manager apparaissent dans AUTRES
   DIAGNOSTICS, sans redémarrage de l'interface. Dans un troisième
   terminal ROS sourcé :
```bash
profile() {
  ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile \
    "{profile_name: '$1', action: '$2', target_nodes: []}"
}
profile MINIMAL STATUS
```
4. Conditions physiques obligatoires avant START : Qbo sur support stable
   (roues levées/libres, tête et environnement dégagés), opérateur
   présent, alimentation stable/cohérente, aucun autre profil ou
   contrôleur lancé séparément, aucun SBE. MINIMAL peut recentrer
   la tête. Si un contrôle échoue, ne pas lancer. Ne pas débrancher
   l'alimentation ou modifier QBoard3. Lancer explicitement seulement :
```bash
profile MINIMAL START
profile MINIMAL STATUS
```
   Attendre les publications réelles ; RUNNING n'est pas une preuve de
   disponibilité des contrôleurs. En cas d'anomalie arrêter le profil
   par le manager, sans action matérielle depuis le navigateur.
5. Avec MINIMAL stable, lancer le probe en lecture seule :
```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase2b.py 2>&1 | tee /tmp/qbo_interface_phase2b_probe.log
echo "Code retour : ${PIPESTATUS[0]}"
```
   8/8 attendu si les cinq identités de producteurs (manager, System,
   qbo_dynamixel, orin-nx-16g, ReSpeaker 2886:001a) ont des données
   récentes et valides au sens du contrat JSON. Le probe rapporte
   tous les niveaux observés, y compris WARN/ERROR, ainsi que le message
   exact et le nombre de valeurs des entrées sans hardware_id : réussite
   du probe n'est pas une qualification de la santé physique des composants.
   Pour la correction du 2026-12-27, attendre environ 15 s après la
   stabilisation de MINIMAL (péremption : 10 s) avant ce probe ; comparer
   le panneau historique au log. Les annonces initiales conformes doivent
   être comptées dans ce panneau, pas dans AUTRES DIAGNOSTICS. Ne pas
   exiger 14 annonces si DDS ne les a pas toutes reçues. Si des entrées
   sans ID restent STALE, vérifier leur message et leurs valeurs,
   ne pas assouplir la règle sans preuve.
   Noter les éventuelles sources manquantes, ne pas ajouter de lancement.
   Ouvrir notamment Qboard_1, Qboard_3, System, qbo_dynamixel,
   orin-nx-16g et ReSpeaker ; constater les tâches, messages, valeurs,
   actualisation des âges, conservation des replis, mesures/carte batterie
   et absence de commandes. Récupérer le log et les captures, vérifier
   la console navigateur et la mise en page à la taille utilisée.
6. Arrêter MINIMAL explicitement avec `profile MINIMAL STOP`, puis
   vérifier `profile MINIMAL STATUS`. Attendre au moins le délai
   de péremption après sa dernière publication. Observer que les
   diagnostics des contrôleurs deviennent STALE et les mesures null,
   alors que le manager continue de publier. À cette étape, ne pas
   confondre STALE et profil volontairement arrêté (2C).
   Ne pas répéter les probes 1 ou 2B après l'arrêt de MINIMAL : leurs
   préconditions ne sont plus remplies. Arrêter ensuite le manager puis
   l'interface proprement, vérifier le graphe et absence de résidus.

### Résultat enregistré et requalification

Le 2026-12-26, sur `f071787`, compilation sans erreur rapportée,
probe 1 : 18/18, probe 2B : 8/8 (code 0) en domaine habituel avec
MINIMAL actif, sans données SBE. Les captures confirment les familles
repliables et les valeurs natives, et l'opérateur confirme l'arrêt.
Le log comporte 18 entrées identifiées OK récentes et 14 entrées
périmées sans hardware_id. Voir l'analyse et les limites dans
[AUDIT.md](AUDIT.md). La correction frontend ne change ni les producteurs
ni leur état. Pour clore la correction, répéter uniquement la procédure
nominale 2B ci-dessus (aucun domaine 77, aucune publication synthétique),
et observer la disparition des mesures après STOP. Le 2026-12-27,
la requalification en observation sur `ad5e0cf` confirme 18/18 et
8/8, 13 annonces initiales effectivement reconnues (message et valeurs
confirmés par le log et les captures) et 18 entrées identifiées OK.
L'expiration après STOP sera consignée avec le probe 2C.

## Phase 2C — Supervision passive du Bringup Manager

Le panneau BRINGUP MANAGER utilise uniquement les diagnostics natifs
publiés toutes les 2 s ; ce panneau de supervision reste indépendant de
la consultation du service introduite en 3A. Aucune commande de profil.
Le panneau illustre la réception du manager (Non reçu, IDLE, ACTIF,
TRANSITION, ERROR, Périmé ou Indéterminé) et son inventaire annoncé ;
avant la première publication, l'inventaire est inconnu, non inventé.
Le compteur RUNNING est celui annoncé par le manager, pas un compteur
de capacités réellement prêtes. Un profil non suivi n'est pas une
preuve d'arrêt de tous ses contrôleurs. Les diagnostics d'origine,
y compris historiques, restent consultables dans un repli dédié.
Les anciens boutons de profils désactivés dans Actions sont retirés ;
les autres commandes demeurent bloquées côté navigateur et serveur.
Les observations SBE historiques restent disponibles sous un seul
repli, fermé par défaut. Les familles de diagnostics sont repliées
au départ, leurs comptes visibles.

### Qualification manuelle (aucune publication synthétique)

Utiliser le domaine ROS habituel et les sources Humble / USB caméra /
workspace habituelles. Si MINIMAL est encore actif, l'arrêter par le
manager puis arrêter manager et interface avant de reconstruire.
Vérifier l'absence de services systemd ou launches concurrents.
Récupérer et compiler classiquement le package, ouvrir l'interface
dans le navigateur avec le tunnel SSH existant. Ne pas recharger
l'interface au cours des transitions ci-dessous.

Terminal 1 : `ros2 launch qbo_interface qbo_interface.launch.py`.
Terminal de test :

```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase1.py
python3 scripts/probe_phase2c.py absent 2>&1 | tee /tmp/qbo_interface_phase2c.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 18/18 et 8/8, manager Non reçu et inventaire non reçu.
Terminal 2 : `ros2 launch qbo_bringup qbo_startup.launch.py`.
Attendre ses diagnostics ; vérification STATUS avec la fonction
`profile` définie dans le protocole 2B ci-dessus (aucun START automatique).

```bash
python3 scripts/probe_phase2c.py idle 2>&1 | tee -a /tmp/qbo_interface_phase2c.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 8/8, IDLE, 0/5 RUNNING, NAVIGATION DISABLED et cinq profils
Non suivi. Capturer l'écran. Puis seulement avec les conditions de
sécurité physique de 2B réunies (support, roues libres, tête dégagée,
alimentation stable, opérateur présent et aucun concurrent), START
MINIMAL via `profile MINIMAL START`, puis STATUS. Attendre la
stabilisation de MINIMAL, environ 15 s, et vérifier :

```bash
python3 scripts/probe_phase2c.py minimal 2>&1 | tee -a /tmp/qbo_interface_phase2c.log
echo "Code retour : ${PIPESTATUS[0]}"
python3 scripts/probe_phase2b.py 2>&1 | tee /tmp/qbo_interface_phase2c_diag.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 8/8 et 8/8, ACTIF, 1/5 RUNNING, MINIMAL RUNNING,
diagnostics matériels séparés. En cas d'anomalie arrêter le profil
par le manager, ne pas lancer d'autre profil.

Arrêter MINIMAL par `profile MINIMAL STOP`, vérifier
`profile MINIMAL STATUS` et attendre au moins 15 s après la dernière
publication du matériel. Sans arrêter l'interface :

```bash
python3 scripts/probe_phase2c.py idle --after-stop 2>&1 | tee -a /tmp/qbo_interface_phase2c.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 9/9, IDLE, 0/5, MINIMAL non suivi, diagnostic individuel
conservé et périmé, mesures nulles, diagnostics matériels STALE.
Arrêter le manager IDLE par Ctrl+C. Attendre au moins 15 s après
sa dernière publication, sans arrêter l'interface :

```bash
python3 scripts/probe_phase2c.py stale 2>&1 | tee -a /tmp/qbo_interface_phase2c.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 8/8, manager Périmé, inventaire historique avec états
Inconnu et compteur inconnu. Relancer le manager seul (terminal 2),
attendre son premier diagnostic ; refaire le probe idle (8/8).
L'interface doit demeurer accessible, sans rechargement du navigateur.
Ne pas relancer MINIMAL pour cet essai de reprise.

Arrêter proprement le manager IDLE puis l'interface par Ctrl+C.
Vérifier `ros2 node list --no-daemon --spin-time 5`, les processus de
lancement et `ss -ltnp | grep ':8080'` (aucun listener attendu).
Récupérer le log 2C, celui de 2B et les captures des étapes.
Les probes 2C ne publient et n'envoient aucune commande ;
les manipulations du terminal sont toujours explicites.
Ne pas forcer une panne matérielle. Aucun système d'alimentation
ou service systemd à modifier. Contrat et critères dans
[AUDIT.md](AUDIT.md).

### Résultats réels du 2026-12-27

Sur `5f70bae`, compilation sans erreur rapportée. Le log fourni
`qbo_interface_phase2c.log` commence avec le manager et MINIMAL
déjà actifs ; les probes absent (5/8) et idle (4/8) ont donc refusé
leurs préconditions, correctement. Le log confirme ACTIF, 1/5,
MINIMAL RUNNING, NAVIGATION DISABLED et la cohérence du lot natif.
Il ne comporte pas de résumé explicite du probe minimal.
STOP : 9/9, perte du manager : 8/8 et retour IDLE : 8/8 ; les mesures
matérielles sont nulles après STOP et le diagnostic individuel ancien
reste historique. Voir [AUDIT.md](AUDIT.md).

L'opérateur confirme le démarrage interface seule/cache vide : probe 1
18/18 et probe 2C absent 8/8, état MISSING, aucun profil ni inventaire
inventé. Qualification nominale 2C clôturée avec son accord. L'état
MINIMAL RUNNING a été observé dans le journal précédent ; aucun score
explicite de probe minimal n'est revendiqué. Voir AUDIT.md.

## Phase 3A — Découverte de ManageProfile et consultation STATUS

Le nouveau client ROS utilise le service existant
`/qbo_bringup/manage_profile`, type `qbo_msgs/srv/ManageProfile`.
L'interface démarre même si le service est absent ; `service_is_ready()`
est échantillonné dans le snapshot et indique la découverte DDS, pas
la certitude d'une réponse. Les diagnostics 2C restent indépendants.
Aucun appel STATUS périodique ni automatique.

Dans le panneau Bringup, le badge « Service ManageProfile » affiche
Découvert, Non découvert, Inconnu ou Découvert · Occupé. Une sélection
limitée aux cinq profils actuels et un bouton « Interroger » permettent
de consulter STATUS explicitement. NAVIGATION n'est pas sélectionnable.
La réponse est affichée séparément et datée ; elle ne remplace jamais
les diagnostics courants, même si les deux observations diffèrent.
Les champs natifs success, message, profile_state, active_nodes (profils
suivis dans le manager actuel), failed_nodes sont conservés.

Le seul POST ajouté est `/api/profiles/status`, corps JSON
`{"profile":"MINIMAL"}`. Le serveur impose action STATUS et
target_nodes vide. Origine HTTP locale exacte requise, JSON de 1 Kio
maximum, un seul champ, profil dans la liste des cinq, pas de clés
dupliquées. START, STOP, RESTART et tout autre champ sont rejetés.
Le WebSocket reste en lecture seule et rejette tout message entrant.
Écoute loopback et tunnel SSH inchangés ; aucun token ajouté pour
cette consultation non mutante. L'authentification dédiée des
commandes reste à définir avant 3B ; Origin n'est pas une authentification.
Un unique STATUS en cours pour l'ensemble des connexions, sans backlog.
Délai ROS de 3 s, délai HTTP de 3,5 s et navigateur de 6 s, sans réessai.
Les appels ne bloquent pas le serveur Web ni l'executor en attendant la
réponse. HTTP 200 signifie réponse native (y compris success=false) ;
503 service indisponible, 409 occupé, 504 délai dépassé, 502 erreur ROS,
400 données invalides, 403 origine refusée, 415 type incorrect,
413 corps trop grand. La suppression d'un future local ne peut pas
annuler un traitement distant ; STATUS seul est autorisé.

### Qualification manuelle 3A (aucun profil à démarrer)

Domaine ROS habituel, pas de domaine synthétique. Le manager doit
être IDLE ou arrêté, le SBE et les services concurrents arrêtés.
Si un profil est encore actif, l'arrêter proprement par le manager,
vérifier STATUS avant arrêt et reconstruire interface arrêtée.
Récupérer la branche et compiler classiquement qbo_interface comme
dans l'installation ci-dessus. Lancer l'interface seule (terminal 1),
ouvrir le navigateur via le tunnel SSH existant et recharger une
fois pour recevoir les nouveaux assets.

Terminal de test :

```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase1.py
python3 scripts/probe_phase2c.py absent
python3 scripts/probe_phase3a.py absent 2>&1 | tee /tmp/qbo_interface_phase3a.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 18/18, 8/8 et 9/9. Manager non reçu, service non découvert,
bouton désactivé ; le POST STATUS de test retourne HTTP 503 sans
appel ROS. Le probe vérifie aussi le refus d'une origine manquante
et d'un nom de profil inoffensif inconnu. Il ne transmet aucune
action mutante, ni requête de démarrage, ni message ROS synthétique.

Avec les environnements ROS sourcés, vérifier :

```bash
ros2 node info /qbo_interface_web
```

Attendu : client `/qbo_bringup/manage_profile` du type ManageProfile,
abonnements historiques inchangés, pas de nouveau publisher de commande.

Terminal 2 : `ros2 launch qbo_bringup qbo_startup.launch.py`.
Ne lancer aucun profil. Attendre la découverte et les diagnostics
du manager IDLE ; dans le terminal de test :

```bash
python3 scripts/probe_phase3a.py idle 2>&1 | tee -a /tmp/qbo_interface_phase3a.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 9/9 ; cinq réponses HTTP 200 natives, success=true,
profile_state=0 STOPPED, active_nodes et failed_nodes vides ;
le Dashboard reste IDLE 0/5. Dans le navigateur, sélectionner
MINIMAL puis Interroger, contrôler la réponse datée et le maintien
du panneau technique. Ne pas déclencher START pour tester STATUS.

Arrêter le manager IDLE avec Ctrl+C, interface toujours en service.
Attendre au moins 15 s depuis le dernier diagnostic et la convergence
DDS (badge Non découvert). Puis :

```bash
python3 scripts/probe_phase3a.py stale 2>&1 | tee -a /tmp/qbo_interface_phase3a.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 9/9, manager Périmé, service non découvert, STATUS HTTP
503, interface accessible. Si DDS n'a pas encore convergé, attendre
et vérifier avant de répéter ; aucun assouplissement du probe.
Relancer le manager IDLE (terminal 2), sans recharger le navigateur,
attendre les observations puis refaire le probe idle (9/9 attendu).
Arrêter manager IDLE et interface par Ctrl+C. Vérifier graphe,
absence des processus concernés et listener 8080. Joindre le log,
résultats du graphe et captures à l'analyse.

Les tests d'erreur, délai, double requête, origine et champs mutateurs
sont réalisés hors robot avec un client ROS simulé. Ne jamais envoyer
de START, STOP ou RESTART de test via HTTP sur le robot en 3A, ni
provoquer une panne matérielle. Le pilotage 3B (autorisation,
authentification, sécurité physique, résultat et réconciliation)
reste hors périmètre et requiert un accord séparé.

### Résultats de qualification 3A sur Qbo — 2026-12-27

Commit qualifié : `6e3bbae`. Compilation Colcon sans erreur déclarée
par l'opérateur. Journal transmis `qbo_interface_phase3a.log` :

| Situation | Contrôles | Résultat natif |
|---|---:|---|
| Interface seule | 9/9 | MISSING, service non découvert, STATUS HTTP 503 |
| Manager seul | 9/9 | IDLE 0/5, 5 STATUS HTTP 200 / STOPPED |
| Manager arrêté | 9/9 | STALE (âge 24,391 s), service non découvert, STATUS HTTP 503 |
| Manager relancé | 9/9 | IDLE 0/5, 5 STATUS HTTP 200 / STOPPED |

Total : 36/36. Dix réponses natives STATUS réussies, sans profil actif
ni suivi ; deux indisponibilités explicites. Origine manquante et nom
hors liste refusés. Les quatre étapes constatent HTTP/WS accessibles,
absence de données SBE et observation passive préservée. Les captures
du navigateur confirment la consultation MINIMAL réussie (STOPPED,
code 0), le manager IDLE, NAVIGATION désactivé et les diagnostics
repliables. Les probes 1/2C de cette session et le graphe/contrôle de
résidus de fin de session ne figurent pas dans le journal 3A fourni ;
aucun score ou contrôle final supplémentaire n'est revendiqué ici.
Périmètre STATUS nominal qualifié ; aucune mutation testée.
La phase 3B est distincte et reste soumise à accord sur le protocole.

## Phase 3B.1 — Autorisation temporaire de maintenance (historique)

Qualification Qbo confirmée : 13/13 sans clé et 22/22 avec clé, compilation
Colcon, verrouillage et expiration déclarés réussis. Le probe 3B.1 exigeait
l'absence de route de mutation : ne pas le réutiliser pour qualifier 3B.

Suite à l'accord opérateur : authentification locale uniquement,
avant toute implémentation de START/STOP/RESTART. L'interface reste
en lecture seule (y compris `read_only=true` dans les snapshots,
WebSocket non mutateur, STATUS libre). Nouvelles routes :

| Route | Fonction |
|---|---|
| GET /api/maintenance/status | État non secret (autorisé pour ce jeton, session active, durée restante) |
| POST /api/maintenance/unlock | JSON strict `{"key":"…"}`, délivre un jeton temporaire |
| POST /api/maintenance/lock | JSON vide `{}`, révoque le jeton Bearer actif |

Les POST exigent Origin exact, JSON, un corps borné à 1 Kio et des
clés uniques. Le secret généré est 256 bits (64 caractères hex);
stockage dans `~/.config/qbo_interface/maintenance.key` de
l'utilisateur qui exécute le node, hors dépôt. Le serveur lit une fois
au démarrage un fichier régulier, propriétaire UID courant, sans
permissions groupe/autres ni lien symbolique final. Absent/invalide :
pas d'autorisation, serveur disponible. Rotation de la clé : arrêt,
remplacement volontaire du fichier privé, relance. Aucun secret par
paramètre ROS, URL, log, cookie ou snapshot ; uniquement la réponse
de succès au POST et l'en-tête Authorization: Bearer pour le jeton.
Le serveur conserve les condensats, compare en temps constant et
limite les essais erronés (2 s globales). Une seule autorisation à
la fois, expiration absolue côté serveur de 300 s (monotone),
non renouvelée par la consultation. Une nouvelle authentification
révoque le précédent jeton ; verrouillage explicite et arrêt serveur
révoquent aussi. Rechargement de page, perte de réseau ou échec de
verrouillage local n'assurent pas la révocation serveur : le jeton
est oublié localement et expire au plus tard au délai prévu ; une
nouvelle authentification peut révoquer l'ancien. Le navigateur
ne conserve pas volontairement le jeton en stockage persistant.
Les réponses sensibles HTTP sont `Cache-Control: no-store`.

Le badge « Autorisé » signifie uniquement authentification valable,
pas autorisation de mouvement ni disponibilité d'un profil. En 3B.1,
l'autorisation est testable sans manager ni SBE ; aucune route de
commande n'existe même authentifié. En 3B.2, il faudra encore vérifier
côté serveur l'état ROS, la fraîcheur, le SBE, la confirmation,
l'admission unique, la réconciliation des délais et l'autorisation
à l'instant de l'envoi. La clé ne protège pas les autres clients ROS
du domaine. Accès loopback et tunnel SSH inchangés ; aucune ouverture
LAN ou publique. Pas d'activation systemd.

### Test manuel 3B.1 — interface seule, domaine habituel

Arrêter proprement les profils éventuels, le manager, le SBE et
l'interface. Récupérer et compiler classiquement qbo_interface.
Si le fichier privé n'existe pas encore, lancer l'interface seule sans
clé pour vérifier la fermeture par défaut et la non-régression :

```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase1.py
python3 scripts/probe_phase2c.py absent
python3 scripts/probe_phase3a.py absent
python3 scripts/probe_phase3b1.py unconfigured 2>&1 | tee /tmp/qbo_interface_phase3b1.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 18/18, 8/8, 9/9, 13/13. Badge Non configuré.
Arrêter l'interface avec Ctrl+C. Générer une fois, sur Qbo en tant
que qbo-v2, sans écraser un fichier existant :

```bash
install -d -m 700 ~/.config/qbo_interface
python3 - <<'PY'
import os
import secrets
from pathlib import Path
p = Path.home() / '.config/qbo_interface/maintenance.key'
fd = os.open(p, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
with os.fdopen(fd, 'w') as f:
    f.write(secrets.token_hex(32) + '\n')
PY
stat -c '%a %U %n' ~/.config/qbo_interface/maintenance.key
```

Attendu : mode 600, propriétaire qbo-v2. Si le fichier existe,
ne pas l'écraser ; le conserver et vérifier ses permissions.
Ne pas transmettre la clé ou le jeton dans un log, GitHub ou chat.
Relancer l'interface seule dans le même environnement ROS,
actualiser le navigateur via le tunnel SSH ; badge Verrouillé.
Avant déverrouillage navigateur :

```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase3b1.py configured 2>&1 | tee -a /tmp/qbo_interface_phase3b1.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Attendu : 22/22. Le probe lit la clé locale sans l'afficher,
vérifie refus, cooldown, autorisation, rotation, révocation, accès
anonyme et absence de route de mutation, termine verrouillé.
Aucun champ action/profile ni commande ROS envoyé. Dans le
navigateur, consulter la clé uniquement dans ton terminal privé
(`cat ~/.config/qbo_interface/maintenance.key`), la saisir,
cliquer Déverrouiller, vérifier le compte à rebours. Cliquer
Verrouiller et vérifier l'état. Pour qualifier l'expiration réelle,
déverrouiller de nouveau et attendre 300 s sans nouvelle
authentification ; badge Verrouillé, nouvelles consultations
toujours disponibles. Ne rien démarrer, ne pas transmettre de capture
du secret. Arrêt Ctrl+C, contrôle du node et du port 8080.
Au besoin retour en lecture seule non configurée : arrêter
l'interface, déplacer le fichier privé en lieu sûr et relancer.
La phase 3B.2 requiert validation séparée.

Résultats hors robot avant qualification : 83/83 Python (15 nouveaux),
20/20 JS (4 nouveaux), probes 1 18/18, 2C absent 8/8, 3A absent 9/9,
3B.1 non configuré 13/13 et configuré 22/22 dans un vrai serveur
HTTP/WS avec ROS simulé. Expiration vérifiée avec horloge de test ;
installation wheel vérifiée. Aucune validation ROS/Colcon ou
navigateur réel à ce stade.

## Phase 3B — Pilotage des profils et accès LAN authentifié

Accord du 2026-12-27 : regrouper le chantier de pilotage et de connexion
directe pour éviter une succession de micro-qualifications. Pas de modification
de qbo_bringup, qbo_msgs, contrôleurs, SBE ou systemd.

### Fonctionnement

Un seul client ManageProfile et emplacement de requête partagé entre STATUS
et START/STOP/RESTART. Aucun appel périodique ni démarrage automatique.
POST `/api/profiles/command` exige une autorisation valable, Origin exact,
JSON strict `{"profile":"MINIMAL","action":"START","confirm":true}`.
Liste blanche cinq profils et actions (plus RECONCILE interne), NAVIGATION
exclu, target_nodes=[] imposé. Avant émission : service découvert,
manager observable avec état technique cohérent (IDLE, ACTIVE ou ERROR),
profil annoncé et état connu, exactement un node manager découvert,
aucun node SBE connu ni publisher des topics SBE. Réévaluation des
conditions et du jeton avant émission. Le graphe DDS ne garantit pas
l'exclusivité : opérateur présent, SBE arrêté et aucun autre émetteur
de commandes. Le manager reste seul responsable des dépendances et
des décisions techniques. Les actions manuelles historiques restent bloquées.

STATUS garde 3 s ; mutations 25 s (HTTP 26 s, navigateur 30 s). Une
réponse native même négative est HTTP 200 avec success/message/état natifs,
distincte des diagnostics live. Ne pas assimiler RUNNING à capacité prête.
Avant émission d'une mutation, écrire un marqueur privé durable
`~/.config/qbo_interface/command_pending.json`, retiré seulement sur réponse
native confirmée (y compris refus). En cas de perte de réponse ou arrêt de
l'interface en cours de demande, le marqueur interdit les mutations même
après redémarrage. Pas de réessai automatique. STATUS reste accessible ;
consulter le profil incertain, vérifier les journaux du manager et ses
diagnostics, puis confirmer explicitement Réconcilier dans le panneau
(STATUS récent, au plus 30 s, garde serveur vérifiée). Cela retire le
marqueur mais n'envoie aucune action ROS. Si le marqueur est illisible ou
non identifiable, conserver le verrou et examiner le problème localement ;
ne pas supprimer sur simple présomption de succès. Une réponse HTTP perdue
peut correspondre à un service exécuté, vérifier avant décision.

### Connexion directe

Par défaut HTTP loopback/tunnel SSH, clé 3B.1 pour pilotage (secours, pas
de seconde clé en LAN). En mode LAN, **une seule connexion par mot de
passe** ouvre l'interface et l'autorisation de pilotage. Configuration
privée hors dépôt sous `~/.config/qbo_interface/lan` : IP/prefixe privé,
mot de passe dérivé scrypt avec sel, clé TLS privée, certificat serveur
et CA dédiée publique. Aucune écoute wildcard, IPv4 RFC1918 précise et
clients du sous-réseau explicitement choisi (sans proxy ni redirection de
port). TLS 1.2 minimum, cookie de session Secure/HttpOnly/SameSite Strict,
session unique de 30 min, rotation/déconnexion/expiration côté serveur,
cooldown des mots de passe erronés, rejet d'origine incorrecte et de Host
tiers. Dashboard, assets, WebSocket, API tous protégés en LAN ; une
déconnexion ou expiration révoque également les envois WS. Pas de clé
secondaire ni de mot de passe transmis en HTTP. Ne pas exposer sur Internet ;
la sécurité de DDS lui-même est distincte. Certificat serveur valable un
an, CA dédiée valable 825 jours ; IP stable/réservation DHCP conseillée.
La CA privée utilisée à la création n'est pas conservée.

### Protocole groupé sur Qbo (ROS domaine habituel)

Arrêter l'interface avant compilation et garder le manager IDLE (si
profils actifs, arrêt propre avant test). SBE arrêté. Récupérer la branche,
compiler classiquement qbo_interface et sourcer l'installation. Sur Qbo :

```bash
cd ~/qbo_ws/src/qbo_interface
ip -br -4 address show scope global
python3 scripts/setup_lan.py ADRESSE_IP_QBO/PREFIXE
sha256sum ~/.config/qbo_interface/lan/ca.crt
```

Remplacer ADRESSE_IP_QBO/PREFIXE par l'IP de Qbo avec le préfixe indiqué
par ip, par exemple 192.168.1.50/24. Le script demande un mot de passe
(12 caractères minimum), vérifie l'IP locale, crée la configuration et
les certificats sans écraser un dossier existant. Ne pas joindre les
secrets aux logs. Depuis le PC Windows (PowerShell), aller dans Downloads :

```powershell
cd $HOME\Downloads
scp qbo-v2@ADRESSE_IP_QBO:~/.config/qbo_interface/lan/ca.crt .\qbo-ca.crt
Get-FileHash .\qbo-ca.crt -Algorithm SHA256
```

Comparer impérativement l'empreinte SHA256 à celle obtenue sur Qbo via
SSH. Seulement si identique, importer cette CA dédiée pour le seul
utilisateur PC :
```powershell
Import-Certificate -FilePath .\qbo-ca.crt -CertStoreLocation Cert:\CurrentUser\Root
```

Lancer en deux terminaux ROS sourcés :
```bash
ros2 launch qbo_bringup qbo_startup.launch.py
```
```bash
ros2 launch qbo_interface qbo_interface.launch.py
```

Le manager doit être IDLE. Le serveur annonce https://IP_QBO:8080
et n'écoute plus 127.0.0.1 en mode LAN. Ouvrir directement cette URL
sur le PC, sans tunnel, vérifier connexion mot de passe et certificat
sans alerte (sinon ne pas ignorer l'alerte). Quitter la session navigateur
avant le probe ; celui-ci renouvelle l'unique session.

Pour qualifier l'ensemble sur robot, roue motrice dégagée, support stable,
zone libre, opérateur présent, aucun follower ni SBE, aucun autre
émetteur de commandes, lancer une seule fois :

```bash
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_phase3b2.py --exercise 2>&1 | tee /tmp/qbo_interface_phase3b2.log
echo "Code retour : ${PIPESTATUS[0]}"
```

Il demande confirmation OUI et le mot de passe sans affichage. Sans
--exercise, contrôle HTTPS/STATUS en lecture seule (22 contrôles attendus).
Avec --exercise : 47 contrôles attendus, authentification, refus des
requêtes invalides et WS, STATUS des cinq profils, START dans l'ordre
MINIMAL -> VOICE_OUTPUT -> VOICE_INPUT -> CONVERSATION_ENGINE -> VISION,
refus STOP MINIMAL avec dépendants, STOP des dépendants en ordre inverse,
RESTART MINIMAL avec nouveau PID launch, STOP MINIMAL, IDLE et déconnexion.
Chaque étape attend réponse et diagnostic correspondant ; aucun
retry ni arrêt improvisé sur erreur, interrompre et examiner le manager.
Ce n'est pas une qualification fonctionnelle des capacités matérielles.
Sécurité préalable obligatoire, aucun follower ni mouvement volontaire.
Si une condition n'est pas satisfaite, ne pas utiliser --exercise.
Après probe, se connecter dans le navigateur, contrôler visuellement
les boutons, réponse et état, (test manuel MINIMAL possible si sécurité
préalable respectée), terminer IDLE. Arrêter manager et interface Ctrl+C,
vérifier le graphe ROS, le listener et les processus résiduels.
Ne pas transmettre le mot de passe/la clé TLS/jeton.

Retour arrière : interface arrêtée, déplacer (ne pas supprimer) le
dossier `~/.config/qbo_interface/lan` vers un nom de sauvegarde hors dépôt,
relancer : loopback HTTP/tunnel et clé existante. Ne pas déplacer le
marqueur d'incertitude. Si abandon définitif du LAN, retirer la CA dédiée
du magasin de confiance du PC. Aucune modification du pare-feu, serveur
systemd ou routeur dans ce commit. Activation systemd après qualification.

### Vérifications hors robot

92/92 Python, 21/21 JavaScript ; vrai HTTPS et client ManageProfile
simulé : probe groupé --exercise 47/47, retour IDLE, nouveau PID simulé.
Création de la CA/certificat par le script avec adresse et saisie
simulées, vérification OpenSSL de chaîne et SAN, empreinte et configuration
privée, installation wheel et assets. Tests réels Colcon/Jetson/DDS,
navigateur PC et matériel non revendiqués avant retours Qbo.

### Résultats réels du probe groupé 3B — 2026-12-27

Commit qualifié : `7dd1f87` (correctifs OpenSSL/Origin inclus).
Journal opérateur `qbo_interface_phase3b2.log` et retour navigateur.

- Connexion HTTPS directe sur réseau domestique et certificat accepté,
  sans tunnel SSH ; accès anonyme dashboard, assets, API et WS interdit.
  Mot de passe erroné, Origin incorrect, confirmation absente, NAVIGATION
  et champs supplémentaires refusés ; accès légitime autorisé.
- Cinq STATUS réussis en IDLE, cinq START réussis et confirmés par
  diagnostics RUNNING. STOP MINIMAL avec quatre dépendants refusé
  nativement (HTTP 200, success=false), MINIMAL reste RUNNING.
- STOP VISION, CONVERSATION_ENGINE, VOICE_INPUT, VOICE_OUTPUT réussis
  et NOT_TRACKED observés ; RESTART MINIMAL réussi (probe vérifie un
  PID launch différent, sans publier les numéros), STOP MINIMAL réussi.
  Retour IDLE 0/5 et déconnexion avec accès révoqué.
- Total : **47/47**, code retour 0 déclaré par l'opérateur. Aucun SBE
  ou follower demandé ; conditions physiques confirmées avant le probe.
  La qualification porte sur interface, service et états des processus
  launch, et non sur disponibilité de toutes capacités matérielles.
  Le contrôle de résidus, le graphe final et les temps réels d'arrêt
  ne sont pas joints au journal. La capture montre également MINIMAL
  RUNNING 1/5 à un autre instant, avec la dernière consultation STOPPED
  datée : état courant et résultat historique distincts.
- Trois fichiers temporaires launch_params transmis : caméra USB
  640x480/30 Hz et calibration, tracker start_enabled=true avec debug
  image false (le launch VISION nominal exclut le follower),
  chemin du dictionnaire de prononciation PicoTTS. Il ne s'agit pas
  d'erreurs ni d'éléments de qualification indépendante des capacités.

### Évolutions UX à prévoir ultérieurement (hors qualification actuelle)

Demandes de l'opérateur : compte utilisateur identifiable, modification
de mot de passe depuis l'interface (avec vérification du mot de passe
actuel, dérivation et révocation des sessions), panneau « Accès maintenance »
repliable et déconnexion moins exposée aux clics accidentels, espace
pour informations de compte/maintenance. Durée de session configurable
et option « Rester connecté » avec expiration et révocation à définir
(pas d'autorisation de commande illimitée sans contrôle). Actuellement
session LAN absolue de 30 min, pas de renouvellement automatique ;
nouvelle connexion/probe révoque l'ancienne session, relance serveur
révoque toutes les sessions. Serveur indépendant des sessions. Les
modifications UX/authentification seront qualifiées séparément et ne
sont pas des prérequis du démarrage systemd.

## Phase 4 — Démarrage systemd (2026-12-27)

Architecture validée par l'opérateur : deux services système autonomes
sous qbo-v2, sans timer, sans SBE ni profil matériel automatique.
Le manager démarre via qbo_startup.launch.py (IDLE 0/5) et l'interface
via qbo_interface.launch.py (HTTPS direct, configuration privée
inchangée). Le serveur reste accessible même si le manager est arrêté.
[Unité web versionnée](systemd/qbo_interface.service) et
[unité manager](../qbo_bringup/systemd/qbo_bringup.service).
Sourçage explicite Humble/usb_cam/qbo_ws, domaine nominal 0, noninteractive,
SIGINT et KillMode=mixed, restart après 10 s et journald. Le compte
UID 1000 utilise PulseAudio natif ; maintien du gestionnaire utilisateur
par linger et socket audio, sans imposer de session graphique.
Le protocole d'installation, sauvegarde, qualification des cinq
profils et arrêt ordonné, activation après accord, démarrage contrôlé,
journaux et retour arrière est centralisé dans
[Systemd_setup.md](../qbo_bringup/Systemd_setup.md). Ne pas créer de
deuxième exemplaire des nodes via lancement manuel. Aucun code de
contrôleur modifié. Vérifications statiques des deux unités et commandes
bash réussies.

Résultats réels : cinq profils sous service manager, 18 nodes simultanés ;
capture et transcription Whisper observées, arrêt ordonné des cinq en
3,743 s, interface toujours accessible, retour à deux nodes après relance.
Les deux services ont été activés, ancien timer disabled. Premier
redémarrage KO (cycle d'ordre jtop avec multi-user.target, confirmé par
systemd-analyze verify sur Qbo). Correctif `d878717` : retrait de la
seule attente de jtop, sans toucher à jtop ni au code ROS. Redémarrage
Linux suivant : deux services active, deux nodes, IDLE 0/5 déclaré ;
START MINIMAL depuis l'interface confirmé par 12 nodes. Les premières
traces de probe montrent 6/7 (connexion interrompue, cause non déterminée)
puis 14/15 (MINIMAL actif pendant l'essai à froid, précondition IDLE
non satisfaite). L'opérateur confirme avoir demandé START MINIMAL
manuellement après le démarrage à froid : aucun profil restauré ou
démarré automatiquement dans cet essai. Après arrêt de MINIMAL, mise
à jour du bandeau et relance du serveur, le dernier journal terminal
sur `5e65906` confirme uniquement les deux nodes attendus et **22/22**
contrôles HTTPS/STATUS en IDLE : cinq profils stoppés, interlocks prêts,
NAVIGATION refusé, aucune mutation valide envoyée, accès révoqué à la
déconnexion. Le code retour n'est pas imprimé dans cet extrait.
Démarrage et arrêt nominaux systemd qualifiés sur Qbo, validation et
fusion autorisées. Les essais électriques spécifiques QBoard3, l'audio
sans session graphique, la persistance des journaux entre boots et la
disponibilité fonctionnelle exhaustive des capacités restent à qualifier
si requis. Se référer à Systemd_setup.md pour les mesures et détails.

### Présentation en développement

Le bandeau affiche désormais « En cours de développement » plutôt que
le numéro de phase ; la mention WebSocket en Lecture seule, pilotage
technique authentifié des profils et commandes matérielles historiques
désactivées reste inchangée. Aucun changement de fonctionnalité,
de sécurité ni de version d'installation. Le test HTTP vérifie le nouveau
libellé et l'absence de « Phase 3B » dans la page. Tests hors robot du
bandeau et de non-régression : 94/94 Python et 21/21 JavaScript.

## Tests automatisés hors robot

Résultats 3A avant qualification Qbo : 68/68 tests Python, 16/16 JS,
probes 1 (18/18), 2A (13/13), 2C absent (8/8) et 3A
(absent, idle, stale, idle : 9/9 chacun) avec ROS simulé.
Installation Python locale vérifiée ; qualification Qbo 3A ensuite
réalisée, voir résultats ci-dessus.

```bash
cd ~/qbo_ws/src/qbo_interface
python3 -m unittest discover -s test -p 'test_phase*.py' -v
```

Le test frontend facultatif (Node.js >= 18) :

```bash
node --test test/test_phase1_dashboard.js test/test_phase3b1_maintenance.js
```

Les tests HTTP/WebSocket utilisent aiohttp et des données synthétiques, sans
ROS ni matériel. Ils ne constituent pas une qualification du robot.
Les tests de phase 1 ne valident pas encore la supervision des diagnostics,
l'authentification réseau, le pilotage des profils ni systemd.

## Journal Qbo — qualification du 30 décembre 2026

Le panneau historique de 14 événements est remplacé au bas du Dashboard
par le journal filtrable Listen, AIML, SBE, Énergie, Synthèse vocale.
Les compteurs historiques restent distincts. Aucune refonte de
Bringup, des diagnostics natifs ni de leurs commandes.

- Direct : jusqu'à 120 transitions techniques reçues depuis le démarrage
  de l'interface (cache existant de diagnostics, plus décision énergie
  SBE facultative, sans texte). Aucun heartbeat répété ; perte de décision
  après 3 s de réception. Ces événements sont des observations de
  l'interface, pas une preuve de l'état physique ou de l'identité DDS.
- Mémoire : les 120 derniers événements de dialogue écrits par le SBE
  dans `~/.local/share/qbo/dialogue/dialogue.sqlite3`, schéma QBOD v1.
  Actualisation des métadonnées toutes les 5 s environ en vue récente
  lorsque la page est visible, ou manuellement. Choisir un échange pour
  relire jusqu'à 256 événements par ordre d'insertion (fenêtre bornée
  signalée). Le journal récent est ordonné selon les dates UTC qualifiées ;
  une date non qualifiée est signalée, jamais convertie en 1970 plausible.
  Le contexte énergie est celui enregistré pendant l'échange, pas l'état
  actuel. Le délai AIML demandé est distinct du délai planifié attesté
  par le suivi de recharge corrélé ; les épisodes et réponses liés
  sont consultables via leurs identifiants. TTS confirmé ne prouve pas
  l'audibilité physique.
- Confidentialité : métadonnées seules par défaut, aucune colonne de
  transcription lue dans cette vue. « Afficher le texte » est une demande
  explicite pour **un échange**. « Masquer le texte », changement
  d'échange, déconnexion ou perte de connexion effacent le texte de la
  vue. La copie nécessite un clic : sélectionner les lignes à copier
  ou copier la vue filtrée (Tous pour l'échange entier). Les données
  privées affichées seront incluses dans cette copie ; masquer le texte
  avant de partager une trace ; le masquage n'est pas une anonymisation.
  Les IDs de corrélation sont
  conservés dans la trace, à retirer si non nécessaires au diagnostic.
- Aucun stockage d'interface ajouté, aucun abonnement à /listen ou
  /rosout, aucun audio ni texte ambiant, aucune publication ou commande
  supplémentaire. Lecture SQLite mode=ro/query_only, propriétaire et
  permissions privées vérifiés, schéma incompatible ou fichier absent
  signalé sans tentative de migration, chemins non fournis par HTTP.
  Le SBE peut être arrêté : la mémoire déjà écrite reste consultable
  et le journal natif continue si les diagnostics sont présents.
  La mémoire est réservée à l'accès HTTPS LAN authentifié existant
  (session, origine exacte, no-store). HTTP loopback conserve uniquement
  la chronologie technique. Les délais de rétention restent ceux du SBE.

### Installation ciblée sur Qbo et qualification

Robot immobilisé ; ne pas relancer Bringup ni SBE, ne pas changer les profils.
Pour déployer cette évolution ou reproduire la qualification, compiler
uniquement l'interface sans symlink-install :

```bash
cd ~/qbo_ws
colcon build --packages-select qbo_interface
source install/setup.bash
sudo systemctl restart qbo_interface.service
systemctl is-active qbo_interface qbo_bringup qbo_social_energy
cd ~/qbo_ws/src/qbo_interface
python3 scripts/probe_journal.py
```

Le probe HTTPS utilise la CA et le mot de passe existants, remplace
l'unique session web, puis se déconnecte. Aucune mutation de profil
ni demande de texte privé ; 12 contrôles PASS attendus si un échange
est présent. Reconnecter ensuite le navigateur (Ctrl+F5 si nécessaire).

1. Faire un échange habituel (« Qbo, quel est ton état énergétique ? »).
   Attendre l'écriture mémoire et la prochaine actualisation ; vérifier
   Listen, AIML, SBE, énergie et TTS sans texte affiché.
2. Choisir l'échange, sélectionner Tous, vérifier les identifiants
   et le déroulement. Consulter un épisode de recharge déjà enregistré
   pour comparer délai demandé et délai planifié (sans provoquer
   une batterie faible). Afficher volontairement le texte, masquer,
   vérifier qu'un autre échange n'affiche aucun texte automatiquement.
3. Copier une sélection puis l'échange filtré avec le texte masqué.
   Vérifier localement le presse-papiers ; ne transmettre aucun texte
   privé, identifiant ou information personnelle non nécessaire.
4. Vérifier les panneaux diagnostics et Bringup, les profils déjà
   actifs et l'absence de nouvelles commandes. Ne pas arrêter les
   profils pour cette qualification ; absence du SBE et de la mémoire
   déjà testées hors robot.

Tests locaux : 118/118 Python (dont vrais échanges HTTP/HTTPS avec
base et ROS simulés), 26/26 JavaScript (DOM/clipboard simulés), interface
lectrice testée avec le véritable writer SBE source en SQLite temporaire
pendant et après sa fermeture.

**Qualification réelle du 30 décembre 2026 sur `d5b0ef8` : PASS.**
Compilation réussie, trois services actifs, probe HTTPS 12/12,
journal fonctionnel dans le navigateur confirmé par l'opérateur.
Les affichages de texte privé et la copie ne sont pas exercés par le
probe ; leur contrôle détaillé sur navigateur réel n'est pas fourni
séparément. Les ajustements ergonomiques seront traités ultérieurement.
Fusion sur main autorisée par l'opérateur ; voir [AUDIT.md](AUDIT.md).
