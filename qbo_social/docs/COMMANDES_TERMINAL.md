# Qbo – SBE énergétique : commandes terminal

Référence d'exploitation D4. Les essais physiques sont réservés à un
opérateur présent, Qbo immobile, roues dégagées/inhibition. NAVIGATION
et recharge automatique restent désactivées. Exécuter les commandes
dans un terminal du robot. Les commandes de lecture ne modifient pas
l'état des services ni des profils.

## 1. Environnement

```bash
cd ~/qbo_ws
source /opt/ros/humble/setup.bash
source ~/qbo_usb_cam_ws/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
```

## 2. Services et graphe (lecture)

```bash
systemctl is-active qbo_social_energy qbo_bringup qbo_interface
systemctl is-enabled qbo_social_energy qbo_bringup qbo_interface
ros2 node list
ros2 service list
ros2 topic list
journalctl -b -u qbo_social_energy.service -n 100 --no-pager
journalctl -b -u qbo_bringup.service -n 100 --no-pager
journalctl -b -u qbo_interface.service -n 50 --no-pager
journalctl -b -u qbo_bringup.service --no-pager | grep -E 'MINIMAL boot admission|MINIMAL bootstrap authorization consumed|Profile MINIMAL'
```

ARMED_THIS_BOOT = autorisation automatique de départ ; origin=BOOT =
consommation par demande SBE. LAUNCH_CONFIRMED = lancement confirmé,
pas preuve d'état matériel. ALREADY_CLAIMED_THIS_BOOT après redémarrage
manager = non-relance préservée.

## 3. Énergie réelle et décision (lecture)

```bash
ros2 topic echo /qbo_social/energy_state --once
ros2 topic echo /qbo_social/energy_decision --once
ros2 topic echo /qbo_social/energy_behavior --once
ros2 topic echo /diagnostics
ros2 topic echo /qbo_social/energy_proposal
ros2 topic echo /qbo_social/bootstrap_result
```

Ctrl+C arrête uniquement l'observateur. Les deux derniers topics
n'émettent que lors d'une intention/transition : l'attente de messages
n'est pas nécessairement un défaut. NORMAL = fonctionnement batterie,
CHARGING = charge déclarée, EXTERNAL_POWER = charge complète déclarée,
LOW_BATTERY = demande de recharge selon contexte, CRITICAL = attention
immédiate, ENERGY_SAVING = recommandation, INSUFFICIENT_INFORMATION =
données indisponibles ou incohérentes. Aucun SOC/durée/courant de
batterie non mesuré ne doit être interprété comme zéro.

## 4. Contrôles installés (lecture sauf armement explicite)

```bash
ros2 run qbo_social energy_runtime_check --help
ros2 run qbo_social energy_runtime_check --seconds 60
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-minimal
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-charging
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --wait-ready 210
```

--expect-minimal = batterie NORMAL ; --expect-charging = CHARGING
déclaré ; --expect-operating = NORMAL, CHARGING ou EXTERNAL_POWER.
Tous les modes d'attente nominale exigent MINIMAL seul. Un FAIL si le
mode physique attendu diffère est un échec du scénario, pas forcément
un défaut de décision SBE. --wait-ready ne crée aucun profil.

## 5. Mémoire persistante (lecture)

```bash
cd ~/qbo_ws/src/qbo_social
python3 -B scripts/energy_history_report.py --limit 10
python3 -B scripts/energy_history_report.py --db ~/.local/share/qbo/energy/energy.sqlite3 --limit 10
```

Base quotidienne : `~/.local/share/qbo/energy/energy.sqlite3`.
Qualification : audit_b3.sqlite3, audit_c1.sqlite3, distinctes.
Les moyennes d'échantillons Jetson ne sont pas pondérées dans le
temps ni représentatives de la puissance totale du robot.

## 6. Commandes de profil

Privilégier l'interface web authentifiée pour les mutations.
STATUS est passif :

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STATUS', target_nodes: []}"
```

Opérateur présent uniquement, en respectant les conditions de sûreté :
ces deux commandes sont des mutations techniques directes ROS ;
elles ne passent pas par la confirmation web. Ne pas lancer un
profil déjà actif ; vérifier STATUS et diagnostics, ne pas contourner
une incertitude ni une dépendance active.

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'START', target_nodes: []}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STOP', target_nodes: []}"
```

Un armement opérateur explicite D3 (MINIMAL absent, manager IDLE,
roues dégagées) :

```bash
ros2 run qbo_social energy_runtime_check --arm-minimal --seconds 60 --expect-operating
```

Ce contrôle peut autoriser un démarrage réel ; ne pas le lancer pour
un simple diagnostic ni après un FAIL sans avoir compris sa cause.
Pour annuler une éventuelle autorisation encore pendante (ne stoppe
pas un profil lancé) :

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'DISARM_MINIMAL_BOOTSTRAP', target_nodes: []}"
```

## 7. Cycle de vie des services (mutation)

```bash
sudo systemctl stop qbo_social_energy.service
sudo systemctl start qbo_social_energy.service
sudo systemctl restart qbo_social_energy.service
```

Le SBE et ses observations ne seront plus disponibles pendant l'arrêt.
Le Bringup conserve ses profils. Le redémarrage du SBE ne réarme pas
le boot. Redémarrer Bringup arrête les profils qu'il supervise : ne
faire qu'après retour IDLE et décision opérateur. L'interface reste
indépendante.

```bash
sudo systemctl restart qbo_interface.service
```

## 8. Démarrage automatique au boot

Installation et qualification décrites dans
[audit_sbe_energy_phase_d4.md](audit_sbe_energy_phase_d4.md).
Lecture de la configuration :

```bash
systemctl cat qbo_bringup.service
cat /proc/sys/kernel/random/boot_id
ls -l ~/.local/state/qbo_bringup/boot_claims/
```

Ne pas supprimer les claims. Pour suspendre le bootstrap automatique
au prochain boot, désarmer d'abord toute autorisation pendante
(commande section 6), puis supprimer uniquement le drop-in D4 :

```bash
sudo rm -f /etc/systemd/system/qbo_bringup.service.d/10-minimal-bootstrap.conf
sudo systemctl daemon-reload
```

Le manager restera opérationnel, et le web pourra toujours démarrer
MINIMAL manuellement. La suppression du drop-in n'altère pas à elle
seule l'environnement du manager déjà en cours ; ne pas le redémarrer
si des profils sont actifs. Réinstallation du drop-in et nouveau boot
seulement avec décision explicite de l'opérateur.

## 9. Mise à jour du code

Vérifier branche/commit avant compilation. Ne pas utiliser
--symlink-install sur cette installation (erreur --editable).
La compilation de packages installés utilisés par des services doit
se faire avec les composants concernés arrêtés, selon l'audit en cours.

```bash
cd ~/qbo_ws/src
git status --short --branch
git log -1 --oneline
git pull --ff-only --no-recurse-submodules
cd ~/qbo_ws
colcon build --packages-select qbo_bringup qbo_social
source install/setup.bash
```

Pour la suite, les annonces de recharge seront contrôlées par le SBE ;
à ce stade D4 ne fait ni annonce vocale, ni commande électrique.
