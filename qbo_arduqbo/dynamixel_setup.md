# qbo_dynamixel — Mise en service et exploitation

Documentation V0.2.0 — 20 décembre 2026. Package ROS 2 `qbo_arduqbo` (version déclarée 0.1.4, inchangée), exécutable distinct `qbo_dynamixel`. Auteur historique : Sylvain Zwolinski. Licence BSD-3-Clause. Plateforme qualifiée pour les essais décrits : Jetson Orin NX 16 Go / A608, Ubuntu 22.04.5, JetPack 6.1, ROS 2 Humble.

La référence de code pour cette qualification est `0404eb0a97a8859fa8a7b698ad852f086b6d762a` (PR #6, lots 1 et 2). Voir [fiche d'audit V0.4.0](docs/audit_V0.4.0.md). La validation ne constitue pas une certification de sécurité ou une qualification électrique sous charge.

## Matériel et configuration de référence

Deux AX-18A installés en remplacement des AX-12 d'origine. Le bus Dynamixel passe par QBoard2 ; le firmware de QBoard2 n'a pas été modifié dans cette PR.

| Paramètre | PAN (`motor_1`) | TILT (`motor_2`) |
|---|---:|---:|
| Articulation | `head_pan_joint` | `head_tilt_joint` |
| ID | 1 | 8 |
| Modèle lu | 18 | 18 |
| Inversion | false | false |
| Neutre (ticks) | 530 | 520 |
| Limites ROS (degrés) | -70 à +70 | -30 à +20 |
| Limites internes observées (ticks CW/CCW) | 205/818 | 157/614 |
| Limite de couple configurée/lue | 800/800 | 800/800 |
| Vitesse maximale de commande | 2 rad/s | 2 rad/s |

Port `/dev/ttyDmx` (lien udev), débit 1 000 000 bit/s, protocole **1.0**. Le code est prévu pour les modèles AX 12/18 en mode articulaire ; seuls les AX-18A ont fait l'objet des présents essais. Le handler Workbench est fixé au protocole 1.0, même si le programme principal accepte 2.0 en paramètre : ne pas utiliser 2.0 sans évolution validée.

Le fichier de référence est [config/dynamixel_config.yaml](config/dynamixel_config.yaml) (pas de deuxième copie de la configuration). Les marges logicielles sont contenues dans les limites internes observées, mais ne certifient pas l'absence de collision avec la coque ou les câbles. Les seuils de diagnostic tension 9–12 V et température 65 °C sont des avertissements, pas des interverrouillages.

## Interfaces ROS 2

| Interface | Type | Direction |
|---|---|---|
| `/cmd_joints` | `sensor_msgs/msg/JointState` | entrée |
| `/joint_states` | `sensor_msgs/msg/JointState` | sortie, consigne 15 Hz |
| `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray` | sortie, environ 1 Hz observé |
| `/tf` | `tf2_msgs/msg/TFMessage` | sortie |
| `/head_pan_joint/torque_enable` | `qbo_msgs/srv/TorqueEnable` | service |
| `/head_tilt_joint/torque_enable` | `qbo_msgs/srv/TorqueEnable` | service |

Les champs `position` et `velocity` publiés sont des mesures converties en rad et rad/s. `effort` est vide ; le registre de charge relative ne mesure ni le couple en N·m ni le courant. Si une position est invalide, le vecteur d'états et les deux TF de cette itération ne sont pas publiés. Si seule la vitesse est invalide, son tableau est vide. Un consommateur doit gérer ces absences et la fraîcheur des données. Il n'existe pas de publication `/dynamixel_state` dans le contrôleur actuel.

TF publiées directement : `base_link → base_pan_link` (translation 0,045 / 0 / 0,350 m ; rotation Z), puis `base_pan_link → head_tilt_link` (translation nulle ; rotation Y). Cohérence numérique statique observée ; unicité des broadcasters et géométrie complète à vérifier avec l'URDF et la vision.

## Commandes et couple

- Noms connus, uniques, taille position identique à name, vitesses soit absentes soit de même taille ; aucune valeur non finie, aucune vitesse négative. Un message mal formé est rejeté avant toute écriture.
- Vitesse absente : 1 rad/s par défaut. Vitesse explicite 0 : aucune nouvelle commande pour cet axe, pas un arrêt ni une annulation de la dernière consigne. Les autres axes valides peuvent être exécutés. Les vitesses positives sont limitées et converties au pas AX (~0,111 tr/min par compte) ; le minimum non nul est un compte. Le registre Moving_Speed à 0 signifie vitesse maximale en mode articulaire : il n'est jamais écrit par le garde de commande.
- Position bornée à l'intersection des limites logicielles et des limites internes lues ; arrondi en ticks. Vitesse écrite avant position, puis activation du couple si nécessaire. Plusieurs axes sont exécutés séquentiellement, ce n'est pas une transaction matérielle atomique. La limite de couple est vérifiée ; elle n'est plus réécrite à chaque mouvement.
- Au démarrage, validation du mode et du couple. Si le couple est déjà actif, le neutre peut être commandé à 0,8 rad/s ; si le couple est désactivé, aucun réveil automatique de démarrage. Aucun mouvement ne doit être attendu sans préparation de la zone mécanique : un état actif au démarrage reste possible.
- `auto_torque_off=true` : après 20 s sans commande acceptée, vérification puis désactivation du couple (contrôle toutes les 500 ms, horloge monotone). Une nouvelle commande valide peut réveiller un axe en veille ; une commande acceptée entretient le délai de la tête, sans réveiller l'autre axe à elle seule. `auto_torque_off=false` : pas de veille automatique ni de réveil sur commande d'un axe déjà désactivé ; utiliser le service explicite.
- Service manuel `false` : verrouille l'axe contre les commandes de mouvement ; `true` : si désactivé, lit la position actuelle, prépare une consigne de maintien puis réactive le couple. Refus si la position est hors limites ou l'état n'est pas fiable. Le verrou manuel est en mémoire du processus : après redémarrage, l'état matériel désactivé est préservé au démarrage, mais un nouvel ordre peut réveiller l'axe si la veille automatique est activée.
- Écriture ambiguë : pas de poursuite de la séquence, tentative de désactivation du couple et relecture, défaut verrouillé en mémoire jusqu'au redémarrage après diagnostic. Un ACK ne constitue pas une preuve d'arrêt mécanique. Le TILT peut bouger sous son poids lorsque le couple est désactivé. Ne jamais utiliser cette fonction comme arrêt d'urgence certifié, ni redémarrer pour masquer un défaut non résolu.

## Installation et mise en service

Sur Qbo, les dépendances sont déjà installées. Sur une installation neuve ROS2 Humble, utiliser `rosdep install --from-paths src --ignore-src -r -y` après avoir vérifié l'environnement et les sources du workspace. Le SDK Python (si utilisé séparément pour une lecture du bus) nécessite `python3-serial`. Le contrôle C++ utilise `dynamixel_workbench_toolbox`. Ne pas ouvrir le port simultanément depuis un autre outil et le contrôleur.

```bash
ls -l /dev/ttyDmx
fuser /dev/ttyDmx
cd ~/qbo_ws
# Terminal neuf : charger uniquement Humble avant compilation.
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select qbo_arduqbo
source install/setup.bash
cd ~/qbo_ws/build/qbo_arduqbo
ctest --output-on-failure -R 'test_sensor_snapshot|test_base_command_guard|test_odometry_velocity|test_dynamixel_feedback|test_dynamixel_command_guard'
```

Avant lancement : aucun autre node de commande actif, zone de débattement dégagée, alimentation adéquate vérifiée, possibilité de couper l'alimentation et de soutenir la tête sans l'immobiliser en force. Les mesures de tension internes au repos (9,1–9,2 V) laissent peu de marge vis-à-vis du minimum constructeur de 9 V. Mesurer sous charge et vérifier la capacité du régulateur avant les scénarios prolongés ; ne pas augmenter la tension sans qualification de QBoard2 et de ses autres composants.

```bash
cd ~/qbo_ws
source install/setup.bash
ros2 run qbo_arduqbo qbo_dynamixel --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/dynamixel_config.yaml
```

Dans un autre terminal sourcé :

```bash
ros2 topic echo /joint_states --once
ros2 topic echo /diagnostics --once
timeout 8s ros2 topic hz /joint_states
timeout 5s ros2 run tf2_ros tf2_echo base_link base_pan_link
timeout 5s ros2 run tf2_ros tf2_echo base_pan_link head_tilt_link
```

Les essais de commande doivent rester supervisés, avec des déplacements faibles. Exemple PAN (0,15 rad, 0,3 rad/s), puis retour neutre distinct :

```bash
ros2 topic pub --once /cmd_joints sensor_msgs/msg/JointState \
  "{name: ['head_pan_joint'], position: [0.15], velocity: [0.3]}"
# Vérifier position, couple, diagnostic avant un autre ordre.
ros2 topic pub --once /cmd_joints sensor_msgs/msg/JointState \
  "{name: ['head_pan_joint'], position: [0.0], velocity: [0.3]}"
```

Verrouillage manuel du PAN (tête soutenable) et réactivation explicite uniquement si la zone est dégagée :

```bash
ros2 service call /head_pan_joint/torque_enable qbo_msgs/srv/TorqueEnable '{torque_enable: false}'
ros2 service call /head_pan_joint/torque_enable qbo_msgs/srv/TorqueEnable '{torque_enable: true}'
```

## Paramètres et diagnostics

`auto_torque_off` et `auto_torque_off_timeout` restent dynamiques ; le timeout doit être un double positif et fini. Les paramètres `min_angle_degrees`, `max_angle_degrees`, `neutral`, `torque_limit` sont modifiables individuellement avec un moteur initialisé et son couple désactivé. Utiliser les clés YAML `dynamixel.motors.motor_1.*` et `motor_2.*` ; les anciennes clés par nom d'articulation sont reconnues par le callback, mais les clés YAML sont la référence persistante. Les autres paramètres moteur exigent la modification du YAML et un redémarrage. Ne pas modifier le neutre ou les débattements sans qualification mécanique. Le paramètre `dynamixel_state_rate_hz` présent dans le YAML n'est pas appliqué explicitement à l'Updater actuel ; le taux de diagnostic observé est celui de l'Updater.

En fonctionnement nominal : `Operating Mode = AX joint`, `Register Read Errors = None`, `Position Feedback` et `Speed Feedback = Valid`. `Torque Enabled` rapporte le registre physique ; `Torque Enabled (software)` le dernier état logiciel connu. `Last Command Error`, `Command Fault Latched`, `Manual Torque Disable` distinguent défaut et arrêt manuel. `Estimated Power` est volontairement `Unavailable`; `Load (%)` et `Load Direction` décrivent le registre de charge relative, pas une puissance mesurée.

En cas de défaut, relever les deux entrées de `/diagnostics` et les logs avant intervention. Ne pas contourner les limites ou réarmer automatiquement. Un diagnostic nominal à 1 Hz ne prouve pas l'absence de transitoires électriques, de pertes de trames ou de conditions dangereuses.

Référence constructeur : [ROBOTIS e-Manual AX-18A](https://emanual.robotis.com/docs/en/dxl/ax/ax-18a/) (table des registres, tension 9–12 V, 11,1 V recommandée). Documentation et tests ROS 2 propres au projet : [audit](docs/audit_V0.4.0.md).
