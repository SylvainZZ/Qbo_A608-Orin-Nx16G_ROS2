# Configuration des règles UDEV pour Qbo

Version 1.3 — 25/12/2026. Document de référence unique, fusionnant le guide
initial et les compléments de la V1.2 (21/03/2026). Les règles série/caméra
existantes sont conservées ; les règles ReSpeaker et hub Genesys sont ajoutées
et qualifiées sur A608 / Orin NX.

## 🔄 Introduction
Dans un projet robotique comme **Qbo**, il est crucial que les périphériques connectés en USB (Arduino, Lidar, interfaces série) aient des noms stables dans `/dev/`. Par défaut, Linux assigne des noms dynamiques tels que `/dev/ttyUSB0`, `/dev/ttyUSB1`, etc., qui peuvent changer à chaque redémarrage.

Pour éviter ce comportement, on utilise des **règles UDEV** permettant de créer des liens symboliques stables basés sur l'identité ou le chemin physique du périphérique.

---

## ✅ Objectifs
- Assigner un nom stable à chaque périphérique USB utilisé par Qbo.
- Garantir un fonctionnement prévisible au démarrage.

---

## Principes UDEV et latence des ports série

Les règles peuvent identifier un périphérique par idVendor/idProduct, numéro
de série, chemin physique (KERNELS) et sous-système. Elles permettent de créer
un lien symbolique (SYMLINK), régler les permissions (MODE/GROUP) et exécuter
une action (RUN+=). Préférer un numéro de série unique lorsqu'il existe ; un
chemin physique reste une solution lorsque les identifiants sont identiques.

Les règles FTDI de Qbo règlent `latency_timer` à 1 ms au lieu du délai par
défaut typiquement de 16 ms. Cela réduit le délai de vidage des petits
paquets série, au prix d'une sollicitation CPU/USB potentiellement accrue.
Le gain de bout en bout n'est pas garanti et l'attribut dépend du pilote
(notamment FTDI ; ne pas supposer sa présence sur CP210x ou CH341).

Vérifier sur les équipements réellement connectés :

```bash
ls /sys/bus/usb-serial/devices/
for d in /sys/bus/usb-serial/devices/*; do
  [ -d "$d" ] || continue
  printf '%s: ' "$d"
  cat "$d/latency_timer" 2>/dev/null || echo "NOT SUPPORTED"
done
```

Les règles existantes sont conservées à l'identique ; pour un nouveau
périphérique, contrôler la présence de l'attribut avant d'appliquer ce
réglage. Le fichier est prévu pour les identifiants et chemins du robot Qbo,
pas pour tous les systèmes USB.

---

## ✍️ Étapes de configuration

### 1. Créer le fichier de règles en fonction des retours sur les commandes suivantes pour identifier les ports, KERNEL et ATTRS

```bash
lsusb

# Remplacer /dev/ttyUSB0 par le périphérique à identifier

udevadm info -a -n /dev/ttyUSB0 | grep -E 'ATTRS{idVendor}|ATTRS{idProduct}|ATTRS{serial}'
```

```bash
sudo adduser $USER dialout
sudo nano /etc/udev/rules.d/99-usb-serial.rules
```

### 2. Coller les règles suivantes (adaptées à ton nouveau PC)

```udev
# ttyQboard2 (USB0) par chemin physique
SUBSYSTEM=="tty", KERNEL=="ttyUSB*", KERNELS=="1-2.2:1.0", \
  SYMLINK+="ttyQboard2", MODE="0666", GROUP="dialout", \
  RUN+="/bin/sh -c 'echo 1 > /sys/bus/usb-serial/devices/%k/latency_timer'"

# ttyDmx (USB1) par chemin physique
SUBSYSTEM=="tty", KERNEL=="ttyUSB*", KERNELS=="1-2.2:1.1", \
  SYMLINK+="ttyDmx", MODE="0666", GROUP="dialout", \
  RUN+="/bin/sh -c 'echo 1 > /sys/bus/usb-serial/devices/%k/latency_timer'"

# ttyQboard1 (USB2) identifié par idProduct
SUBSYSTEM=="tty", ATTRS{idProduct}=="6001", \
  SYMLINK+="ttyQboard1", MODE="0666", GROUP="dialout", \
  RUN+="/bin/sh -c 'echo 1 > /sys/bus/usb-serial/devices/%k/latency_timer'"

# ttyLidar
SUBSYSTEM=="tty", ATTRS{idProduct}=="ea60", \
  SYMLINK+="ttyLidar", MODE="0666", GROUP="dialout", \
  RUN+="/bin/sh -c 'echo 1 > /sys/bus/usb-serial/devices/%k/latency_timer'"

# cam_usb
SUBSYSTEM=="video4linux", \
  ATTRS{idVendor}=="32e4", ATTRS{idProduct}=="0577", \
  ATTRS{serial}=="01.00.00", \
  ATTR{index}=="0", \
  SYMLINK+="cam_usb"

# ReSpeaker XVF3800 - USB Control
SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", \
  ATTR{idVendor}=="2886", ATTR{idProduct}=="001a", \
  MODE="0660", GROUP="dialout"

# Qbo - Genesys Logic USB2.1 Hub
# Disable runtime autosuspend to prevent USB hotplug failures
ACTION=="add", SUBSYSTEM=="usb", ENV{DEVTYPE}=="usb_device", ATTR{idVendor}=="05e3", ATTR{idProduct}=="0610", TEST=="power/control", ATTR{power/control}="on"
```

---

## ReSpeaker XVF3800 — accès au contrôle USB

Le XVF3800 est identifié par PyUSB via le couple VID/PID 2886:001a. Aucun lien /dev/tty* supplémentaire n'est nécessaire : la règle ci-dessus autorise l'accès au périphérique USB au groupe dialout déjà utilisé par Qbo.

Sur Ubuntu 22.04 / Jetson Orin NX, installer la dépendance système sans modifier le venv Whisper :

```bash
sudo apt install python3-usb
/usr/bin/python3 -c "import usb; print(usb.__version__)"
groups
```

Pour appliquer uniquement la règle ReSpeaker, sans solliciter les autres périphériques, en dehors d'une conversation avec le robot :

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger --action=change \
  --subsystem-match=usb \
  --attr-match=idVendor=2886 \
  --attr-match=idProduct=001a
sudo udevadm settle
lsusb -d 2886:001a
ls -l $(lsusb -d 2886:001a | awk '{gsub(":", "", $4); print "/dev/bus/usb/"$2"/"$4}')
```

La règle est regroupée dans le fichier existant 99-usb-serial.rules ; ne pas créer de règle séparée pour le ReSpeaker. Ne pas lancer le contrôleur en root ni détacher snd-usb-audio.

Validation sur Qbo le 24/12/2026 :

- Lecture VERSION réussie sous l'utilisateur du robot après ajout de la règle, réponse initiale [0, 2, 0, 7].
- Mise à jour vers le firmware USB officiel 2.0.10 : VERSION (2, 0, 10), les dix commandes de contrôle interrogées répondent correctement.
- Test de coexistence avec Whisper : 600/600 lectures DOA_VALUE à 10 Hz sur 60 s, aucune erreur USB. Latences min/moyenne/P95/max : 0,61 / 0,82 / 1,04 / 1,65 ms.
- Diagnostic Listen après essai : OK, source XVF3800 vérifiée, capture active, compteurs de reconnexions, trames perdues et erreurs d'inférence à zéro. Reconnaissance vocale observée pendant les essais.
- Réserve : l'identifiant du flux était 1 lors du premier relevé et 3 au relevé final, avec un temps de chargement du modèle différent ; ces instantanés ne prouvent pas la continuité d'un même processus Listen entre tous les essais. La reprise USB a depuis été qualifiée le 25/12/2026 avec la V0.2.2 (voir ci-dessous).

---

## Hub Genesys Logic — reconnexion USB

Incident du 25/12/2026 sur la carte A608 / Orin NX (JetPack 6.1) :
hub USB2.1 Genesys Logic 05e3:0610 à l'adresse **1-2.4** lors du diagnostic,
en aval du hub Realtek. ReSpeaker absent de lsusb après rebranchement,
caméra physiquement débranchée mais toujours déclarée par Linux.
Les lectures sysfs indiquaient control=auto, runtime_status=suspended,
autosuspend_delay_ms=0. Les ports étaient alimentés sans connexion
déclarée par le hub. Ne pas conclure à une panne de qbo_listen :
l'arrêt de Listen a coïncidé avec la détection tardive de la déconnexion
de la caméra, mais ne démontre pas de causalité.

Correctif temporaire réalisé, sans redémarrage :

```bash
echo on | sudo tee /sys/bus/usb/devices/1-2.4/power/control
grep -H . /sys/bus/usb/devices/1-2.4/power/{control,runtime_status,autosuspend_delay_ms}
lsusb -d 2886:001a
```

Le kernel a réinitialisé la caméra et réénuméré le XVF3800 sur 1-2.4.4.
Listen a ensuite repris automatiquement sa capture et Whisper après
un cycle de déconnexion/reconnexion. Ce résultat soutient la piste
runtime PM, sans isoler définitivement la cause entre hub et pilote.
La V0.2.1 du contrôleur traite séparément la reconnexion et le mode LED.

Pour pérenniser, ajouter uniquement la règle Genesys ci-dessus au fichier
existant /etc/udev/rules.d/99-usb-serial.rules (ne pas écraser les autres
règles), puis :

```bash
sudo udevadm control --reload-rules
```

ACTION=="add" appliquera la règle à la prochaine énumération du hub ou
au démarrage. Pour le hub actuellement connecté, conserver le réglage
temporaire via sysfs. Ne pas lancer un trigger USB général pendant les
essais ; ne pas réinitialiser les QBoards. La règle cible le VID/PID
du hub, pas un numéro de port variable ; elle s'applique à tout hub
05e3:0610 présent sur la machine. Elle ne modifie pas les droits USB,
les autres hubs, le firmware ou les paramètres de PulseAudio.

Après redémarrage, vérifier le chemin avec lsusb -t si nécessaire,
puis control=on et runtime_status=active. Retour du 25/12/2026 : Sylvain confirme le fonctionnement après arrêt complet
de la carte mère puis démarrage à froid, sans réapplication manuelle de la règle.
Avec V0.2.2, un premier cycle puis deux cycles consécutifs sur un essai de cinq
minutes ont rétabli le ReSpeaker, Listen/Whisper et le contrôle LED, sans
redémarrage applicatif. Pendant l'essai final : 3 connexions, 2 reconnexions,
0 erreur de journalisation et 10 Hz maintenus. Voir la qualification C1
[dans qbo_respeaker/README.md](../qbo_respeaker/README.md).
Ce test ne démontre ni l'absence de panne USB matérielle ni la fiabilité de
longue durée ; conserver la vérification sysfs lors d'un changement de hub. Pour revenir au comportement initial,
retirer uniquement la règle Genesys, recharger UDEV, puis remettre
power/control à auto sur le hub correspondant (hors essais).
Le maintien du hub actif peut augmenter légèrement sa consommation.

---

## Gestion des caméras USB

Une caméra UVC peut exposer plusieurs /dev/videoX (flux vidéo, métadonnées,
etc.). Le filtre ATTR{index}=="0" de la webcam Qbo sélectionne son flux
principal. Vérifier les index et le flux réellement utilisable avant de
transposer la règle à une autre caméra.

```bash
v4l2-ctl --list-devices
ls -l /dev/cam_usb
ls -l /dev/v4l/by-id/
ls -l /dev/v4l/by-path/
```

En dehors d'un autre accès caméra, vérifier les flux avec ffplay (adapter
les chemins à la liste v4l2) :

```bash
ffplay /dev/cam_usb
# Autres index si nécessaire : ffplay /dev/video6
```

La D435 expose plusieurs interfaces : conserver le driver ROS 2
realsense2_camera (et ses règles constructeur), sans lui appliquer le lien
personnalisé cam_usb. Vérifier la vitesse réellement négociée via
`lsusb -t` (480M = USB 2.0 High Speed, 5000M = USB 3.0 SuperSpeed,
10000M = SuperSpeedPlus). Pour identifier une caméra précise :
`udevadm info -a -n /dev/video6 | grep speed` (adapter le numéro).

---

## 🔄 Appliquer les changements

Recharger les règles :

```bash
sudo udevadm control --reload-rules
```

Les règles sont appliquées aux événements suivants. Préférer un redémarrage
planifié de Qbo ou une application ciblée hors utilisation du périphérique
(voir la procédure ReSpeaker ci-dessus). Un `sudo udevadm trigger` global
sollicite aussi les QBoards et les caméras : uniquement lors d'une installation
ou maintenance, robot immobile et contrôleurs arrêtés. La règle ACTION=="add"
du hub nécessite une nouvelle énumération ou l'application temporaire sysfs
décrite plus haut.

Vérifier les liens symboliques :
```bash
ls -l /dev/ttyQboard*
ls -l /dev/ttyDmx
ls -l /dev/ttyLidar
ls -l /dev/cam_usb
cat /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

Adapter ttyUSB0 au port FTDI identifié ; la valeur attendue est 1 ms.
Dans les paramètres ROS 2, utiliser les liens stables plutôt que les noms
dynamiques :

```yaml
port: /dev/ttyLidar
video_device: /dev/cam_usb
```

---

## 🔧 Astuces de débogage

- Test d'une règle :
  ```bash
  udevadm test /sys/class/tty/ttyUSB0
  ```

- Logs UDEV :
  ```bash
  journalctl -xe | grep tty
  ```

- Identifier le chemin physique :
  ```bash
  ls -l /dev/serial/by-path/
  ```

- Identifier les KERNELS :
  ```bash
  udevadm info -a -n /dev/ttyUSB0 | grep KERNELS
  ```

---

## Diagnostic USB complémentaire

```bash
udevadm info -q all -n /dev/ttyUSB0
ls -l /dev/tty* /dev/cam*
lsusb -t
sudo dmesg | grep -E 'tty|usb|serial'
```

Ces commandes permettent de retrouver les pilotes, les chemins physiques,
la vitesse négociée et les événements de branchement. Adapter les noms aux
périphériques réellement présents.

## 📄 Conclusion

Utiliser des liens symboliques stables, vérifier les attributs avant
d'adapter les règles, conserver les réglages de latence qualifiés et
éviter les noms dynamiques dans les paramètres ROS 2. Les étapes
ReSpeaker/hub sont spécifiques au matériel observé ; elles complètent les
règles série et caméra sans remplacer le travail du contrôleur ROS 2.
