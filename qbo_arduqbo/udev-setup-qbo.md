# Configuration des règles UDEV pour Qbo

## 🔄 Introduction
Dans un projet robotique comme **Qbo**, il est crucial que les périphériques connectés en USB (Arduino, Lidar, interfaces série) aient des noms stables dans `/dev/`. Par défaut, Linux assigne des noms dynamiques tels que `/dev/ttyUSB0`, `/dev/ttyUSB1`, etc., qui peuvent changer à chaque redémarrage.

Pour éviter ce comportement, on utilise des **règles UDEV** permettant de créer des liens symboliques stables basés sur l'identité ou le chemin physique du périphérique.

---

## ✅ Objectifs
- Assigner un nom stable à chaque périphérique USB utilisé par Qbo.
- Garantir un fonctionnement prévisible au démarrage.

---

## ✍️ Étapes de configuration

### 1. Créer le fichier de règles en fonction des retours sur les commandes suivantes pour identifier les ports, KERNEL et ATTRS

```bash
lsusb

"Et sur le retour remplacer /dev/ttyUSB0 pour obtenir les informations"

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
- Réserve : l'identifiant du flux était 1 lors du premier relevé et 3 au relevé final, avec un temps de chargement du modèle différent ; ces instantanés ne prouvent pas la continuité d'un même processus Listen entre tous les essais. L'endurance et la reconnexion seront qualifiées en phase D.

---

## 🔄 Appliquer les changements

```bash
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Vérifier les liens symboliques :
```bash
ls -l /dev/ttyQboard*
ls -l /dev/ttyDmx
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

## 📄 Conclusion
Avec ces règles en place, les composants du robot Qbo auront des noms stables, permettant un démarrage fiable et reproductible à chaque redémarrage de la machine.
