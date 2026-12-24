# Qbo ReSpeaker XVF3800

Version 0.1.0 — qualification B3.1 (pas encore de node ROS 2 actif).

Plateforme cible : A608 / Jetson Orin NX, Ubuntu 22.04, ROS 2 Humble.
Firmware USB qualifié en phase A : 2.0.10. PyUSB système et règle UDEV
existante : [udev-setup-qbo.md](../qbo_arduqbo/udev-setup-qbo.md).

Depuis ~/qbo_ws/src, hors conversation et sans mouvement automatique :

```bash
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py status
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-basic
```

Le test LED B3.1 affiche Off, rouge, vert, bleu pendant quatre secondes chacun,
vérifie chaque écriture par relecture et restaure le mode et la couleur initiaux
si le périphérique est toujours accessible et le micro non coupé. Les écritures
sont limitées à LED_EFFECT et LED_COLOR. Aucune commande de mute, GPIO,
routage audio, sauvegarde flash ou reset USB. Si le mute est activé ou ne peut
être lu, les écritures sont bloquées et une restauration peut être impossible.
Ne pas actionner le bouton pendant l'essai sauf pour l'interrompre. Aucun flux
audio n'est ouvert ou enregistré.

Le résultat visuel doit être confirmé sur Qbo. Les phases B3.2/B3.3
(luminosité/vitesse/effets et LED individuelles) et B4 sont différées.
Aucune compilation n'est nécessaire pour l'outil autonome.

Tests unitaires simulés depuis ce package :

```bash
python3 -m unittest discover -s test -v
```

Le CLI sera également utilisable après compilation du package via
`ros2 run qbo_respeaker respeaker_probe led-basic`. Aucun contrôleur
ROS 2 ni lancement automatique n'est introduit à ce stade.

Référence protocole : [xvf_host.py officiel](https://github.com/respeaker/reSpeaker_XVF3800_USB_4MIC_ARRAY/blob/master/python_control/xvf_host.py).
