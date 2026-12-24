# Qbo ReSpeaker XVF3800

Version 0.1.0 — qualification B3.2 (pas encore de node ROS 2 actif).

Plateforme cible : A608 / Jetson Orin NX, Ubuntu 22.04, ROS 2 Humble.
Firmware USB qualifié en phase A : 2.0.10. PyUSB système et règle UDEV
existante : [udev-setup-qbo.md](../qbo_arduqbo/udev-setup-qbo.md).

Depuis ~/qbo_ws/src, hors conversation et sans mouvement automatique :

```bash
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py status
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-basic
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-effects
```

Le test LED B3.1 affiche Off, rouge, vert, bleu pendant quatre secondes chacun,
vérifie chaque écriture par relecture et restaure le mode et la couleur initiaux
si le périphérique est toujours accessible et le micro non coupé. Les écritures
sont limitées aux paramètres LED_EFFECT, LED_COLOR, LED_BRIGHTNESS et LED_SPEED. Aucune commande de mute, GPIO,
routage audio, sauvegarde flash ou reset USB. Si le mute est activé ou ne peut
être lu, les écritures sont bloquées et une restauration peut être impossible.
Ne pas actionner le bouton pendant l'essai sauf pour l'interrompre. Aucun flux
audio n'est ouvert ou enregistré.

B3.1 validée sur Qbo le 24/12/2026 : extinction, rouge, vert, bleu confirmés,
relectures toutes OK, restauration LED_EFFECT=4 et LED_COLOR=0x002040 confirmée.

B3.2 (`led-effects`) : quatre séquences de huit secondes, respiration bleue
avec luminosité 32 puis 96 (vitesse 8), arc-en-ciel avec vitesse 4 puis 12
(luminosité inchangée à 96). Chaque écriture est relue ; la couleur, la
luminosité, la vitesse et le mode de départ sont restaurés si possible, y
compris après Ctrl+C. Le résultat visuel et les différences de luminosité
et de vitesse restent à confirmer sur Qbo. Le constructeur documente ces
deux réglages pour les modes respiration et arc-en-ciel uniquement.
B3.3 (LED individuelles) et B4 (coexistence DoA/LED) restent différées.
Aucune compilation n'est nécessaire pour l'outil autonome.

Tests unitaires simulés depuis ce package :

```bash
python3 -m unittest discover -s test -v
```

Le CLI sera également utilisable après compilation du package via
`ros2 run qbo_respeaker respeaker_probe led-basic`. Aucun contrôleur
ROS 2 ni lancement automatique n'est introduit à ce stade.

Référence protocole : [xvf_host.py officiel](https://github.com/respeaker/reSpeaker_XVF3800_USB_4MIC_ARRAY/blob/master/python_control/xvf_host.py).
