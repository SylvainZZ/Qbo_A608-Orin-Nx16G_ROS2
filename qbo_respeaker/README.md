# Qbo ReSpeaker XVF3800

Version 0.1.0 — qualification B4 (pas encore de node ROS 2 actif).

Plateforme cible : A608 / Jetson Orin NX, Ubuntu 22.04, ROS 2 Humble.
Firmware USB qualifié en phase A : 2.0.10. PyUSB système et règle UDEV
existante : [udev-setup-qbo.md](../qbo_arduqbo/udev-setup-qbo.md).

Depuis ~/qbo_ws/src, hors conversation et sans mouvement automatique :

```bash
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py status
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-basic
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-effects
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-ring
/usr/bin/python3 qbo_respeaker/tools/respeaker_probe.py led-doa
```

Le test LED B3.1 affiche Off, rouge, vert, bleu pendant quatre secondes chacun,
vérifie chaque écriture par relecture et restaure le mode et la couleur initiaux
si le périphérique est toujours accessible et le micro non coupé. Les écritures
sont limitées aux paramètres LED_EFFECT, LED_COLOR, LED_BRIGHTNESS, LED_SPEED
et LED_RING_COLOR. Aucune commande de mute, GPIO,
routage audio, sauvegarde flash ou reset USB. Si le mute est activé ou ne peut
être lu, les écritures sont bloquées et une restauration peut être impossible.
Ne pas actionner le bouton pendant l'essai sauf pour l'interrompre. Aucun flux
audio n'est ouvert ou enregistré.

B3.1 validée sur Qbo le 24/12/2026 : extinction, rouge, vert, bleu confirmés,
relectures toutes OK, restauration LED_EFFECT=4 et LED_COLOR=0x002040 confirmée.

B3.2, premier essai sur Qbo : respiration bleue invisible malgré des relectures
correctes (couleur 0x000040, luminosité 32 puis 96, vitesse 8). Arc-en-ciel
visible à vitesse 4 ; vitesse 12 non confirmée (lu 4). Restauration complète
confirmée. Ce résultat ne permet pas de conclure à une limite de vitesse.

B3.2, nouvel essai (`led-effects`) : quatre séquences de huit secondes.
Respiration orange selon l'exemple Seeed (mode 1 sélectionné en premier,
couleur 0xFF8800, vitesse 1, luminosité 255), puis luminosité 96.
Arc-en-ciel à luminosité 96 et vitesse 4 puis 8. Ne pas regarder directement
les LED à pleine luminosité. Une écriture non confirmée est relue au maximum
deux fois (après 100 puis 250 ms) sans répéter l'écriture. La couleur, la
luminosité, la vitesse et le mode de départ sont restaurés si possible,
y compris après Ctrl+C. Second essai accepté par Sylvain : toutes les
relectures OK et restauration de couleur=8256, luminosité=127, vitesse=8,
effet=4 confirmée. Vitesses 1/4/8 acceptées ; vitesse 12 non qualifiée.
Le constructeur documente ces réglages pour la respiration et l'arc-en-ciel
uniquement. Exemple : https://wiki.seeedstudio.com/respeaker_xvf3800_python_sdk/
(seules les commandes LED sont utilisées, sans sauvegarde ni remise à zéro).
B3.3 (`led-ring`) : sauvegarde de l'effet et des 12 couleurs initiales ;
mise à zéro de l'anneau puis mode 5 (2 s), parcours de chaque index 0 à 11
en blanc modéré 0x303030 (3 s par LED, les 11 autres éteintes), puis motif
rouge/vert/bleu répété (5 s). Relecture des 12 couleurs après chaque
écriture (12 uint32 little-endian, 48 octets). Restauration de l'anneau
et de l'effet en fin de test si accessible et non muet. Aucun changement
de luminosité/vitesse globale ni de couleur fixe. B3.3 validée sur Qbo : 12 index, motif RGB et restauration des 12 couleurs
et de l'effet 4 confirmés. Index 0 au repère 180° (droite du robot) selon
Sylvain ; sens du défilement en vue de dessus encore à confirmer.

B4 (`led-doa`) : trois phases de 20 s (DoA natif, arc-en-ciel natif, anneau
personnalisé avec une LED verte mobile à 2 Hz). 200 créneaux DoA à 10 Hz par
phase, 40 écritures d'anneau attendues pendant la dernière. Un seul accès
USB séquentiel ; relecture et surveillance mute actives. Les créneaux
expirés sont comptés, sans rattrapage en rafale. Les statistiques agrègent
les angles/VAD uniquement, aucun flux audio ouvert ou enregistré. Parler
en alternant 10 s à l'avant (90°) et 10 s à droite (180°), avec pauses,
dans chaque phase ; tête immobile et même distance. Restauration de l'effet
et de l'anneau en fin d'essai, si accessible et non muet. Qualification
proposée : aucune erreur, cadence >= 9,5 Hz par phase, 40 écritures LED
confirmées, VAD actif aux deux positions et DoA réactif sans dégradation
manifeste par rapport au mode natif. La latence de lecture inclut la
temporisation logicielle de 20 ms, contrairement à la mesure A3 USB seule.
Vérifier également les diagnostics qbo_listen avant/après, aucune
reconnexion, perte de trame ou erreur d'inférence nouvelle.
Aucune compilation n'est nécessaire pour l'outil autonome.

Tests unitaires simulés depuis ce package :

```bash
python3 -m unittest discover -s test -v
```

Le CLI sera également utilisable après compilation du package via
`ros2 run qbo_respeaker respeaker_probe led-basic`. Aucun contrôleur
ROS 2 ni lancement automatique n'est introduit à ce stade.

Référence protocole : [xvf_host.py officiel](https://github.com/respeaker/reSpeaker_XVF3800_USB_4MIC_ARRAY/blob/master/python_control/xvf_host.py).
