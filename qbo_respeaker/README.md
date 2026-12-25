# Qbo ReSpeaker XVF3800

Version 0.2.2 — contrôleur ROS 2 autonome, qualification fonctionnelle sur Qbo terminée le 25/12/2026 (dont démarrage à froid, reconnexions USB et mute).

Le lancement est volontairement indépendant du bringup général. Le package fournit les observations acoustiques et ne pilote ni la tête ni la base mobile ; la décision d'orientation relèvera de Qbo Social. La qualification ci-dessous ne constitue pas un essai d'endurance de plusieurs heures.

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
Sylvain ; défilement horaire vu de dessus : 180 -> 270 -> 0 -> 90.
Correspondance nominale : azimut = (180 + 30 * index) % 360, à garder configurable.

B4 premier essai : 600/600 lectures à 10 Hz, zéro erreur, retry ou créneau
manqué ; 40/40 écritures RGB ; P95 21,12/21,12/20,90 ms et intervalles max
100,73/101,00/152,08 ms. Erreurs angulaires médianes avant/droite :
10/28, 98/86, 98/8 degrés. USB validé, précision comparative non concluante
(protocole de changement de position sans pause).

B4 nouvel essai (`led-doa`) : deux positions fixes (avant 90°, droite 180°),
confirmées par Entrée. À chaque position : DoA natif, arc-en-ciel natif,
anneau personnalisé (LED verte mobile à 2 Hz), 2 s de stabilisation puis
10 s de mesure par mode, 100 créneaux DoA à 10 Hz, 20 écritures d'anneau par
position, 40 au total. Un seul accès
USB séquentiel ; relecture et surveillance mute actives. Les créneaux
expirés sont comptés, sans rattrapage en rafale. Les statistiques agrègent
les angles/VAD uniquement, aucun flux audio ouvert ou enregistré. Parler
avec pauses courtes, sans bouger entre les trois modes d'une position ;
tête immobile et même distance. Histogramme des angles VAD actifs en
secteurs de 30°, médiane et proportion à +/-30°. Restauration de l'effet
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
`ros2 run qbo_respeaker respeaker_probe led-basic`. À ce stade historique (V0.1.0), aucun contrôleur ROS 2 n’était actif.
Le lancement général de Qbo reste inchangé.

Référence protocole : [xvf_host.py officiel](https://github.com/respeaker/reSpeaker_XVF3800_USB_4MIC_ARRAY/blob/master/python_control/xvf_host.py).

## B4 — guidage lumineux et extinction

`python3 qbo_respeaker/tools/respeaker_probe.py led-guided` depuis ~/qbo_ws/src.
Quatre positions fixes : avant, droite, arrière, gauche. Vert 5 s pour se placer,
bleu 12 s pour parler (2 s stabilisation + 10 s mesure), orange 5 s pour se taire,
puis deux clignotements bleus et 12 s de parole dans le noir (LED_EFFECT=0).
Rester immobile jusqu'au prochain vert. Deux LED adjacentes indiquent le secteur.
Les périodes orange ne sont pas mesurées. Comparer les statistiques VAD/DoA
avec guide bleu et extinction. Restauration sous réserve de disponibilité USB
et absence de mute. Aucun changement audio ni mouvement. Ne pas lancer en
parallèle du contrôleur. Qualification B4 terminée le 25/12/2026.

## C1 — V0.2.0
B4 guided: 800/800 reads, 10 Hz, zero errors/retries. Median errors with LEDs off 4/6/7/0 degrees (front/right/rear/left); within 30 degrees 100/84.5/94.7/100%. Whisper diagnostics still pending.
Standalone launch: ros2 launch qbo_respeaker respeaker.launch.py. Do not run probes concurrently. No bringup changes. LEDs off on connect/unmute; no audio capture or motor commands. Atomic SoundDirection on /qbo_respeaker/doa; radians in head-relative respeaker_link (frame label only, no TF published). Invalid angle NaN; consumers must check valid and message age (recommended 0.5 s). Bool vad/mute convenience topics; unknown mute fails closed. USB reconnect every 2 s. LED mode remains off on shutdown. USB calls synchronous and may delay publications during faults; consumer timeout mandatory. No automatic unmute. C1 hardware/build validation pending.


## C1 — V0.2.1 : fiabilité USB et extinction des LED

Retour matériel du 25/12/2026 (V0.2.0) :

- Compilation, DoA/VAD à 10 Hz, coexistence avec Listen/Whisper et extinction
  initiale validés. Mute physique : 75/75 observations invalidées pendant
  le mute, reprise après réactivation manuelle.
- Déconnexion USB : observations invalidées, publication maintenue. Le
  hub Genesys Logic 05e3:0610 était en runtime suspend ; la caméra restait
  déclarée dans Linux après son débranchement et le XVF3800 n'était plus
  énuméré. Le passage du hub à power/control=on a permis la réénumération.
  Voir [correctif UDEV](../qbo_arduqbo/udev-setup-qbo.md#hub-genesys-logic--reconnexion-usb).
- Après ce correctif, Listen a repris automatiquement sa capture et sa
  reconnaissance. Le contrôleur publiait de nouveau connected=true, mais
  un extrait montrait VAD=0 et DoA=204°. Des lectures directes ultérieures
  confirmaient DoA/VAD réactifs et LED_EFFECT=4. Le redémarrage du node
  a rétabli l'extinction et des directions valides. La cause exacte du
  retour au mode 4 et son éventuel lien avec le VAD ne sont pas démontrés.

V0.2.1 conserve les topics et SoundDirection.msg, ainsi que l'accès USB
séquentiel du probe. La session USB est séparée du node ROS 2 et testable
sans matériel. À chaque nouvelle connexion :

1. Lire VERSION, surveiller le mute, attendre 2 s (paramétrable).
   Les directions restent invalides pendant cette stabilisation.
2. Lire LED_EFFECT et imposer le mode 0 seulement si nécessaire ; vérifier
   l'écriture par relecture. Le mode 0 est celui qualifié en B4.
3. Lire DoA/VAD à 10 Hz nominal ; toutes les 2 s, relire LED_EFFECT et
   corriger le retour éventuel d'une animation. Une absence de VAD seule
   n'est jamais un défaut USB.
4. Si le mute est actif ou inconnu, aucune commande LED ; le firmware
   conserve son indication physique. Après réactivation manuelle,
   vérifier à nouveau LED_EFFECT. Si une lecture/écriture échoue,
   invalider l'observation, libérer le handle et réessayer après 2 s.
   Ne jamais réinitialiser le périphérique USB, changer sa configuration
   audio, forcer son unmute ni relancer Listen.

Paramètres en lecture seule après le démarrage :
polling_rate_hz, reconnect_interval_s, startup_settle_s, led_check_interval_s,
doa_offset_deg, doa_clockwise, frame_id. Voir config/respeaker.yaml.
Les logs indiquent les transitions de connexion, stabilisation, acquisition,
mute et corrections LED, sans répétition des tentatives identiques.
Les diagnostics exposent state, connection_attempts, connections,
reconnections, failures, led_effect (dernière valeur confirmée,
ou unknown), led_check_age_s, led_off_confirmed, led_corrections,
doa_samples, vad_samples et last_usb_error. Les compteurs sont cumulés
depuis le lancement ; failures inclut les tentatives sans périphérique.
La confirmation LED expire après l'intervalle de contrôle + 0,5 s ;
ce n'est pas une mesure optique de l'état des LED.
L'acquisition reste synchrone : une transaction USB défaillante ou une
correction peut retarder un cycle. Le consommateur doit toujours vérifier
valid et la fraîcheur du message (0,5 s recommandé).

Qualification V0.2.1 : 39 tests unitaires simulés réussis (29 existants
et 10 nouveaux), syntaxe Python vérifiée ; compilation sous ROS 2 Humble
et comportement matériel encore à vérifier. Aucun changement de
qbo_msgs, qbo_listen, SBE, AIML, TTS ou bringup.

### Test sur Qbo

Robot immobile, mouvements désactivés. Arrêter l'ancien node ReSpeaker
avant mise à jour ; ne pas lancer le probe en parallèle du nouveau node.
Conserver Listen actif durant les essais.

```bash
cd ~/qbo_ws/src
git pull --ff-only
cd ~/qbo_ws
colcon build --packages-select qbo_respeaker
source install/setup.bash
ros2 launch qbo_respeaker respeaker.launch.py
```

Dans un autre terminal, vérifier /qbo_respeaker/doa et /diagnostics.
Parler devant Qbo, puis silence. Faire trois cycles de débranchement
du seul ReSpeaker (10 s), rebranchement (attendre 10 s) et parole ;
vérifier le retour automatique des deux contrôleurs et les LED éteintes.
Vérifier le mute physique et sa réactivation manuelle. En fin d'essai,
mesurer ros2 topic hz /qbo_respeaker/doa (~10 Hz en régime établi).
Après arrêt propre des nodes et redémarrage de Qbo, vérifier le hub
(power/control=on) puis refaire au moins un cycle.
Ne pas confondre reprise USB et précision angulaire : les sources
acoustiques concurrentes restent un sujet de Qbo Social.


## C1 — V0.2.2 : correction de la journalisation ROS 2 Humble

Essai matériel du 25/12/2026 sur V0.2.1 après démarrage à froid :
le hub et le ReSpeaker sont détectés et Listen/Whisper reprend la capture
après débranchement/rebranchement. Le correctif runtime PM du hub est
conservé. Le node ReSpeaker démarre et confirme LED_EFFECT=0, mais
s'arrête à la première perte USB (USBError Errno 5). Le fichier ROS
contient 309 observations avant cet arrêt, dont 117 valides et 192
avec VAD inactif. La seconde exception, fatale, apparaît dans
rclpy/impl/rcutils_logger.py : ValueError('Logger severity cannot be
changed between calls.'). La reconnexion du node n'a donc pas été
effectivement testée jusqu'au bout.

Cause : le logger de Humble mémorise le niveau par site d'appel.
Le même appel dynamique getattr(self.get_logger(), level)(message)
alternait INFO et WARN. Voir le code Humble :
https://github.com/ros2/rclpy/blob/humble/rclpy/rclpy/impl/rcutils_logger.py

Correction ciblée :

- logging_adapter.py appelle info() et warning() depuis deux sites
  distincts et fixes. Pas de changement des messages ROS ni du
  protocole USB.
- Dans session.py, l'état est mis à jour avant la journalisation.
  Toutes les notifications passent par _emit_log : si le callback
  lève une exception, le compteur logging_failures et le diagnostic
  last_logging_error sont mis à jour. Un journal Python standard
  de secours est utilisé sans re-solliciter le logger ROS. Une
  erreur du journal ne peut plus interrompre une récupération USB.
- Les paramètres de stabilisation, périodicité et reconnexion de la
  V0.2.1 sont inchangés. Aucun changement de qbo_listen, de Whisper,
  de qbo_msgs ou de la règle UDEV.

Tests : 44 réussis sur 45, dont trois cycles USB simulés avec un logger
reproduisant la contrainte de Humble et des pannes de journalisation/
libération de handle. Le test du vrai logger rclpy a été ignoré dans
l'environnement de développement dépourvu de ROS. Sur Qbo, après avoir
sourcé l'environnement Humble, lancer :

```bash
cd ~/qbo_ws/src/qbo_respeaker
python3 -m unittest discover -s test -v
```

Puis recompiler uniquement qbo_respeaker et reprendre la qualification
V0.2.1 avec Listen actif, d'abord un seul cycle. Attendre la confirmation
USB connected et Acoustic acquisition active; LED mode 0 confirmed.
Le node doit rester vivant et publier connected=false pendant la coupure,
puis connected=true après retour et des directions valides pendant la
parole. Sur un seul cycle, connections=2, reconnections=1 et
logging_failures=0 sont attendus. Refaire les cycles suivants seulement
si ce premier test réussit. La reprise matérielle DoA/VAD et la stabilité
de la cadence restaient à confirmer à cette étape ; les résultats matériels V0.2.2 ci-dessous clôturent cette qualification.


### C1 — qualification matérielle finale V0.2.2 (25/12/2026)

Matériel : A608 / Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble,
XVF3800 USB 2886:001a, firmware 2.0.10. Listen/Whisper actif, Qbo immobile,
enceinte Sonos et environnement domestique habituels. Règle UDEV du hub
Genesys 05e3:0610 conservée ; démarrage à froid et réénumération déjà
confirmés par Sylvain. Le correctif ne nécessite aucun reset USB.

**Premier cycle V0.2.2.** Sur 103,4 s, 1 035 messages SoundDirection à
10,00 Hz, dont 147 pendant la perte USB (tous invalides, mute inconnu,
angles NaN) et 122 directions valides après retour. P95 des intervalles
101,6 ms, maximum 218,1 ms à la correction LED. Le node n'a pas redémarré ;
Listen a retrouvé la capture et la reconnaissance. LED_EFFECT 4 -> 0
confirmé ; acquisition active après les 2 s de stabilisation.

**Dernier essai fonctionnel (~5 min).** Relancer seulement qbo_respeaker
pour remettre ses compteurs à zéro, conserver Listen actif. Enregistrer
simultanément les deux topics (depuis un terminal avec ROS et le workspace
sourcés) :

```bash
mkdir -p ~/respeaker_test_final
cd ~/respeaker_test_final
PYTHONUNBUFFERED=1 timeout -s INT 300s ros2 topic echo /qbo_respeaker/doa > doa.log &
PYTHONUNBUFFERED=1 timeout -s INT 300s ros2 topic echo /diagnostics --filter "m.status and m.status[0].name == 'qbo_respeaker: USB'" > diagnostics.log &
wait
```

Conserver également les logs du lancement du contrôleur (controller.log).
Deux débranchements/rebranchements du ReSpeaker, deux cycles de mute physique / réactivation manuelle,
parole à proximité dans les quatre secteurs puis un temps de silence.
Ne pas lancer les probes ni commander des mouvements en parallèle.

| Indicateur issu des trois journaux | Résultat |
| --- | --- |
| SoundDirection | 2 988 messages sur 298,700 s, 10,00 Hz |
| Intervalle de publication P95 / max | 100,85 / 216,91 ms ; 2 intervalles > 200 ms lors des retours USB, aucun > 0,5 s |
| Diagnostics | 298 messages sur 297,000 s, ~1 Hz |
| USB déconnecté | 2 x 189 messages, 378/378 invalides ; mute inconnu, angles NaN |
| Mute physique | 129 + 131 messages, 260/260 invalides ; connected=true, mute_known=true, muted=true, VAD=false, angles NaN |
| Toutes observations | 1 525 valides, 1 463 invalides ; aucune incohérence NaN/valid ni dans la conversion ROS de l'angle |
| Connexions / reconnexions | 3 / 2 ; même processus (aucun crash) |
| Durée entre perte et redétection USB | 18,92 s pour chacun des deux cycles (inclut le temps de débranchement volontaire) |
| Redétection USB -> acquisition active | 2,215 s / 2,215 s |
| Mute -> unmute | 12,94 s / 13,14 s |
| LED | Deux corrections 4 -> 0 confirmées ; 230/230 diagnostics ready confirment LED_EFFECT=0 |
| Tentatives / failures | 19 / 18 : deux pertes de session et 16 recherches sans périphérique pendant les coupures |
| Erreurs de journalisation | 0 sur l'ensemble des diagnostics |
| Listen/Whisper | Capture perdue puis retrouvée automatiquement deux fois, transcriptions après chaque reconnexion et réactivation manuelle |

Répartition des diagnostics : 230 ready (OK), 38 disconnected (ERROR),
4 settling (WARN), 26 muted (WARN). Dernier diagnostic : firmware=2.0.10,
state=ready, connected=True, mute_known=True, muted=False,
led_effect=0, led_off_confirmed=True, led_corrections=2,
connections=3, reconnections=2, logging_failures=0. Les compteurs
doa_samples=2859 et vad_samples=1748 sont cumulatifs depuis le lancement,
donc incluent la période précédant l'enregistrement. last_usb_error
conserve la dernière erreur historique, même lorsque le diagnostic est OK.

**Localisation et limites.** Sur les portions de parole identifiables
dans les journaux Listen (fenêtres indicatives, pas des positions
horodatées avec précision), les secteurs bruts dominants par pas de
30° étaient 90° (69/69 mesures VAD actives), 0° (92/114), 180° (77/98)
et 270° (113/113). La correspondance nominale configurée est 90° avant,
0° gauche, 180° droite et 270° arrière ; ROS = wrap(90° - azimut_brut),
en radians. Le commentaire vocal pendant le dernier essai inverse les
appellations gauche/droite à certains moments : confirmer le repère
physique par rapport à la tête montée sur Qbo avant toute commande
motrice. Les fenêtres ne sont pas un nouvel étalonnage angulaire ;
la qualification de précision reste celle de B4. Dans la dernière
fenêtre de 22,8 s capturée après l'annonce du silence, 35/228 observations
étaient encore valides (Sonos allumée, environnement non silencieux).
Le VAD ne garantit pas l'identité ni l'intention du locuteur. Aucune
hypothèse de causalité n'est tirée de ces seuls relevés.

**Décision :** V0.2.2 qualifiée pour fournir des observations acoustiques
et diagnostics en fonctionnement autonome, avec reconnexion et mute.
Le démarrage général, Talk/Listen, AIML, TTS, SBE et les commandes moteurs
restent inchangés. Pour la future intégration SBE, contrôler connected,
mute_known, muted, valid et la fraîcheur (0,5 s recommandée), appliquer
les transformations de repère nécessaires et traiter séparément les
sources concurrentes et la sélection de l'interlocuteur. Un essai
d'endurance de plusieurs heures et les mouvements de la tête/base
ne font pas partie de cette qualification.
