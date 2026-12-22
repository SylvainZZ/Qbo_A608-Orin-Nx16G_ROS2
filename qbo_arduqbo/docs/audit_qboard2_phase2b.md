# QBoard2 — Phase 2B : contrôleurs ROS et arbitrage
22 décembre 2026 — feat/qboard2-audit. Firmware RC1 inchangé.

## Architecture

Le manager négocie V2/V3, et crée un seul coordinateur V3 avec lecture
0x58 toutes les 100 ms. Nose, Mouth et le diagnostic global partagent
ce dernier échantillon, sans lecture série supplémentaire. Une lecture
échouée ou un âge hôte >500 ms rend le retour indisponible ; les valeurs
observées ne sont pas inventées. Les commandes et le poll sont
sérialisés. Le poll peut être sauté lorsque le verrou est occupé.
La fraîcheur de l'échantillon ne signifie pas que le dernier ordre lui
est déjà reflété : champs demandés, acquittés et observés séparés.
Confirmation = échantillon après ACK, valeur correspondante, hors test/
animation. Il s'agit d'une confirmation logicielle AVR, pas optique.

Le nez conserve ses codes filaires et son indépendance vis-à-vis de
l'animation. Les masques bouche restent 20 bits (bits 23..4).
Le mode observé V3 est IDLE (masque nul), EXPRESSION (masque statique),
SPEAKING (armé, éventuellement attente du premier niveau), TEST ou
UNKNOWN. Les expressions et autotests concurrents sont rejetés durant
une animation/sequence correspondante (code -12). Un autotest accepté
n'est pas un test terminé : PENDING, RUNNING, COMPLETED si début observé
et fin compatible avec la durée RC1 (3 s bouche, 3,2 s nez, tolérance
100 ms), UNCONFIRMED si retour manquant/incohérent. Le désarmement
explicite annule un éventuel test bouche (INTERRUPTED). Il est autorisé
même sans retour frais. Une commande d'écriture échouée de manière
ambiguë invalide le retour local et le droit d'envoyer des niveaux.
Pas de retry automatique ni de reprise automatique de parole.

## Interfaces

| Interface existante | V2 | V3 |
|---|---|---|
| /qbo_arduqbo/nose_ctrl/cmd_nose | ACK | arbitrage + retour |
| /qbo_arduqbo/mouth_ctrl/cmd_mouth | ACK | arbitrage + retour |
| /qbo_arduqbo/nose_ctrl/test_leds | ACK | ACK asynchrone |
| /qbo_arduqbo/mouth_ctrl/test_leds | ACK | ACK asynchrone |
| /qbo_arduqbo/audio_ctrl/set_mouth_animation | audio V2 | alias numérique de Mouth |
| /qbo_arduqbo/audio_ctrl/mic_report | historique | absent |
| /qbo_arduqbo/mouth_ctrl/set_mouth_animation | absent | armement numérique |
| /qbo_arduqbo/mouth_ctrl/animation_level | absent | UInt8 0..4, best effort, profondeur 1 |

Sur V3 les deux services numériques sont disponibles si Mouth est
activé, même si Audio est désactivé. L'alias ne fait pas revivre le
microphone historique. Aucun publisher automatique de niveau ni
raccordement TTS. Le droit d'envoi est donné par un armement explicite
acquitté. Délai hôte conservateur 250 ms, renouvelé uniquement par un
niveau acquitté, calculé depuis le début de l'écriture. Un armement
répété ne renouvelle pas ce délai. Après expiration/perte d'état,
aucun niveau ne réarme la bouche. Attente du retour désarmé avant
nouvelle animation/expression ; 300 ms de watchdog autonome firmware.
Le timeout de transfert et la planification OS ne sont pas des
garanties temps réel. Codes hôte -12 conflit, -13 absence d'état frais,
-14 niveau sans droit d'envoi. Le topic UInt8 n'a ni horodatage ni ID
de session : usage de banc mono-producteur uniquement. La phase 2C
introduira la protection de la session/âge côté flux TTS.

En V2 les commandes restent disponibles sans coordinateur, état
étiqueté ACK only, couleur observée N/A, test non observable.
Audio V2 initialise l'animation désactivée, met à jour son booléen
uniquement si ACK, bloque la publication si état booléen inconnu
(MicReport ne sait pas représenter l'inconnu), et horodate les messages.
V3 n'instancie toujours pas Audio.

## Diagnostics et AIML

Noms des nœuds, hardware_id Qboard_5 et titres Nose/Mouth Status
conservés. Messages historiques OK et échec test conservés ; nouveaux
messages spécifiques pour retour indisponible, échec commande bouche,
watchdog expiré. Les nouveaux messages ne sont pas automatiquement
interprétés par AIML. Le registre d'actions V2 AIML porte une empreinte
du contrôleur Nose : seuls SHA256 et témoins de source actualisés.
Aucun déverrouillage d'action, changement d'intent ni de moteur,
de SBE, de venv AIML ou Whisper. Les référentiels diagnostiques
spécifiques à la tête seront repris après validation de la phase 2C.

## Validation

Test natif test_head_coordinator avec driver simulé et horloge
déterministe : ACK et NACK, masque, fraîcheur, conflits, indépendance
nez, séquences, arrêt explicite, watchdog, perte de retour, reset,
aucun réarmement automatique. Passage avec -std=c++14 -Wall -Wextra
-Werror ; les six tests fonctionnels antérieurs rejoués localement
avec succès. Vérification réelle des empreintes AIML avec
ActionKnowledge.verify_sources ; syntaxe Python du probe ROS vérifiée.
L'hôte n'a pas ROS Humble : compilation des contrôleurs, noms ROS
résolus et essais matériels à confirmer sur le Jetson.

## Banc phase 2B

Robot sur socle ; seul le port QBoard2 est utilisé. Aucun probe série,
SBE, TTS, Dynamixel ou driver supplémentaire en parallèle.
Le profil historique 2A reste en lecture seule.

```bash
cd ~/qbo_ws/build/qbo_arduqbo
ctest --output-on-failure -R '^test_(head_coordinator|head_status|dynamixel_feedback|dynamixel_command_guard|sensor_snapshot|base_command_guard|odometry_velocity)$'
ros2 run qbo_arduqbo qbo_arduqbo --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/qboards_head_v3_controls_bench.yaml
```

Dans un autre terminal (Python système, ROS sourcé) :

```bash
ros2 node list
ros2 service list -t | grep -E 'test_leds|set_mouth_animation'
ros2 topic list -t | grep -E 'nose_ctrl|mouth_ctrl|mic_report'
python3 ~/qbo_ws/src/qbo_arduqbo/tools/qboard2_ros_probe.py
ros2 topic echo /diagnostics
```

Le probe contrôle nez vert, ligne haute, autotests et conflit,
animation synthétique par paliers (25 Hz), arrêt de flux, watchdog,
absence de réarmement et arrêt explicite. Pendant le probe, observer
les diagnostics Nose/Mouth, puis confirmer visuellement luminosité,
absence de scintillement et retour noir. Les rejets volontaires et
watchdog sont attendus. Le probe tente une extinction en sortie même
sur échec ; si elle n'est pas confirmée arrêter les commandes et
contrôler l'état. Ne pas utiliser le transport série direct en même
temps. Le probe n'agit pas sur le déplacement ni les servomoteurs.

Phase 2C après validation : vraie enveloppe de parole calculée sur
le WAV normalisé PicoTTS, cadence, lissage, synchronisation lecture/
bouche, fin de lecture et interruptions. Pas de modification firmware
à ce stade. Le ralentissement visuel de l'animation dépendra de
l'enveloppe (pas des LEDs multiplexées).
