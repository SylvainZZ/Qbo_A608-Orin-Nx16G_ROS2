# Audit QBoard2 — clôture technique V3.0.0

22 décembre 2026 — Qbo / A608 / Orin NX 16 Go / Ubuntu 22.04 /
JetPack 6.1 / ROS 2 Humble. Validation matérielle par Sylvain.
Branche feat/qboard2-audit, base ee1ece7, dernier code testé c6f6c66.

## Périmètre et version de référence

Le firmware QBoard2 V3.0 RC1 est retenu comme référence stable
**V3.0.0**, sans aucune recompilation ni modification du binaire,
ni changement d'identité protocolaire (ID 1, version 3, schéma 1).
L'archive indépendante déjà fournie reste le support de programmation :
`QBoard2_Firmware_V3.0_RC1.zip`, SHA256
`fbcdcb6e424fccc1f6144cfe1b1173242ef5723bea3f143488fe65735bf5b28f`.
Ne pas la confondre avec une nouvelle image flash. La cible actuelle
n'a pas besoin d'être reprogrammée. Le dépôt ROS ne contient pas cette
archive autonome. Conserver la sauvegarde V2 et les sources RC1.

ATmega328P 16 MHz, signature ISP 1E950F, Arduino AVR core 1.8.8,
4616 octets flash, 355 octets SRAM ; écriture ISP confirmée par
l'utilisateur. Pas de preuve séparée de read-back flash dans le journal.
Communication /dev/ttyQboard2 à 115200 bauds.
Conservation du câblage, nez RGB, matrice 5 colonnes x 4 rangées,
ordre des bits 23..4. Multiplexage 1 ms par rangée, ~250 Hz.
Les microphones et l'entrée audio analogique historiques ne sont plus
raccordés ; ASR ReSpeaker et sortie audio Jetson sont indépendants.

## Architecture retenue

- PicoTTS produit le WAV final converti et normalisé. La lecture audio
  est indépendante du calcul de l'enveloppe de bouche.
- Analyse RMS du PCM en fenêtres de 40 ms, 5 niveaux, hystérésis 2 dB,
  retard 200 ms, attaque 80 ms, relâchement 180 ms. Décalage réglable
  entre 0 et 500 ms, sans retard de l'audio.
- Un coordinateur C++ par carte arbitre commandes statiques, tests,
  sessions de parole et états firmware. Les diagnostics sont basés
  sur un échantillon de firmware pour V3, ACK uniquement en V2.
- Sessions horodatées monotones locales, BEGIN/LEVEL/END, délai de
  fraîcheur 100 ms et ACK attendu jusqu'à 75 ms côté client. Lease
  hôte 250 ms, watchdog firmware 300 ms, pas de réarmement implicite.
- Expiration firmware : extinction et effacement du masque manuel.
  Arrêt normal : retour au masque manuel précédent. Le niveau 0
  en parole n'est pas nécessairement un masque éteint.
- Aucun changement des contrôleurs de base, Dynamixel, SBE, Listen,
  environnements Whisper/AIML ou moteur de connaissance. Seules les
  empreintes/témoins des fichiers source concernés dans les références
  AIML sont actualisés; aucune nouvelle règle de décision.

## Validation synthétique

| Phase | Preuve |
|---|---|
| 1 — firmware | Signature, compilation ISP, nez/bouche éteints au démarrage; 145 transactions directes, 142 acceptées, 3 NACK attendus, 1 watchdog volontaire, RTT 2,56 ms moyen / 4,21 ms max; rendu homogène sans scintillement. |
| 2A — communication | 6/6 CTest, probe C++ V3 PASS, lecture fraîche et diagnostics 1 Hz. |
| 2B — contrôleurs | 8/8 CTest, 3/3 probes consécutifs (séquences 1–3, conflits -12 attendus, watchdog, désarmement, extinction confirmés). |
| 2C.1 — enveloppe | 47/47 tests Python; signal synthétique 44 fenêtres et lissage validés. |
| 2C.2 — TTS | 8/8 CTest, 62/62 tests Python; 520 ACK répartis sur quatre paroles, zéro saut, analyse 18,75 à 32,05 ms. |
| 2C.3 — rythme / interruption | 8/8 CTest fonctionnels (dont probe Python), 66/66 tests TTS; A 156/160 ACK, zéro saut, END ACK, état Finished; B arrêt tête à 46/203 ACK, état Failed, END Unconfirmed, WARN indépendant audio; C validation d'interruption rapportée par Sylvain. |

Les résultats de C et des redémarrages ne sont pas accompagnés de
traces détaillées dans le dernier fichier fourni. Pas de prétention
à une mesure de la latence acoustique ou du délai watchdog au cours
de ces essais. Les anciens échecs de lint (flake8, uncrustify, xmllint)
ne sont pas des tests fonctionnels et n'ont pas été résolus dans
cet audit; ne pas annoncer CTest complet sans les filtrer.

## Profil Qbo V3 et déploiement

Le profil générique qbo_tts_pico.yaml conserve mouth_animation_enabled
false. Pour Qbo équipé de V3, charger ensuite le profil complémentaire
qbo_tts_pico_head_v3.yaml qui active uniquement l'animation.
Il est installé par setup.py. Aucun launch historique modifié.
Le profil de banc tête désactive base, LCD, capteurs, audio historique.
Ne pas l'utiliser comme configuration complète du robot.

Depuis une installation main antérieure à l'audit, recompiler aussi
qbo_msgs car le service MouthAnimationFrame a été ajouté :

```bash
cd ~/qbo_ws/src
git switch main
git pull --ff-only origin main
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install \
  --packages-select qbo_msgs qbo_arduqbo qbo_driver \
  --allow-overriding qbo_msgs qbo_arduqbo qbo_driver
source install/setup.bash
```

Si le Jetson est déjà compilé sur c6f6c66, aucun nouveau C++ ni
message ne change dans le commit de clôture ; reconstruire qbo_driver
pour installer le nouveau profil. Ne pas changer les dépendances
Python système ou venv.

Banc isolé (sans autre commande de tête et base désactivée) :

```bash
ros2 run qbo_arduqbo qbo_arduqbo --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/qboards_head_v3_controls_bench.yaml
```

Dans un autre terminal :

```bash
SHARE=$(ros2 pkg prefix --share qbo_driver)
ros2 run qbo_driver qbo_tts_pico --ros-args \
  --params-file "$SHARE/config/qbo_tts_pico.yaml" \
  --params-file "$SHARE/config/qbo_tts_pico_head_v3.yaml"
```

Contrôler le paramètre mouth_animation_enabled true et la version
QBoard2 3 dans les diagnostics. Une phrase doit se terminer par
Finished, END ACK, session 0 et armed False. Pour une ancienne carte,
charger uniquement le YAML générique. Aucun changement de launch global
ni activation des moteurs de base dans cette recette.

## Interfaces pour la reprise SBE

| Interface (namespace par défaut) | Rôle |
|---|---|
| /qbo_driver/say_to_TTS (qbo_msgs/srv/Text2Speach) | Demande de parole ; le TTS gère la bouche en interne. |
| /tts_active (std_msgs/msg/Bool) | Inhibition Listen pendant lecture ; ne pas en déduire le niveau de bouche. |
| /qbo_arduqbo/nose_ctrl/cmd_nose | Couleur statique du nez. |
| /qbo_arduqbo/mouth_ctrl/cmd_mouth | Expression statique (20 éléments). |
| /qbo_arduqbo/nose_ctrl/test_leds, /qbo_arduqbo/mouth_ctrl/test_leds | Tests asynchrones, ACK avec séquence, fin dans les diagnostics. |
| /qbo_arduqbo/mouth_ctrl/animation_frame | API interne TTS V3, même Jetson/boot; ne pas appeler depuis SBE lors de la parole. |
| /qbo_arduqbo/mouth_ctrl/set_mouth_animation et alias audio_ctrl/set_mouth_animation | Arrêt explicite ou banc; pas d'armement concurrent d'une session TTS. |
| /diagnostics | QBoard2, état nez/bouche, erreurs d'animation indépendantes de l'audio, confirmation de fraîcheur. |

Le SBE décidera de l'expression sociale et du moment où une action
est pertinente. Il ne devra pas générer les trames de parole à 25 Hz,
ni lancer les tests LED pendant une session. Un service de parole
réussi ne prouve ni l'allumage ni la réussite de l'animation.
Conserver les identifiants historiques (Qboard_5 pour les diagnostics
nez/bouche) pour ne pas casser d'autres consommateurs.

## Limites / suites non bloquantes

- Capot bleu filtrant les couleurs, pas une calibration colorimétrique.
- Synchronisation de l'amplitude, pas des phonèmes ; retard évalué
  visuellement, pas par mesure de la latence réelle de PulseAudio.
- Pas de détecteur optique ni mesure physique des LED; ACK et read-back
  décrivent l'état logiciel.
- Pas de reconnexion série USB automatique implémentée; récupération
  par redémarrage du contrôleur et nouvelle session. Ne pas confondre
  avec reconnexion ReSpeaker déjà traitée dans Listen.
- Pas de validation globale avec navigation/moteurs actifs ni SBE.
  Intégration du profil V3 dans le futur bringup à traiter séparément.

## Documents de référence

- [Phase 1 : référence et firmware](audit_qboard2_phase1.md)
- [Phase 2A : communication](audit_qboard2_phase2a.md)
- [Phase 2B : contrôleurs](audit_qboard2_phase2b.md)
- [Phase 2C.1 : enveloppe](../../qbo_driver/docs/audit_qboard2_phase2c1.md)
- [Phase 2C.2 : couplage TTS](../../qbo_driver/docs/audit_qboard2_phase2c2.md)
- [Phase 2C.3 : réglage et interruptions](../../qbo_driver/docs/audit_qboard2_phase2c3.md)

Conclusion : audit clôturé dans le périmètre tête V3, validé par Sylvain
le 22 décembre 2026. Firmware de référence inchangé et profil dédié
activable sans altérer la compatibilité des autres configurations.
