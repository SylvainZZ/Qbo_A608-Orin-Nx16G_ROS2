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
ctest --output-on-failure -R '^test_(head_coordinator|head_ros_probe|head_status|dynamixel_feedback|dynamixel_command_guard|sensor_snapshot|base_command_guard|odometry_velocity)$'
ros2 run qbo_arduqbo qbo_arduqbo --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/qboards_head_v3_controls_bench.yaml
```

Dans un autre terminal (Python système, ROS sourcé) :

```bash
ros2 node list
ros2 service list -t | grep -E 'test_leds|set_mouth_animation'
ros2 topic list -t | grep -E 'nose_ctrl|mouth_ctrl|mic_report'
for i in 1 2 3; do
  echo "=== ESSAI $i ==="
  python3 ~/qbo_ws/src/qbo_arduqbo/tools/qboard2_ros_probe.py || break
done
# Dans un troisième terminal, pendant les trois essais :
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

## Correctif de répétabilité

Premier retour Jetson : compilation OK, CTest fonctionnel 7/7,
essais ROS 1 et 3 PASS, essai 2 interrompu avant animation. Sur
l'essai 2, l'âge du retour QBoard2 reste 80–81 ms, read=1, fresh=True,
watchdog=2, rejets firmware=1 (compteurs stables pendant l'incident).
Le nez et le masque restent sur les dernières valeurs acquittées
(4 et 0xF80000) après les rejets hôte -12. La cause reproduite
logiquement est le probe : il accepte l'ancien COMPLETED avant le
nouveau diagnostic et considère un masque nul pendant le test
comme IDLE. Aucun changement de RC1 ni relâchement des gardes.

- Identifiant **Test sequence**, entier hôte monotone indépendant
  pour chaque sortie, initialisé à 0 au démarrage du manager. Incrément
  seulement sur ACK d'un nouveau test, pas sur BUSY/NACK/transport.
  Le service TestLeds existant retourne l'identifiant exact dans
  son champ message (suffixe `"; sequence=N"` sur succès V3) ; le
  type ROS et la structure success/message restent inchangés.
  L'ID est alloué sous le mutex du coordinateur, ne redémarre pas
  avec un reset firmware, mais n'est pas persistant au-delà du
  processus manager. V2 conserve le contrat précédent.
- Diagnostics additionnels **Test active** (flag firmware, N/A si
  inconnu), **Accepted command sequence** (compteur d'écritures
  effectivement acquittées par sortie, pas d'incrément sur un arm
  idempotent sans écriture), **Command observed** (sample frais
  après le dernier ACK encore valide). Ce dernier ne garantit pas
  à lui seul la valeur : les champs de confirmation de couleur/
  masque restent nécessaires. Un reset firmware/échec de transport
  ambigu invalide la confirmation de commande, pas les compteurs
  hôte. Un test en cours peut devenir UNCONFIRMED ou INTERRUPTED.
- Probe : filtre Qboard_5, ignore les diagnostics hors ordre,
  attend une publication récente à l'entrée et au nettoyage, compare
  l'ID exact du service avec un COMPLETED de la même séquence et flag
  inactif. Les validations de couleur/masque/désarmement exigent la
  séquence d'ACK suivante, le bon type de commande, un résultat 1,
  un échantillon post-ACK et les valeurs effectives attendues. Un
  masque nul en TEST n'est pas IDLE ; le rejet volontaire doit être -12.
  Pas d'attente d'un diagnostic après arm avant le premier niveau :
  la fenêtre watchdog ne le permettrait pas.
- Nettoyage : arrêt du flux, attente bornée d'un retour indiquant que
  le test est fini, désarmement explicitement confirmé, puis extinction
  statique des deux sorties confirmée par leurs ACK et diagnostics
  respectifs. Si retour indisponible, désarmement tenté, mais nettoyage
  non déclaré réussi. Les deux sorties sont traitées indépendamment ;
  un échec remonte avec code de sortie non nul. Le PASS final n'est
  imprimé qu'après nettoyage confirmé.
- Ce probe est réservé au banc isolé, sans autre producteur et sans
  redémarrage du manager entre les essais. Les compteurs ne constituent
  pas des identifiants de session ROS multi-producteurs ; pas de
  modification du protocole série ou du flux de parole 2C.

Validation locale : test_head_coordinator complété par trois tests
successifs pour chaque sortie sans recréer le coordinateur, rejet
concurrent/NACK, ACK répété de même valeur, conservation des ID
après reset firmware. Nouveau CTest test_head_ros_probe : huit
tests Python sans ROS (ancien COMPLETED, autre séquence, masque nul
pendant TEST, confirmation post-ACK, extinction, résultat rejeté,
parse de l'ID). Les sept tests C++ et les huit cas Python passent
localement ; compilation / exécutables ROS Humble à valider sur Qbo.
Empreinte source du nez actualisée dans le registre d'actions AIML,
sans changement des témoins, ni autorisation d'actions.

Critère de clôture : trois exécutions consécutives du probe avec
diagnostics actifs, sans redémarrer qbo_arduqbo, chaque exécution
se terminant par PASS cleanup outputs puis PASS QBoard2 ROS phase 2B.
La phase 2C reste suspendue jusqu'à cette validation.

## Clôture de la phase 2B — validation sur Qbo, 22 décembre 2026

Sur la branche feat/qboard2-audit, après commit 9c0c9fe, Sylvain
confirme la compilation et les 8 tests CTest fonctionnels OK.
Le probe ROS a été exécuté trois fois de suite, diagnostics actifs,
sans redémarrage du manager. Les séquences bouche et nez sont 1, 2, 3,
avec les six fins de test confirmées, les six conflits volontairement
rejetés (-12), trois expirations watchdog et trois vérifications
d'absence de réarmement réussies. Les trois désarmements de nettoyage
et les six extinctions (nez/bouche) ont été confirmés. Chaque essai se
termine par PASS cleanup outputs et PASS QBoard2 ROS phase 2B,
suivis de VALIDATION 3/3. Le flux brut de chaque diagnostic n'a pas
été fourni dans ce dernier retour ; vérification par le probe.

La phase 2B est validée. Pas de nouveau flash, ni modification du SBE
ou des environnements Python. Passage à la phase 2C.1 : génération
hors lecture d'une enveloppe bouche à partir du WAV final PicoTTS.
Voir qbo_driver/docs/audit_qboard2_phase2c1.md. Aucun raccordement de
ce module au TTS ni au contrôleur C++ à ce stade.
