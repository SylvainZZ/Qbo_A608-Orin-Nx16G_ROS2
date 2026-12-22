# Audit QBoard2 — phase 1 : état de référence
22 décembre 2026. Base ROS : ee1ece7c9453d429d7c1974d96a7d0c31bca712c.
Branche feat/qboard2-audit. Aucun changement fonctionnel ou flash ;
le profil de banc est un nouveau fichier YAML, sans modification du bringup.

## Sources et matériel

QBoard2Firm.zip fourni par Sylvain, SHA256
2e67653b19a7d11b5656054097fdda758da2838023e923d84cf3eb1a60f3b58d.
Six fichiers vérifiés contre SHA256SUMS dans l'archive de référence
du 19 décembre. ID 1, version 2, 115200 bauds. Version annoncée par
la carte lors des précédents essais : 2, mais cela ne démontre pas
l'identité du binaire flashé avec l'archive. Ancien QBoard2-head.zip
conservé séparément. PCB du schéma qboard2_v1.pdf : ATmega328 à
16 MHz, interface FTDI avec second canal Dynamixel, deux registres
à décalage, matrice 4x5 et nez RGB, entrées analogiques A0-A2 et PC3.
Le schéma ne démontre pas le raccordement actuel de la sortie audio
Jetson sur A3, ni la présence des micros analogiques historiques.
Confirmer câblage, marquage du MCU, programmateur et sauvegarde avant flash.
Ne pas changer l'alimentation ou les AX-18A dans cette phase.

## Contrat série actuel (source, à confronter à la carte)

| Commande | Entrée en octets | Sortie en octets |
|---|---:|---:|
| 40 GET_VERSION | 0 | 2 |
| 44 SET_MOUTH_VALUE | 3 | 0 |
| 45 SET_STATE | 1 | 0 |
| 4A SET_MIC_INPUT (historique) | 1 | 0 |
| 4B GET_MIC_REPORT | 0 | 9 |
| 53 SET_MOUTH_ANIMATION | 1 | 0 |
| 54 TEST_MOUTH | 0 | 0 |
| 55 TEST_NOSE | 0 | 1 déclaré mais non initialisé |

Le driver attend zéro octet pour 55. Trame encapsulée FF/FE, checksum
Pearson et échappement FD. La réponse vide reste une trame ACK attendue.
Mouth : bits 23..4, MSB d'abord, ordre des 20 LED à confirmer visuellement.
MicReport : int16 little endian ambiant, direction 0/1/2/255,
trois amplitudes int16 (pas une mesure en dB). Le flag animation
est logiciel côté ROS, pas renvoyé par 4B.

## Constats statiques (avant essais)

- serialProtocol.cpp : limite length > 128 au lieu de >= ; écriture
  hors tableau possible aussi à réception du flag final ; état escape
  non réinitialisé au début de trame ; pas de rejet explicite des
  commandes inconnues (default commenté). Délais et resynchronisation
  à revoir. Aucune injection de trames malformées sur la carte actuelle.
- TEST_NOSE annonce 1 octet sans l'écrire ; le driver attend 0.
  Les deux tests LED bloquent la boucle, environ 3 et 3,2 secondes ;
  timeout ROS actuel 3 secondes. Communication et rafraîchissement
  perturbés pendant ces tests. Reporter ces services après le banc initial.
- MouthController et NoseController déclarent success=True même en
  cas d'erreur du driver lors du test. MouthController ne reflète pas
  l'échec de setMouth en diagnostic ; les deux états initiaux OK ne
  prouvent aucune activité de la carte. Nose mémorise la couleur
  avant ACK ; table de codes 3/6 incohérente (deux noms violet/magenta,
  aucun cyan), vérifier correspondance matérielle. Ne pas modifier
  arbitrairement le codage des couleurs existant.
- AudioController met à jour mouth_animation_enabled_ en cas d'échec
  seulement et commence false alors que le firmware commence true.
  getMicReport indexe les champs sans vérification locale de quantité
  ou de plage ; renforcer validation et ajouter diagnostic de fraîcheur.
- ArduBot::enableMouthAnimation ne remet pas isMouthMoving à false ;
  possibilité de rester en bouche parlante après désactivation.
  ArduBot::updateMics parcourt 10 des 20 échantillons des micros.
  A3 : seuil fixe 50, temporisation en nombre d'itérations sans cadence
  d'acquisition fixe. updateMouth balaie quatre lignes sans durée de
  maintien contrôlée par ligne ; la dernière peut dominer. Séparer
  acquisition, animation et multiplexage. Initialisation de mics[3]
  à vérifier (objet global initialisé à zéro, pas de réinitialisation
  explicite dans begin). Pointeur boolean** non conforme au type
  réel ; simplifier en pointeur plat ou tableau typé.
- Prints série de démarrage et debug éventuel dans le canal binaire ;
  supprimer ou isoler les traces. Retour de version manager utilise
  id == 0 au lieu de vérifier board_id attendu ; diag global basé sur
  démarrage, pas présence actuelle. Le driver ouvre les deux ports
  non vides même si enable_qboard1=false, ne pas annoncer isolation
  physique. Ne pas modifier le protocole de QBoard1 dans ce lot.

## Étapes et essais de référence

Robot sur socle, moteurs base désactivés, aucun SBE, Nav2, Dynamixel,
ni autre processus ouvrant les ports série. Ne pas flasher. Mettre à
jour main et switch feat/qboard2-audit ; profil YAML lu depuis src.
Aucun rebuild nécessaire pour le seul profil (driver installé déjà
qualifié). Si doute sur l'exécutable, recompiler qbo_arduqbo seul.

```bash
source ~/qbo_ws/install/setup.bash
ros2 node list
ls -l /dev/ttyQboard1 /dev/ttyQboard2 /dev/ttyDmx
fuser /dev/ttyQboard1 /dev/ttyQboard2 /dev/ttyDmx
ros2 run qbo_arduqbo qbo_arduqbo --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/qboards_head_bench.yaml
```

Autre terminal : lister nodes, topics/services typés ; diagnostics
et MicReport. Test statique du nez codes 0..7, noter teinte observée
et terminer 0. Désactiver animation via service 53, noter état
retourné et MicReport ; afficher motifs asymétriques (quatre coins,
une ligne, une colonne puis extinction) avec 20 booléens par motif.
Noter orientation, différences de luminosité et scintillement.
Si le masque ne s'affiche pas ou animation continue, noter sans
insister. Pas de test LED bloquant ni déconnexion alimentée à ce stade.

Puis réactiver animation 53 et jouer une phrase via PicoTTS seul,
sans Listen ni SBE ; surveiller /tts_active et observer bouche avant,
pendant et après la phrase. Noter si A3 réagit indépendamment de
la parole (musique/bruit éventuel) ; ne pas déduire une amplitude A3
du MicReport qui ne l'inclut pas. Revenir au nez éteint et bouche
neutre si possible, arrêter les nodes.

## Architecture envisagée (non implémentée)

1. Firmware V3 : parseur borné, ACK/NACK cohérents, multiplexage
   non bloquant, animation manuelle vs automatique explicite et état
   mesurable ; tests host et banc avant transfert.
2. Driver : retours véridiques, compatibilité V2/V3, diagnostics
   frais, niveaux et read-back logiciel distingués de l'état optique.
3. Animation parole : si A3 réellement câblé, mesurer sa qualité ;
   sinon exploiter une enveloppe numérique TTS horodatée à faible débit
   (pas de transport PCM sur QBoard2). /tts_active seul permet le
   début/fin, pas l'ouverture proportionnelle à la voix. Animation
   neutre après timeout/arrêt du publisher indépendamment du SBE.
4. Micros analogiques historiques à inventorier ; ReSpeaker et
   Listen restent la chaîne ASR. SBE arbitrera expressions/états plus
   tard, les contrôleurs ne décident pas de priorité sociale.

Aucun changement des diagnostics existants à ce stade. Lors du futur
correctif ROS, vérifier le registre de preuves AIML V2 : les sources
et chaînes diagnostiques sont empreintées ; mettre à jour les
références sans casser le démarrage AIML ni toucher au venv/SBE.


## Résultats du banc V2 et configuration réelle — 22 décembre 2026

Retour Sylvain : QBoard2 ID 1 version 2 à 115200 bauds ; nose_ctrl,
mouth_ctrl et audio_ctrl démarrés ; contrôleurs base désactivés.
Environ 11,4 s entre annonce des ports et disponibilité (driver
ouvre/probe toujours les deux ports). Diagnostics OK de démarrage,
pas de preuve de fraîcheur du lien. Les huit codes du nez ont été
essayés et Sylvain indique les couleurs correctes ; les noms précis
des combinaisons violet/magenta/cyan restent à distinguer.
Matrice : première ligne horizontale = cinq LED tout en haut ;
première colonne = quatre LED à gauche du robot, de son point de vue.
La commande 53 false a reçu success=true. Les deux motifs sont
visibles : chemin statique validé, pas de conclusion sur toutes les
LED ni sur la luminosité ou le multiplexage. Tests LED bloquants
non réalisés à ce stade.

Les trois microphones d'origine ne sont plus raccordés et aucune
liaison audio analogique Jetson/QBoard2 n'existe. ReSpeaker seul
pour ASR. MicReport à 2 Hz (échantillons fournis : niveaux 0/1,
ambient_noise 0, direction 255, header stamp nul) ne contient donc
pas une mesure acoustique exploitable. mouth_animation_enabled false
avant commande ne constitue pas un read-back. Aucun essai analogique
de parole à poursuivre. La cible V3 peut supprimer l'acquisition A0-A3
et exposer état visuel, animation numérique et timeout ; conserver
les codes utiles et traiter explicitement les commandes historiques
non supportées. Ne pas couper Listen ni modifier Whisper/AIML/SBE.
Le pilotage numérique depuis PicoTTS sera traité séparément, sans
dépendance nouvelle dans les venv.

## Préparation ISP (pas de flash réalisé)

Arduino Mega 2560 préparé par Sylvain, ArduinoISP à charger ;
connecteur P3/ICSP du schéma : 1 MISO (Mega D50 gris), 2 VCC
(orange), 3 SCK (D52 blanc), 4 MOSI (D51 jaune), 5 RESET
(D10 violet), 6 GND (noir). Le brochage logique est cohérent.
Vérifier orientation physique pin 1, inscription RESET (AST/RST
à confirmer), marquage exact ATmega328 ou ATmega328P, tension VCC
réelle et alimentation isolée avant connexion. Ne pas relier deux
sources 5 V, déconnecter USB et alimentation robot pour toute
manipulation, ne pas alimenter les charges de puissance par Mega.
Si alimentation cible séparée, masse commune, niveaux compatibles
et fil VCC du Mega déconnecté. Ne rien écrire avant lecture
signature puis sauvegarde flash, EEPROM, fuses et lock bits si
lisibles ; ne pas forcer signature ni changer fuses/bootloader.
Le transfert définitif reste à qualifier. Référence Arduino :
https://support.arduino.cc/hc/en-us/articles/4841602539164-Burn-the-bootloader-on-UNO-Mega-and-classic-Nano-using-another-Arduino
