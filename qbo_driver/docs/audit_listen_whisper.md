# Audit Listen – fiabilité de la reconnaissance vocale (21 décembre 2026)

## Plateforme de référence

Qbo, Seeed A608 / NVIDIA Jetson Orin NX 16 Go, Ubuntu 22.04,
JetPack 6.1 (L4T R36.4.0), ROS 2 Humble.
Le venv `~/venvs/whisper` est une référence opérationnelle **à préserver**.
Aucune mise à jour pip, CUDA, cuDNN ou modification du venv dans cet audit.

| Composant | Version/configuration constatée |
|---|---|
| Python | 3.10.12 |
| CUDA / cuBLAS | 12.6 / 12.6.1.4 |
| cuDNN | 9.3.0.75 |
| CTranslate2 / faster-whisper | 4.6.3 / 1.2.1 |
| PyAV / NumPy | 12.0.0 / 1.26.4 |
| sounddevice / webrtcvad | 0.5.4 / 2.0.10 |
| huggingface-hub / tokenizers | 0.17.3 / 0.14.1 |
| PulseAudio | 15.99.1 |
| Microphone | Seeed reSpeaker XVF3800, USB 2886:001a |
| Modèle | small, cuda, int8_float16 |

Modèles tiny, small et medium présents dans le cache Hugging Face.
Chargement isolé de small en mode hors ligne : 2,032 s, CUDA confirmé.
ONNX Runtime absent du venv ; pas nécessaire au chemin validé
(WebRTC VAD, filtre VAD interne Whisper désactivé).

## Point de départ et périmètre

Le Listen fonctionnait sur GPU mais déclenchait le hard cap de 15 s même
au repos, annonçait un diagnostic OK après perte du microphone (PulseAudio
basculait sur l'entrée analogique de la carte mère) et pouvait lever une
erreur de double shutdown sous Humble. Le projet conserve les interfaces
ROS, les réglages ASR et le moteur existants. Aucun changement du TTS,
du SBE, des firmwares, des modèles ou de l'environnement Python embarqué.

## Contrat et fonctionnement

- Nœud `/qbo_listen`, sortie `/listen` (`qbo_msgs/msg/ListenResult` :
  sentence, confidence), abonnement `/tts_active` (Bool, reliable,
  transient local), diagnostic `/diagnostics` à 1 Hz, nom qbo_listen.
- Capture PCM16 16 kHz, deux canaux ouverts, canal ASR index 1 (base 0).
  Trames 20 ms, WebRTC VAD mode 2, pré-roll 300 ms, silence normal 400 ms.
  Durée minimale 300 ms, seuil speech_ratio 0,15 pour segments < 800 ms.
  Timeout souple 10 s suivi de silence 800 ms ; hard cap absolu 15 s
  depuis la première trame voisée, hors pré-roll. Aucun timeout en IDLE.
- Inférence small en français, beam_size 1, pas de contexte de la
  transcription précédente ; seuil confidence 0,5 (0,65 pour 1–2 mots),
  filtre des textes vides et hallucinations connues. Le score est
  un indicateur heuristique, pas une probabilité de transcription correcte.
- File FIFO bornée à 300 trames (6 s avec la config validée). Perte de
  trames, discontinuité de séquence : remise à zéro de la segmentation.
- Inhibition TTS + marge 500 ms : purge des trames, invalidation de
  la génération en cours, rejet d'une inférence devenue obsolète même
  si le cycle de parole s'est terminé pendant l'inférence.
- Arrêt : signal d'arrêt, annulation du timer, attente du worker avant
  destruction des publishers, try_shutdown pour Humble. Une inférence
  native en cours doit se terminer ; pas de garantie de délai absolu.

## Routage et reconnexion

Avec `pulseaudio_source_pattern: reSpeaker_XVF3800`, une source unique,
hors monitor, doit correspondre. Le worker définit la source Pulse par
défaut et ouvre le périphérique ALSA default ; il identifie son propre
flux par PID (ou propriétés du client), le déplace si nécessaire vers
la source attendue, puis vérifie effectivement son routage. Il ne
déplace pas les flux des autres applications. La sélection de la source
Pulse par défaut est un effet système, comme dans la version initiale.

Vérification périodique nominale 0,5 s et avant/après inférence.
Le contrôle n'est pas temps réel : exécution des commandes et inférence
peuvent augmenter cet intervalle. Si route incorrecte, périphérique absent,
flux inactif ou trames trop anciennes (>2 s), mise en WAITING_MIC,
invalidation des résultats/segments, purge audio, fermeture du flux puis
nouvelle tentative avec attente 2 s. Les commandes pactl sont bornées
à 1,5 s chacune. Le modèle reste chargé pendant les tentatives.
Pas de fallback volontaire sur la carte mère avec le pattern configuré.

Les diagnostics présentent la source réelle et attendue, identifiants
du flux et de la source, Route verified, Audio reconnects, âge des trames,
état, profondeur de file et compteurs. Audio reconnects compte les
rétablissements après une première capture réussie (première connexion
réussie après démarrage sans micro : compteur 0).
Une route non vérifiée depuis plus de 3 s donne ERROR.
En état normal, un GPU correctement chargé ne suffit pas à rendre le
diagnostic OK : capture et route doivent être valides.

Correctif locale : `pactl --format=json list ...` pouvait renvoyer
Invalid PulseAudio sources response. LC_ALL=C est désormais imposé
uniquement dans l'environnement des sous-processus pactl, avec décodage
UTF-8 et vérification de la forme JSON. L'hypothèse du séparateur décimal
français est cohérente avec l'observation ; l'absence de réponse JSON
valide n'a pas été reproduite avec un dump brut sur Jetson. Le message
suivant Configured microphone unavailable était un défaut réel USB,
pas une erreur de parsing.

## Validation sur Jetson le 21 décembre 2026

Référence logicielle finale testée : `c27f8eb` (branche
`feat/listen-reliability`). Compilation et **34/34 tests réussis**
confirmés par Sylvain. Les tests couvrent segmentation, inhibition,
publication, défaillance inférence, santé, invalidation/reprise capture,
sélection/routage Pulse et locale JSON. Ils ont aussi été relancés
hors matériel sur les mêmes blobs, 34/34.

| Essai matériel | Résultat observé |
|---|---|
| GPU small int8_float16 | OK ; chargement 1,486 s sur campagne finale |
| Reconnaissance française | OK ; scores observés ~0,74–0,87 |
| Silence / hard caps au repos | 0 hard cap pendant les essais |
| TTS / reprise de l'écoute | Aucun auto-écoutage signalé, reprise OK |
| Arrêt Ctrl+C | Propre, confirmé sur version intermédiaire |
| Démarrage sans micro | Attente ~451,5 s, puis capture active sans redémarrage |
| Débranchement après capture active | Défaut détecté, diagnostic non OK |
| Rebranchement | Diagnostic OK, Audio reconnects = 1, transcription reprise |
| Persistance du modèle | Pas de nouveau chargement dans les logs |

Extrait diagnostic après première récupération, avant le second cycle :
Route verified=True, Capture source ID=5, Capture stream ID=9,
Audio reconnects=0, Audio stream=Active, Frame age s=0,016,
Inference failures=0, Hard caps=0, Dropped frames=0.
Dernière inférence 0,456 s, RTF 0,351 ; les phrases mesurées pendant les
essais ont donné environ 0,46–0,61 s d'inférence. Les compteurs et l'état
TRANSCRIBING varient selon le moment du prélèvement.

Second cycle : le noyau signale une perte à 09:05:08 (device 11)
et une réénumération à 09:06:04 (device 12), même chemin 1-3.2.
Le Listen signale la perte à 1797840309.435 et la reprise à
1797840366.423, soit ~57 s d'indisponibilité (temps de débranchement
inclus, pas le délai logiciel seul). Reprise de la transcription
à 1797840385.520, score 0,74, inférence 0,528 s.
L'opérateur confirme diagnostic OK et Audio reconnects=1.
Fusion dans main autorisée le 21 décembre 2026.

## Incident USB à suivre (hors code)

Lors du premier débranchement, l'ancien chemin 1-2.4.3 a donné
`device descriptor read/64, error -71`. Le ReSpeaker était absent de
lsusb, ALSA et PulseAudio alors que ses LED étaient allumées.
Changement de port : reconnaissance USB 2886:001a sur 1-3.2,
puis récupération automatique du Listen environ 2 s après
la réénumération d'après les horodatages. Le second cycle sur ce port
est concluant. La cause exacte (hub, câble, connecteur, alimentation
ou périphérique) reste non démontrée. Pas de modification du noyau,
pilote USB, firmware ou réglage d'alimentation. Conserver ce point
pour une étude matérielle séparée.

## Reproduction et maintenance

Compilation hors venv Whisper, depuis ~/qbo_ws, avec l'outil de build
déjà préparé si nécessaire (Setuptools 79.0.1 isolé) :

```bash
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
cd ~/qbo_ws/src/qbo_driver
python3 -m unittest discover -s test -p 'test_listen*.py' -v
```

Dans un terminal ROS sourcé, activer le venv existant et lancer :

```bash
source ~/venvs/whisper/bin/activate
HF_HUB_OFFLINE=1 python -m qbo_driver.listen_whisper \
  --ros-args --params-file ~/qbo_ws/src/qbo_driver/config/listen_whisper.yaml
```

Contrôler /listen, /diagnostics, pactl list short sources, lsusb,
cat /proc/asound/cards. En cas d'erreur JSON :
`LC_ALL=C pactl --format=json list sources | python3 -m json.tool`.
Le warning pkg_resources de webrtcvad n'empêche pas le lancement ;
ne pas mettre à jour le venv pour le supprimer.

## Clôture et suivi

Validé : chemin nominal et récupération USB réelle, inhibition TTS,
tests logiciels et observabilité. Les erreurs lexicales (Qbo/Cubéo,
Tao/Taro) restent possibles ; à traiter ultérieurement au niveau
adapté sans modifier le modèle à ce stade. Les performances mesurées
ne sont pas un benchmark en charge concurrente AIML/vision.
Le comportement sans pattern Pulse et les délais extrêmes d'inférence
ne font pas partie de cette validation matérielle. Ne pas extrapoler
la réussite du port USB testé à tous les hubs. Le script ne doit pas
être considéré comme une barrière de sécurité physique.
Prochaine étape proposée : audit AIML, avant intégration SBE et
animation de la bouche QBoard2.
