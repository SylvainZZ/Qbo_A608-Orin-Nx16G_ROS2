# QBoard2 — Phase 2C.1 : enveloppe de parole hors lecture
22 décembre 2026 — feat/qboard2-audit, base 9c0c9fe.
Phase 2B validée sur Qbo (8 CTest, trois probes ROS consécutifs).
Firmware V3 RC1, qbo_arduqbo, SBE, AIML, Listen, TTS de production
et environnements Python inchangés.

## Objectif et périmètre

PicoTTS génère un WAV PCM16, le convertit à 48 kHz si SoX est
disponible, puis applique la normalisation déjà validée (-3 dBFS,
gain max +6 dB). Le module indépendant tts_mouth_envelope.py prépare
les niveaux numériques 0..4 à partir du fichier final, juste avant
ce qui sera la lecture. Il n'ouvre aucun flux audio, ne publie
aucun topic ROS, ne réclame aucun couple et ne commande aucune LED.
Il ne modifie pas le WAV, n'ajoute pas de dépendance et n'est pas
encore appelé par _process_item de tts_pico.py. La sortie audio
continue ainsi de fonctionner exactement comme avant.

Le niveau 0 est la forme de bouche au repos au sein d'une animation
armée (masque RC1 0x07C000), pas l'extinction générale. Les niveaux
1..4 sélectionnent les masques historiques V2/V3, non des nombres
linéaires de LEDs. Le désarmement / retour expression sera la
responsabilité du propriétaire de session en phase 2C.2/2C.3.

## Algorithme

1. Vérifier format PCM16 non compressé, mono/stéréo, 8–96 kHz,
   non vide, durée <=120 s (limite actuelle d'une requête TTS).
   Refuser WAV incomplet/tronqué, frame partielle, format incompatible.
2. Lire par fenêtres non chevauchantes de 40 ms (25 Hz au réglage
   par défaut); bornes calculées en nombre entier de frames PCM :
   floor(i * sample_rate * window_ms / 1000). Dernière fenêtre
   raccourcie à EOF, pas de dérive accumulée, zéro padding ou durée
   inventée. Les offsets sont exprimés en frames par canal.
3. RMS AC (soustraction de la moyenne de chaque fenêtre) en dBFS.
   Calcul avec sommes entières pour éviter annulation numérique
   pour signaux faibles ou décalage DC. En stéréo, canal dont le RMS
   AC est le plus élevé : pas d'annulation gauche/droite en opposition
   de phase. Ce choix n'est pas une prédiction exacte du volume
   acoustique perçu. Une fenêtre constante/silencieuse donne null.
4. Quantification avec seuils de Schmitt, puis lissage par limitation
   de vitesse de variation de l'ouverture continue, arrondie à
   l'entier le plus proche. L'hystérésis évite les basculements
   autour d'un seuil ; une fenêtre de silence exact cible 0.
   Le niveau lissé peut rester non nul durant la fermeture.
5. Retour immutable d'une timeline : start_sample, sample_count,
   rms_dbfs, target_level, level. Chaque fenêtre est tenue sur son
   intervalle [start_sample, start_sample + sample_count).
   L'analyse hors lecture connaît la fenêtre à venir (lookahead
   maximal une fenêtre). La phase 2C.2 devra aligner ces offsets
   sur le démarrage effectif de la sortie audio. Aucun délai absolu
   de lecture ou synchronisation acoustique n'est garanti ici.
   Pas de fenêtre fictive à EOF, même si last_level est non nul.
   Arrêt explicite de la session d'animation obligatoire à EOF.
6. Annulation / arrêt / expiration contrôlés avant et pendant
   l'analyse (au moins une fois par fenêtre), via ensure_live,
   compatible avec TTSRequestItem. Aucun résultat partiel retourné
   en cas d'échec. Jusqu'à 6 000 fenêtres pour 120 s et cadence
   maximale autorisée de 50 Hz (20 ms).

Paramètres initiaux, tous réglables via EnvelopeConfig et CLI :

| Réglage | Défaut | Unité / limites |
|---|---:|---|
| Fenêtre | 40 | ms, entier 20..100 |
| Niveau 1 | -42 | dBFS RMS |
| Niveau 2 | -32 | dBFS RMS |
| Niveau 3 | -24 | dBFS RMS |
| Niveau 4 | -16 | dBFS RMS |
| Hystérésis | 2 | dB, 0..6 ; seuil descendant = seuil montant - hystérésis |
| Attaque | 60 | ms pour parcourir 0→4 |
| Relâchement | 120 | ms pour parcourir 4→0 |

Les quatre seuils doivent être croissants, espacés de plus que
l'hystérésis et compris dans [-80, 0[ dBFS. Une attaque ou un
relâchement de 0 désactive ce lissage directionnel. À 25 Hz,
le saut maximal théorique à la montée est de 3 niveaux quantifiés,
contre 4 sans lissage ; à la descente, 2 niveaux quantifiés.
Ces réglages seront ajustés visuellement sur Qbo après raccordement.

## Banc hors lecture

Depuis le dépôt (aucune compilation/installation nécessaire) :

```bash
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python3 -m unittest discover \
  -s test -p 'test_tts*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" python3 -m qbo_driver.tts_mouth_benchmark \
  --synthetic-only

PYTHONPATH="$PWD:$PYTHONPATH" python3 -m qbo_driver.tts_mouth_benchmark \
  --json > "$HOME/qbo_mouth_phase2c1.json"
```

Le benchmark ne lance ni paplay, ni aplay, ni ROS. Il crée dans un
répertoire temporaire :
- un signal synthétique déterministe à 48 kHz avec niveaux, pics
  courts et silences, de 1,760 s / 44 fenêtres ;
- trois phrases fr-FR réelles, via pico2wave, SoX si disponible et
  le véritable normalize_pcm16 du TTS (-3 dBFS, gain max 6 dB).
  Les phrases sont directement données à Pico (pas de preprocessing
  de prononciation du node dans ce banc isolé).
Les fichiers temporaires sont supprimés en fin de benchmark.
Les délais de synthèse et conversion sont bornés par run_checked.
Si Pico absent, l'essai réel échoue explicitement, plutôt que
prétendre qu'il est validé. --synthetic-only reste disponible.

Le rapport compare niveau cible (après hystérésis, avant lissage)
et niveau lissé : fractions / durées cumulées aux niveaux 0..4,
nombre de changements, somme des amplitudes des sauts (total
variation), saut maximal et dernier niveau. Il inclut les frames,
le temps de traitement et le rapport temps d'analyse/durée audio.
Les transitions intermédiaires peuvent accroître le nombre de
changements tout en réduisant les mouvements brusques. Ne pas
utiliser le seul nombre de changements comme métrique de qualité.
La variation ne comprend pas le désarmement après EOF.

Analyse possible de tout WAV final avec des réglages différents :

```bash
PYTHONPATH="$PWD:$PYTHONPATH" python3 -m qbo_driver.tts_mouth_envelope \
  /chemin/voix_normalisee.wav --attack-ms 80 --release-ms 160 --summary-only
```

La commande écrit du JSON sur stdout (sans lecture). Omettre
--summary-only pour obtenir les offsets exacts, durées et niveaux.

## Validation locale et critères Jetson

47 cas TTS découverts sur hôte Python 3.12 : 42 réussis et 5
intégrations ROS ignorées (Humble absent). Les 20 nouveaux cas
sont réussis : cinq niveaux, silence/DC, hystérésis, limites de
pente et pic isolé, durée partielle et fréquence non divisible,
5 fréquences, stéréo antiphase, RMS full-scale, rapport JSON,
WAV inchangé après normalisation, formats/données invalides,
limite durée, annulation et benchmark synthétique + pipeline
avec simulateur de subprocess Pico/SoX. Pico2wave et SoX ne sont
pas installés sur cet hôte ; pas de benchmark réel de diction.

Sur le signal synthétique local : 44 fenêtres / 1,760 s,
variation totale cible 24 → lissée 20, saut maximal 4 → 3,
niveau final 0, analyse environ 5 ms (mesure sur hôte, pas Orin).
Le nombre de changements passe de 8 à 12 (paliers intermédiaires).
Ne pas en déduire une qualité de synchronisation physique.

À valider sur Qbo : 47 tests (dont intégrations si disponibles
dans l'environnement système ROS), rapport JSON sur les trois
phrases, durée exacte et niveaux bornés, couverture significative
des niveaux, temps d'analyse faible face à la durée audio.
Vérifier en particulier qu'une voix normalisée ne reste pas
majoritairement au maximum et que les silences entraînent la
fermeture. Ajustements si nécessaire avant phase 2C.2.

Phase 2C.2 : branchement de l'enveloppe au chemin de lecture,
sans compromettre la parole lorsqu'une animation échoue ;
phase 2C.3 : session/horodatage, interruptions, défauts,
protection contre messages tardifs ; phase 2C.4 : tests
physiques et compensation de latence/lissage. Pas d'animation
de la bouche ni de changement du protocole à cette étape.

## Clôture sur Qbo — 22 décembre 2026

47/47 tests confirmés par Sylvain. Rapport qbo_mouth_phase2c1.json :
410 fenêtres contiguës, PCM mono 48 kHz, aucun échantillon perdu.

| Signal | Durée (s) | Fenêtres | Analyse (ms) | Variation brute → lissée | Niveau final |
|---|---:|---:|---:|---:|---:|
| Synthétique | 1,760 | 44 | 7,66 | 24 → 20 | 0 |
| Salutation | 3,612 | 91 | 16,72 | 64 → 56 | 0 |
| Conversation | 5,548 | 139 | 25,14 | 104 → 88 | 0 |
| Alerte batterie | 5,424 | 136 | 25,05 | 92 → 84 | 0 |

Essai synthétique indépendant : 7,74 ms. Analyse réelle <0,47 %
de la durée de parole; normalisation à -3 dBFS (gain 2,75 à 3,31 dB).
Saut maximal 4 → 3 sur les quatre cas. Niveaux 3+4 occupent
44 à 52 % environ de la parole réelle (silences inclus);
niveau 4 seul 26 à 33 %. Retour au niveau 0 sur les
572 à 624 dernières ms des phrases Pico; 10 à 11 transitions/s.
Aucun changement des seuils avant observation physique.
Phase 2C.1 validée; la synchronisation acoustique n'a pas encore
été mesurée. La phase 2C.2 introduit directement un transport
de session horodaté plutôt qu'un raccordement UInt8 non protégé.
