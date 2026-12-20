# Audit PicoTTS – fiabilité et normalisation (20 décembre 2026)

## Point de départ

Sur Qbo, le service `/qbo_driver/say_to_TTS` (`qbo_msgs/srv/Text2Speach`)
répondait success=True même avec un sink Pulse inexistant. Le lecteur paplay
retournait une erreur mais son code de sortie était ignoré. Le signal
`/tts_active` passait également à vrai dans ce cas. Le fonctionnement normal
avait été confirmé par une phrase audible et un cycle true/false.

## Contrat conservé

- PicoTTS, dictionnaire de prononciation, conversion SoX vers 48 kHz si disponible.
- Service et topics inchangés, volume demandé 80 %, sortie analogique existante.
- Mode synchrone : succès uniquement après lecture terminée sans erreur du lecteur.
  En mode asynchrone, succès signifie uniquement mise en file. Texte vide :
  opération sans effet acceptée, comme auparavant.
- Le retour du lecteur n'est pas une preuve de son audible (amplificateur,
  mute, câble, niveau analogique). Normalisation vocale bornée, sans modifier le mixeur.
- Le signal d'activité représente une tentative de lecture en cours, pas une
  mesure acoustique. Le sink Pulse est vérifié avant de publier true.
- Fallback ALSA uniquement si paplay manque, jamais si le sink choisi est absent.
  Si SoX est absent, WAV natif avec avertissement; si conversion échoue, échec.
- Les temporisations sont monotoniques, indépendantes de l'horloge ROS :
  Pulse 3 s par commande, synthèse 10 s, conversion 10 s, lecture durée WAV + 5 s,
  requête totale 120 s à compter de son admission. Les requêtes expirées ne sont
  pas lues. L'arrêt annule les tâches en attente et interrompt les sous-processus.
- Exécuteur multithread : service, réglage volume et diagnostics dans des
  groupes distincts; la lecture reste séquentielle. En mode synchrone,
  les appels ROS attendant une admission ne sont pas inclus dans le délai interne.
- Diagnostic `TTS Status` : résultats, file, activité, erreurs, durées,
  backend et volume demandé. Niveaux compatibles avec Humble.
  Le dernier échec reste signalé jusqu'à une requête traitée avec succès.

## Validation de la fiabilité (20 décembre 2026)

Sur Jetson (commit 71912af): compilation et 13/13 tests réussis. Service
synchrone confirmé: sink réel success=True (5,559 s, cycle true/false);
sink inexistant success=False (0,878 s, aucun true pendant le défaut).
QoS de /tts_active et interfaces conservées. Le diagnostic a été validé lors
de la seconde campagne décrite ci-dessous. Pas de modification
QBoard/SBE/listen dans cette branche.

## Niveau sonore – mesures et décision

Le signal PicoTTS converti par SoX de 16 à 48 kHz ne présente aucune perte
mesurable de niveau (crête -6,89 puis -6,88 dBFS, RMS inchangé). Sur une
seconde phrase de 4,368 s, normaliser hors ROS à -3 dBFS a donné :

| Mesure | Original | Normalisé |
|---|---:|---:|
| Crête dBFS | -6,88 | -3,00 |
| RMS dBFS | -18,67 | -14,78 |
| Facteur de crête | 3,88 | 3,88 |

L'écoute a révélé une amélioration légère après normalisation, pas de
différence perceptible rapportée entre volume 80 et 90 %. Pendant les deux
lectures à 80 %, le flux était à 100 % (0 dB), le sink analogique à
80 % (-5,81 dB), sans mute. Le relevé du mixeur au repos indique notamment
DAC1/DAC2, HP et OUT à 0 dB; le routage configuré est ADMAIF1 vers I2S2.
Ces observations n'établissent ni le niveau électrique réel en sortie
analogique ni le chemin interne actif du codec en lecture.
La cause de la perte historique de puissance depuis le changement de carte
mère reste à mesurer; étude analogique reportée. Aucun boost ALSA/QBoard.

## Normalisation intégrée – validée sur Qbo

Paramètres YAML, applicables aussi via les paramètres ROS du nœud :
- audio_normalization_enabled: true
- audio_normalization_peak_db: -3.0 (plage -60 à -0,1 dBFS)
- audio_normalization_max_gain_db: 6.0 (plage 0 à 6 dB)

Après la conversion SoX habituelle (ou sur WAV natif si SoX absent), traitement
PCM16 via bibliothèque standard Python : mesure de la crête absolue réelle
de tous les canaux, puis application d'un gain unique calculé comme
min(cible - crête, plafond). Si le signal dépasse la cible, il est atténué.
Le silence reste inchangé; aucune amplification du bruit au-delà du plafond.
Le traitement utilise des blocs et vérifie l'annulation et le délai global.
Pas de compression, égalisation ni modification du volume Pulse (80 %).
Un WAV incorrect ou une configuration hors plage fait échouer la demande
avant publication de true; le mode désactivé conserve le WAV sans traitement.
Les valeurs diagnostiques sont réinitialisées à chaque requête traitée :
Normalization state, Audio Peak Before dBFS, Audio Peak After dBFS,
Normalization Gain dB (gain nominal appliqué, crêtes mesurées sur le PCM).
Si la normalisation est désactivée, les crêtes sont n/a et le gain est 0.
Pour le silence, les crêtes sont n/a. Aucun impact sur la musique externe.

Tests locaux : PCM16 de référence, limite de gain, atténuation, silence,
canaux et durée, WAV tronqué ou invalide, réglages hors plage, annulation.
Les tests de pipeline conditionnés à ROS Humble examinent le fichier
effectivement passé au lecteur, l'option désactivée et l'absence de signal
d'activité lors d'un échec.

## Validation finale sur Jetson – 20 décembre 2026

Référence testée : `e39aa20` (Ubuntu 22.04, JetPack 6.1, ROS 2 Humble).
Compilation confirmée par l'opérateur. Suite `test_tts*.py` :
**27 tests réussis en 1,044 s**, aucun échec. Démarrage normal, dictionnaire
de prononciation chargé (32 entrées), service disponible.

Phrase de référence : « Bonjour Sylvain. Mon système de synthèse vocale est
opérationnel. » Réponse du service : `success=True`.

| Diagnostic `qbo_tts_pico: TTS Status` | Valeur observée |
|---|---|
| Niveau / message | OK (0) |
| Moteur / langue | PicoTTS / fr-FR |
| Backend / sortie | pulse / alsa_output.platform-sound.analog-stereo |
| Volume demandé | 80 % |
| Erreur de volume | None |
| Active / Queue depth | False / 0 |
| Accepted / Completed / Failed / Rejected | 1 / 1 / 0 / 0 |
| Last result | OK |
| Synthesis s (synthèse et préparation du WAV) | 0,237 s |
| Normalization enabled / state | True / Normalized |
| Audio Peak Before dBFS | -5,86 |
| Audio Peak After dBFS | -3,00 |
| Normalization Gain dB | +2,86 |
| Playback s | 4,597 s |

La cible de -3 dBFS est atteinte avec un gain inférieur au plafond de 6 dB.
Le nœud retourne à l'état inactif après lecture et la file est vide.
L'opérateur autorise la fusion dans main le 20 décembre 2026.

### Clôture et suivi

- Validé : compilation Humble, 27 tests, synthèse normale, diagnostic et
  normalisation. Le défaut de sink inexistant a été vérifié physiquement
  sur 71912af ; la version intégrée dispose des tests de pipeline en plus.
- À vérifier lors d'une future non-régression : répéter le faux sink sur
  la version intégrée, interruption Ctrl+C pendant une phrase et absence
  de lecteur orphelin. Ne pas présenter ces essais physiques comme réalisés.
- Reporté : mesure électrique de la liaison analogique A608/amplificateur.
  Aucun réglage ALSA ou matériel modifié.
- Prochaine étape de la feuille de route : audit de `qbo_listen` / Whisper,
  ReSpeaker et coordination écoute/parole ; animation de la bouche plus tard.
