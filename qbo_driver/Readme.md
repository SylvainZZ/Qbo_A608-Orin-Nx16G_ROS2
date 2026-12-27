# qbo_driver — audio, conversation et diagnostic Orin

La chaîne nominale qualifiée utilise les profils indépendants du
[Bringup Manager](../qbo_bringup/README.md), et non l'ancien launch
`qbo_audio.launch.py`. En exploitation nominale, demander les profils
via le manager ou l'interface web ; ne pas lancer les mêmes nodes en
parallèle d'un profil actif.

| Fonction | Profil / exécutable | Ressources |
| --- | --- | --- |
| Diagnostic Orin A608 | MINIMAL, `OrinA608Diag` | `config/OrinA608Diag_param.yaml` |
| Listen | VOICE_INPUT, `listen_whisper.py` via venv Whisper | `config/listen_whisper.yaml` |
| Talk | VOICE_OUTPUT, `qbo_tts_pico` | `config/qbo_tts_pico.yaml`, `config/qbo_tts_pico_head_v3.yaml`, dictionnaire de prononciation |
| Conversation | CONVERSATION_ENGINE, AIML V2 via venv AIML | `config/qbo_aiml.yaml`, référentiels de connaissances et ressources AIML locales |

MINIMAL est le prérequis technique des trois profils audio/conversation.
L'orchestration sociale et l'enchaînement Listen → AIML → TTS sont des
responsabilités distinctes : ils ne sont pas activés automatiquement par
la simple présence des trois profils.

## Références opérationnelles et de qualification

- [AIML V2](qbo_aiml.md) : démarrage, architecture, contrats, maintenance.
- [Audit Listen/Whisper](docs/audit_listen_whisper.md) : chaîne audio,
  segmentation, sélection du micro et qualification.
- [Audit PicoTTS](docs/audit_pico_tts.md) : sortie, garde d'inhibition
  et tests.
- [Diagnostics Orin](docs/orin_diagnostics.md).
- [Audits AIML et audio](docs/) : preuves historiques et procédures
  spécifiques à leurs jalons.

Pour les essais autonomes, consulter les procédures de qualification et
arrêter au préalable les profils qui démarrent les mêmes nodes. Le launch
`audio_stack.launch.py` reste disponible pour un usage autonome de banc ;
il n'est pas le démarrage nominal supervisé.

## Compatibilité et archives

`qbo_audio.launch.py` utilise encore `qbo_talk` (ancien moteur Talk)
et reste installé pour des usages historiques. Il n'est pas le chemin
recommandé pour le fonctionnement actuel. Les anciens launchs caméra et
moteurs audio non arbitrés sont conservés, sans les confondre avec la
chaîne qualifiée.

- [Ancien guide Talk/Listen](docs/archive/Readme-legacy.md).
- [Ancienne installation Talk/Listen](docs/archive/Setup_ListenTalk-legacy.md).
- [Ancienne architecture AIML / Event System](docs/archive/AIML_ARCHITECTURE-legacy.md).

Ces archives reproduisent les guides historiques, avec des exemples
potentiellement obsolètes. Les audits conservent leurs chemins d'origine
afin de ne pas rompre les références aux preuves de qualification.
