# D6.1 — première interface SBE / AIML V2

29 décembre 2026. Implémentation candidate ; qualification robot en attente.

## Périmètre
- Service additif DialogueTurn v1. Identifiants d'échange et de tour,
  rattachement à la question, type de question, texte. Réponse typée
  et corrélée. Aucune autorisation d'action, aucun fait matériel fourni
  par le client. Le service n'est annoncé que si V2 a été chargé.
- Dans AIML, lexique initial contextuel français borné, avec abstention
  hors formulations connues. Les délais explicites 1..900 s sont
  des souhaits humains, pas une autonomie ni un délai de sûreté.
  Les intentions usuelles utilisent RuntimeV2.handle_structured ;
  une lecture technique demande au SBE les faits, une action est bloquée.
  GenerateText, corpus qualifié, empreintes et logique V2 restent inchangés.
- Client asynchrone réutilisable dans qbo_social, validation de réponse
  et outil installé dialogue_contract_check, sans modifier les callbacks
  de Behavior Engine ou Action Executor actuellement qualifiés.
- Whisper : log_transcripts=false par défaut et dans le YAML, paramètre
  de démarrage seulement. Le topic /listen reste une transcription
  technique en mémoire vive ; aucune captation supplémentaire ni
  mémoire de dialogue n'est activée.
- Contrôle énergétique étendu aux quatre profils, explicitement avec
  --expect-dialogue. Préserver le bootstrap D5 et l'arrêt manuel.
- Les profils VOICE_INPUT et CONVERSATION_ENGINE sont lancés
  manuellement pour cette première qualification ; pas de nouveau
  démarrage automatique ni de changement du graphe d'exécution SBE.

## Tests
Tests unitaires locaux : 7 AIML, 4 validation client, 6 attentes
énergétiques (dont le cas quatre profils). Compilation syntaxique Python.
Les appels ROS ne sont pas exécutables dans l'environnement de travail :
les interfaces ROS, le modèle V2 embarqué et le vrai matériel doivent
être qualifiés sur Qbo. Le probe intégré vérifie disponibilité des
diagnostics, service, classes contextuelles, lecture énergétique,
réponse d'identité V2 et blocage d'une demande de commande.
Aucune requête réelle au TTS, aucun profil commandé par les probes.

## Suite
Après PASS réel : étendre l'admission one-shot des profils,
implémenter le cycle de session et sa fenêtre après TTS, puis
connecter le client au Behavior Engine et Action Executor avec
la mémoire locale d'échange à 90 jours et contrôle de confidentialité.
Le lexique contextuel est un périmètre initial et non une compréhension
libre de toutes les réponses françaises ; extension sur corpus distinct
à partir des essais, sans modifier silencieusement le bank V2 qualifié.
