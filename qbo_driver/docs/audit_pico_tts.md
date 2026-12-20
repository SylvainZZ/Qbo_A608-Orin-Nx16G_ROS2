# Audit PicoTTS – correctif de fiabilité (candidat)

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
  mute, câble, niveau analogique). Aucun gain supplémentaire ajouté.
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

## Validation

Tests de runtime sans ROS (sous-processus réels, échec, timeout, annulation,
arrêt, WAV tronqué, sink exact) et tests de contrat service/worker conditionnés
à la présence de ROS 2. Validation physique sur Jetson à effectuer : lecture
normale, faux sink (success=False et pas de true), retour à la configuration
normale, test de volume et vérification de diagnostics pendant la parole.
Vérifier aussi Ctrl+C pendant une phrase et absence de processus de lecture
orphelin. Pas de modification QBoard/SBE/listen dans cette branche.

## Niveau sonore

Le Pico génère le signal numérique; SoX ne fait ici qu'une conversion de
fréquence. La GUI/Pulse peut appliquer une atténuation globale et par flux,
et le mélangeur ALSA peut contrôler un gain matériel en plus. Comparer les
niveaux numériques (SoX stats), puis la sortie analogique et l'entrée de
l'amplificateur avant de modifier le gain. Ne pas confondre gain et puissance
électrique de l'amplificateur. La cause réelle de la baisse de volume n'est
pas encore établie.
