# D6.4 — mémoire locale des échanges

Candidat à qualifier sur Qbo après D6.3 PASS, 29 décembre 2026.
Seul qbo_social évolue ; AIML V2, Whisper, Pico, Bringup et interface
inchangés. Les cinq processus déjà installés sont conservés.

## Conservation et modèle

Base privée distincte : ~/.local/share/qbo/dialogue/dialogue.sqlite3
(répertoire 0700, fichier 0600, propriétaire courant, hors Git).
L'énergie conserve sa base et sa rétention indépendantes. La mémoire
des échanges est activée dans social.launch.py par
dialogue_memory_enabled=True et dialogue_memory_retention_days=90.
Le Behavior Engine alimente une file bornée (128 événements), un thread
possède SQLite (WAL, synchronous FULL, secure_delete, verrou mono-écrivain).
Une saturation, une permission erronée ou un disque indisponible
s'affiche dans dialogue_state.memory, sans empêcher les échanges,
la surveillance ou les alertes D5. Aucune lecture de la mémoire pour
prendre une décision en temps réel ; aucun texte journalisé dans
les logs des nouvelles classes.

runs : identifiant du processus écrivain, début et fin UTC, état
RUNNING/CLOSED/INTERRUPTED. Une interruption détectée au prochain
démarrage ne fabrique pas d'heure de fin. events : identifiants
exchange_id, turn_id, reply_to, heure UTC d'enregistrement et
horodatage ROS quand disponible, type d'événement, classe AIML,
délai humain demandé, résultat, indicateur applied, contexte énergétique.
Les événements sont append-only ; OPEN/CLOSE et WINDOW_OPEN indiquent
les bornes effectivement observées, non un échange inventé. Un résultat
TTS tardif d'une opération déjà émise peut être conservé après CLOSE,
sans réouvrir la conversation (applied=False).

Texte uniquement pour HUMAN_RECOGNIZED / WAKE_ACCEPTED (transcription
admise + confiance, pas d'identité humaine) et SPEECH_INTENT (phrase
effectivement envoyée au circuit restreint, pas une preuve de lecture).
AIML_INTENT et AIML_RESULT conservent corrélation, classe, intention et
délai ; aucune réponse générée mais non envoyée à Pico n'est gardée
comme parole. SPEECH_RESULT indique le résultat du service ; un TTS
confirmé ne prouve pas l'audibilité physique. action_executed=0 et
audible_confirmed=NULL. Une recharge déclarée par la personne n'est
pas une mesure QBoard. Une annonce D5 réelle et son éventuelle réponse
RECHARGE_REQUEST partagent le même exchange_id ; le question turn_id
est l'identifiant de l'annonce. Les tests sont distingués
(HEARING_TEST, ENERGY_TEST). Aucun audio enregistré, aucun abonnement
supplémentaire à /listen. Les paroles non admises hors fenêtre ne sont
pas écrites ; pendant une fenêtre ouverte, une transcription peut
cependant venir d'une personne ambiante (pas d'authentification
ni de vérification du locuteur).

Chaque événement contient un contexte projeté de la décision fraîche :
source, tension, puissance partielle Jetson, températures, profils,
modes, raisons, horodatage décision/World Model/observation et session
énergétique lorsque connue. L'identifiant de session et le timestamp
facilitent le rapprochement avec les mesures sur disque ; la cadence
décennale des échantillons ne garantit pas une mesure SQLite pour
chaque événement. Pas d'estimation SOC, courant, puissance totale
ou autonomie. En cas de décision périmée, contexte explicitement
indisponible ; jamais de restauration à partir du passé.

90 jours par date d'événement, purge à l'ouverture puis toutes les
heures, y compris au repos. Les anciens runs vides sont supprimés.
Les checkpoints WAL limitent les résidus SQLite ; cette politique ne
promet pas l'effacement des sauvegardes/Snapshots du système de fichiers
ni un chiffrement disque. Ne jamais copier la base ou les sidecars dans
Git, ni partager les paroles du rapport sans accord. Rapport terminal
sans texte par défaut ; --show-text exige un exchange_id explicite.

## Tests

164 tests locaux PASS (148 existants et 16 supplémentaires : 10 stockage,
5 trajectoires du SBE avec faux DDS et SQLite, 1 lien de référence
énergétique). Python compilé. Aucun essai acoustique ou ROS réel dans
cet environnement. Rejeu de perte de mémoire, réouverture, rétention,
verrou, échec permission/schéma, interruption, résultat tardif, dialogue
utilisateur et question de Qbo, D5 lié à son contexte.

## Qualification réelle

Sans modifier les profils ni débrancher le chargeur : mettre à jour,
arrêter uniquement qbo_social_energy, compiler qbo_social sans symlink,
relancer le service. Les admissions de boot restent consommées.
1. energy_runtime_check avec --expect-dialogue-session et
   --expect-dialogue-memory : vérifier writer RUNNING, même run 90 jours,
   zéro perte et aucune écriture de dialogue durant 60 s au calme.
2. dialogue_session_check --expect-memory (paramètre test activé
   explicitement). Le probe demande une phrase sans mot d'adresse puis
   attend 12 s : pas d'échange ni écriture, pas d'inférence de reconnaissance
   faute d'abonnement au flux brut. Ensuite vraie question énergétique,
   expiration, question Qbo et réponse sans mot d'adresse. Vérification
   SQLite en lecture seule des deux ID, contenu non affiché, corrélation,
   clôtures, références énergétiques, même run et queue drainée.
3. Désactiver dialogue_test_enabled. Rapport local en lecture seule.
   Pour une qualification durable complémentaire, redémarrer uniquement
   qbo_social_energy ; rapport des deux anciens exchange_id, état CLOSED
   du run précédent ; aucun rejeu, les fenêtres repartent IDLE.

D6.4 conserve notamment DEFER et le délai demandé. Elle n'active pas
encore de rappel ni de politique de planification de recharge : le
SBE ne doit jamais prendre un délai humain pour une autorisation de
retarder une alerte critique. Étape suivante après validation : suivi
d'une demande de recharge en attente, constat physique, rappel borné
sur état toujours faible. Pas d'action HA, mouvement, profil ou
recharge et aucun essai de décharge provoquée.

## Résultat Qbo — 29 décembre 2026

Qualification D6.4 réelle PASS : fenêtre calme de 60 s sans écriture
de dialogue ; deux échanges vocaux corrélés (8 et 10 événements),
18 événements écrits, aucune perte, liens énergétiques présents.
L'opérateur confirme le dialogue audible. Après redémarrage du SBE,
les deux échanges de qualification et quatre échanges ordinaires sont
toujours visibles, avec le run précédent CLOSED. Ceci valide la
persistance, pas la justesse de chaque transcription ou réponse.
