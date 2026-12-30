# D6.5 — demande de recharge suivie, rappels autonomes

## Contrat et limites

Le System Mode Manager demeure l'unique arbitre du mode énergétique.
Le Behavior Engine, à travers DialogueBehavior et une petite politique
pure RechargeFollowup, suit une demande uniquement si la décision
actuelle est qualifiée LOW_BATTERY / REQUEST_RECHARGE / BATTERY.
L'annonce fixe D5 et son Action Executor restent la seule chaîne TTS
autorisée pour cette alerte. Pas de nouveau node, service, profil ou
interface ROS ; aucune commande de mouvement, d'alimentation, HA,
recharge automatique ou arrêt système.

L'AIML V2 interprète une réponse à la question contextualisée.
L'identifiant de l'échange est celui ouvert après TTS_CONFIRMED.
Seul un résultat courant, corrélé, appliqué, et de classe ACCEPT,
DEFER, REFUSE ou CLAIM_DONE peut modifier la prochaine échéance.
La déclaration humaine n'est jamais une confirmation de branchement.
ASK_REASON et CLARIFY n'ouvrent pas un nouveau délai.

| Réponse | Délai de rappel si toujours faible |
|---|---|
| Aucune, ou ACCEPT/CLAIM_DONE | 120 s (depuis résultat TTS ou réponse) |
| DEFER avec délai explicite | délai demandé, minimum 60 s, maximum 900 s |
| DEFER non chiffré ou REFUSE | 300 s |
| Échec, suppression, timeout TTS | 120 s après résultat/expiration, pas de retry immédiat |

Le ledger D5 persistant limite RECHARGE à une tentative par 60 s au
minimum ; les autres annonces gardent 120 s. Les rappels sans délai
explicite ou après échec gardent les temporisations du tableau.
Un épisode autorise au plus quatre demandes (initiale + trois rappels,
y compris tentatives non confirmées). Après cela, REMINDER_LIMIT
reste visible ; l'alerte critique D5 reste indépendante et prioritaire,
y compris pendant une attente ou une conversation. Un délai demandé
n'est pas une garantie d'autonomie ou de silence en cas de criticité.

Une source EXTERNAL_CHARGE_DECLARED ou EXTERNAL_FULL_DECLARED, sur
décision cohérente et confirmée, clôture le suivi ; ce n'est pas une
mesure du courant. Un retour NORMAL sur batterie cohérent clôture
également. Données absentes, contradictoires, transition non confirmée
ou criticité : suspension du rappel ordinaire ; aucune extrapolation.
L'échéance utilise une horloge monotone, sans échéance UTC interprétée.
Le profil VOICE_OUTPUT doit être actif ; TTS et fraîcheur sont contrôlés
à nouveau par Action Executor lors de l'envoi. STOP manuel respecté.

## Mémoire et supervision

Le statut recharge_followup est publié sur les topics existants
energy_behavior et dialogue_state : épisode, état, motif, classe
humaine, délai demandé, temps restant, tentatives et corrélations.
Les changements significatifs (pas le compte à rebours à chaque tick)
alimentent un enregistrement RECHARGE_FOLLOWUP du journal SQLite
privé, relié aux échanges RECHARGE_REQUEST. OPEN, FOLLOWUP_STATE et
CLOSE sans nouveau schéma ni stockage de parole ambiante.
Rapport terminal sans texte par défaut. Les traces restent 90 jours.

Le journal est durable, mais ce premier ordonnanceur est en mémoire
vive : après redémarrage du SBE, une nouvelle décision faible peut
ouvrir un nouvel épisode. Les anciens délais ne sont pas rejoués ;
le ledger D5 empêche une nouvelle tentative RECHARGE avant 60 s
et garde 120 s pour les autres annonces dans le même boot. La reprise d'un délai après redémarrage
est une évolution distincte. Un échec SQLite ne bloque pas D5.

## Qualification

177 tests SBE locaux PASS, y compris accélération monotone sur délai
300 s, absence de réponse, refus, branchement déclaré, normal,
critique, perte/contradiction, confirmation TTS tardive,
limite d'épisode, mémoire et câblage Behavior Engine / dialogue
avec faux DDS. Ni batterie réelle, ni TTS physique ni ROS réel
dans l'environnement de développement. Les 9 tests AIML existants
restent inchangés.

Sur Qbo, ne compiler que qbo_social (sans symlink). Ne pas arrêter
Bringup ni les profils. Après redémarrage du SBE, checker nominal
60 s avec --expect-recharge-followup, en silence. Fonctionnalité
des profils et compteurs de mémoire désormais détaillés.
Ce PASS qualifie l'absence de rappel injustifié en état nominal,
pas la réaction réelle à un état faible.

Au prochain avertissement faible naturel, sous surveillance et avec
chargeur disponible, vérifier la demande audible et une réponse
courte. On peut dire « dans cinq minutes » puis brancher immédiatement
si nécessaire ; ne jamais attendre volontairement un seuil critique.
Le rapport doit indiquer WAITING_REQUESTED_DELAY et une clôture
EXTERNAL_SUPPLY_DECLARED quand le contrôleur le constate. Le rappel
à échéance et l'escalade critique sont validés par rejeu isolé ;
ne jamais provoquer une décharge pour les observer.

## Qualification nominale sur Qbo — 29 décembre 2026

Compilation sans symlink et redémarrage du SBE PASS. Neuf tests de
rejeu PASS sur le robot. Fenêtre réelle silencieuse de 60 s : 122
décisions et 122 comportements CHARGING, 244 états dialogue IDLE,
les trois profils vocaux/conversation fonctionnellement prêts sur
122/122 décisions, mémoire saine sans écriture nouvelle, historique
énergie actif. Aucun rappel, aucune proposition et aucun intent
générique exécutable. Qualification nominale D6.5 acquise.

## Probe groupé D6.5 réel/passif

`scripts/probe_recharge_d6_5.py` observe les topics décision, dialogue
et résultat annonce. Aucun publisher/client, ni test paramètre, ni
abonnement aux transcriptions. Il attend initialement charge déclarée
et dialogue IDLE, puis accompagne une utilisation normale sur batterie
sous surveillance (maximum 900 s par défaut, pas un objectif de
décharge). Il s'interrompt si les données deviennent douteuses,
le mode critique/thermique, la mémoire défaillante ou le graphe
incompatible. Au premier état faible naturel, il vérifie la demande
et la confirmation du service TTS. L'opérateur peut répondre « dans
cinq minutes » si l'état le permet, puis rebrancher immédiatement
si nécessaire, au plus tard après l'accusé de réception. Ne pas
attendre l'échéance réelle. Le probe contrôle la baisse du compte à
rebours si observable, l'absence de répétition et la clôture sur
alimentation extérieure déclarée ; il lit uniquement les métadonnées
des deux enregistrements SQLite corrélés. L'audibilité reste à
confirmer par l'opérateur. INCOMPLETE (exit 2) si la preuve requise
n'est pas observée : ce n'est pas un verdict sur la batterie, et on
ne prolonge pas l'essai pour obtenir PASS. 178 tests SBE locaux PASS
après ajout du contrôle mémoire sur faux DDS. Le probe lui-même
reste à exécuter sur Qbo. Pas de test réel du rappel à échéance ou
de la criticité provoquée.

## D6.5 — variante avertissement logiciel provoqué

L'opérateur autorise le relèvement dynamique de warn_battery_level
pour éviter d'attendre un état faible naturel. Voir
qbo_arduqbo/docs/audit_battery_warning_runtime.md. Le probe
--raise-warning garde toutes les observations physiques réelles,
n'envoie qu'un changement du seuil WARN borné et sa restauration.
Le seuil ERROR est figé et l'override n'est actif que sur batterie.
Avertissement logiciel provoqué, à distinguer du précédent mode
naturel ; conserver la trace locale avec episode_id / exchange_id.
Aucune modification de la décision SBE ni de l'AIML. 181 tests
SBE locaux PASS (dont trois contrôles des garde-fous du probe),
22 vérifications C++ isolées PASS. Build ROS réel/restauration
du paramètre et qualification sur Qbo en attente.

### Correction de provenance AIML V2

Sur Qbo, le probe s'est arrêté sur la condition initiale (INCOMPLETE)
avant tout relèvement de seuil. Le diagnostic AIML indiquait
`Source changed: qbo_arduqbo/src/controllers/battery_controller.cpp`.
La modification C++ avait déplacé les cinq messages de diagnostic,
sans modifier leur texte, leur sévérité ni leur identité. Le manifeste
AIML diagnostics/intents.json est réqualifié sur cette révision :
empreinte normalisée selon la fonction de provenance existante et
cinq témoins de ligne actualisés. Aucune QA, réponse, protection ni
empreinte du modèle ou de la banque sémantique n'est modifiée.

Test de provenance complet PASS (tous témoins et banque de 688
entrées, empreinte inchangée) et 9 tests dialogue_turn PASS hors ROS.
Pour éviter une régression, exécuter
`python3 qbo_driver/test/test_aiml_source_provenance.py` depuis la
racine Git avant chaque livraison touchant un fichier source épinglé
par AIML. Après installation de qbo_driver, vérifier la disponibilité
réelle avec dialogue_contract_check avant de relancer le probe.
La qualification de la recharge reste à faire sur Qbo.


### D6.5 — délai vocal et échéance cohérente

Le test réel a confirmé la demande de recharge, la déclaration de
faible batterie provoquée et la restauration WARN ; le contrat AIML
textuel 20/20 a réussi. Le premier délai demandé a été mal transcrit
par Whisper ; le délai d'une minute a ensuite été correctement
transcrit et interprété. L'accusé vocal annonçait le délai interprété,
alors que la politique imposait un minimum de 120 s. Le probe
attendait toujours 300 s. Les deux essais n'ont donc pas qualifié
la chaîne de suivi complète.

La politique partagée confirme désormais le délai en minutes/secondes
et indique explicitement le minimum de 60 s lorsque la demande est
plus courte. Le ledger persistant RECHARGE respecte cette borne ; tous
les autres types conservent 120 s, et le comportement automatique
sans délai chiffré, après refus ou échec, reste inchangé. L'état
et la mémoire distinguent requested_delay_s, scheduled_delay_s et
remaining_s (ancien historique lisible). Aucun changement du seuil
critique, des protections matérielles, des profils ou des QA.

Le probe accepte --expect-delay-s 60 ou 300 (ou 60..900 s), compare
séparément la durée interprétée et la durée planifiée, puis vérifie la
corrélation SQLite et l'annulation après alimentation externe déclarée.
Une suppression d'annonce interrompt le test sans attendre son
expiration. Garder le chargeur à portée, remettre en charge dès
l'accusé entendu, attendre au moins 120 s sur chargeur avant un
nouveau test. Ne jamais attendre l'échéance réelle pour qualifier.
Le contrat textuel D6.1 comprend également les deux durées et leurs
variantes. 184 tests SBE locaux PASS, y compris simulations des deux
délais et du plancher de rappel. Requalification réelle en attente.

La reconnaissance d'une quantité vocale ne doit jamais être corrigée
en supposant le délai voulu. Préférer une phrase complète et vérifier
les transcriptions privées via dialogue_history_report ; l'amélioration
Whisper et une possibilité de rectification en dialogue restent à
qualifier séparément.

## Qualification D6.5 réelle — 29 décembre 2026, correctif 9e93251

Deux essais complets sur Qbo immobile, avec avertissement logiciel
provoqué par relèvement temporaire du seuil WARN, puis restauration.
Mesures, diagnostics, parole, service AIML, échéance et écritures
SQLite réels. Pas de décharge volontaire jusqu'au seuil naturel.

| Vérification | 60 s (17:39–17:41 UTC) | 300 s (17:41–17:42 UTC) |
|---|---|---|
| Tension au moment de l'override | 13,27 V | 13,26 V |
| Seuil WARN temporaire | 13,50 V | 13,50 V |
| Seuil WARN de démarrage / critique | 12,20 / 11,50 V | 12,20 / 11,50 V |
| Demande / réponse TTS et DEFER corrélé | PASS | PASS |
| Délai demandé / planifié | 60 / 60 s | 300 / 300 s |
| Compte à rebours en baisse | PASS | PASS |
| Retour de la déclaration extérieure et clôture | PASS | PASS |
| Pas de nouvelle demande avant clôture | PASS | PASS |
| Mémoire corrélée (7 événements suivi, 11 échange) | PASS | PASS |
| Restauration du WARN constatée | PASS | PASS |
| Résultat global | PASS | PASS |

Dans les deux cas, dès la déclaration extérieure cohérente, l'épisode
est suspendu puis clôturé après confirmation du mode CHARGING (environ
5 s). Aucun rappel imprévu ni action électrique. La confirmation TTS
est une réponse de service, non une mesure acoustique. Les traces
complètes et leurs identifiants restent sur le robot/chez l'opérateur.

La chaîne réelle D6.5 est donc qualifiée pour WARNING logiciel provoqué,
réponse contextuelle et rebranchement déclaré. Batterie faible naturelle,
rappel à échéance et criticité restent qualifiés par simulation, pas
par décharge prolongée. Le courant de charge et l'autonomie demeurent
inconnus. La qualité ASR n'est pas garantie par deux échanges réussis.
