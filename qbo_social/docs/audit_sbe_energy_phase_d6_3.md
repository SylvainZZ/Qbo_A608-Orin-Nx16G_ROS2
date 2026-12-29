# D6.3 — échanges vocaux bornés dans le SBE

Candidat à qualifier sur Qbo après D6.2 PASS (29 décembre 2026).
Seul qbo_social change. Le contrat DialogueTurn v1, Whisper, Pico,
Bringup et les quatre admissions de boot restent inchangés.

## Chaîne réelle

- Event Adapter : écoute de /listen uniquement dans la voie D6.3,
  non dans les événements sociaux historiques. Le message doit être
  imprimable, de longueur 1–400 et de confiance >= 0,65. Hors échange,
  seul le préfixe exact « Qbo » ouvre une demande. Pendant une fenêtre
  contextuelle, la réponse courte ne nécessite pas le nom. Le mot
  d'adresse n'est pas une authentification. /listen reste une source ROS
  volatile existante ; il n'a pas d'horodatage de capture. Le gate TTS
  de Whisper est conservé et doublé côté adapter par /tts_active
  transient local, état initial connu, garde 0,8 s et fenêtre fraîche.
  Les paroles ambiantes non admises ne sont pas publiées par le SBE.
- Behavior Engine : un échange, une opération à la fois, identifiants
  distincts exchange_id/turn_id/reply_to, fenêtre 20 s après garde,
  quatre tours humains maximum. « Qbo » seul ouvre silencieusement
  la fenêtre. Toute autre parole hors fenêtre est ignorée. Pas de
  journalisation de texte dans les nouvelles classes ; seules les
  paroles admises traversent les canaux ROS restreints en RAM.
- Action Executor : deux opérations uniquement (INTERPRET via
  /aiml/dialogue_turn, SPEAK via le client Pico déjà présent), réponses
  asynchrones corrélées, validation du contrat linguistique et des
  endpoints uniques ; aucun canal d'intentions génériques. Délais :
  AIML 12 s, TTS 30 s côté exécuteur ; délais comportementaux 15 et
  40 s. Aucune répétition automatique d'une requête.
- Les réponses énergétiques viennent de la dernière décision qualifiée,
  jamais du texte supposé par AIML. Pas de pourcentage de batterie,
  de puissance totale ou d'autonomie inventés. Les demandes d'action
  restent BLOCKED ; les lectures techniques non qualifiées restent
  refusées. TTS confirmé désigne la réponse du service bloquant,
  et non une preuve d'audibilité physique.
- Alerte D5 indépendante. Une annonce RECHARGE réelle et corrélée
  TTS_CONFIRMED ouvre RECHARGE_REQUEST seulement si la décision
  demeure cohérente (batterie faible ou alimentation extérieure déjà
  déclarée) et les profils disponibles. Un ACCEPT, DEFER,
  REFUSE ou CLAIM_DONE est classé par AIML ; le SBE répond sans
  confirmer une charge non mesurée. Le délai demandé est reconnu,
  pas une promesse de retarder les protections. ATTENTION : pas de
  relance temporisée de recharge supplémentaire dans cette phase ;
  D5 et l'escalade critique existantes restent la protection vocale.
- Une annonce D5 ferme un échange en cours ; l'exécuteur refuse les
  nouvelles opérations de dialogue pendant la priorité D5. Une
  phrase déjà confiée à Pico (240 caractères maximum) n'est pas
  interruptible par ce client ; D5 attend sa fin ou le timeout,
  puis utilise toujours la même file Pico. Critique, incohérence,
  péremption de décision ou arrêt manuel d'un profil ferment l'échange.
  Une readiness TTS transitoirement fausse pendant la parole n'est
  pas traitée comme un arrêt de profil.
- /qbo_social/dialogue_state : état, IDs, dernière classe, phase,
  expiration, résultat TTS, sans texte. Les autres canaux
  /qbo_social/dialogue_input, /qbo_social/dialogue_intent et
  /qbo_social/dialogue_result sont réservés au circuit D6.3.
  Le contrôle du graphe ROS est une vérification d'intégrité
  opérationnelle, pas une frontière de sécurité contre un processus
  local malveillant. NAVIGATION/VISION/HA/actions matérielles interdits.

## Tests locaux

148 tests isolés PASS (126 existants et 22 nouveaux : 14 machine d'état
et 8 tests de câblage avec faux transport ROS). Aucun test réel de
microphone, haut-parleur, modèle, charge ou DDS dans cet environnement.
Le runtime checker vérifie la chaîne D6.3 avec --expect-dialogue-session,
y compris le heartbeat IDLE et l'absence d'échange spontané pendant
une fenêtre de silence.

## Qualification réelle (sur chargeur, roues dégagées)

Après arrêt et recompilation de qbo_social seul, garder le Bringup,
l'interface et les quatre profils existants actifs. Ne pas réarmer
les admissions ; pas de reboot requis.

1. Exécuter le check runtime passif D6.3 pendant 60 s de silence.
2. Activer explicitement dialogue_test_enabled, lancer
   dialogue_session_check, puis désactiver le paramètre (même après FAIL).
   Le probe attend le nom « Qbo », la vraie question énergie, le
   READ_REQUEST, l'accusé TTS et l'expiration 20 s. Il appelle ensuite
   le service test_dialogue, demande de répondre sans le nom, et vérifie
   ACCEPT et l'accusé vocal. Il ne publie pas de /listen synthétique
   ni de commande de profil. Valider physiquement ce qui a été entendu.
3. Ne pas forcer une batterie faible pour tester RECHARGE_REQUEST.
   Le rejeu isolé qualifie la corrélation, les classes et la fermeture.
   Une future observation naturelle de batterie faible pourra
   qualifier la branche réelle, sous supervision.

D6.4 : mémoire locale des seuls échanges admis (90 jours, aucun audio
ni journal ambiant), liée par exchange_id à la décision énergétique
et aux résultats TTS ; politique de rappel de recharge séparée,
sans prolonger les délais critiques. Aucune écriture de paroles
dans SQLite par D6.3 ; mémoire énergétique existante inchangée.

## Résultat réel — 29 décembre 2026

PASS confirmé par Sylvain, Qbo sur chargeur et immobile. Check passif
15:16:58 UTC, 122 décisions + 122 comportements CHARGING, quatre
profils fonctionnellement prêts >=95 %, aucun échange spontané, aucun
intention générique ; historique quotidien sans perte (session
1e80eec558da4153812102edd6db239f). Sept échantillons Jetson valides
7,2–10,9 W, moyenne arithmétique 8,23 W (non totale, durée courte).

Probe vocal 15:18:15 UTC :
- USER_QUERY 97ad4938ff244e1b876ef8e2b17226ae : question énergie reconnue,
  READ_REQUEST 15:18:23.689, service Pico confirmé 15:18:34.287 ;
  fenêtre ouverte 15:18:35.213, expiration 15:18:55.464.
- HEARING_TEST 0d0f158179844ee491601ec411dfa605 : question Pico
  confirmée 15:18:59.486 ; réponse sans mot d'adresse classée ACCEPT
  15:19:03.288, acquittement TTS et COMPLETED 15:19:08.286.
- Opérateur confirme la parole réellement entendue et le dialogue.
  Les identifiants sont traces de qualification D6.3, non des
  enregistrements persistants. Aucun texte prononcé n'est ajouté ici.
