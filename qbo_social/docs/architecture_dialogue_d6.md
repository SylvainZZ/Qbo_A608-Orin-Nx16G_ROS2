# SBE — D6 : interaction contextuelle et mémoire locale

Date : 2026-12-29. Proposition d'architecture après qualification D5. Ce document ne constitue pas une activation ni une qualification D6.

## Acquis et invariants

MINIMAL puis VOICE_OUTPUT démarrent de manière autonome, un seul essai par profil autorisé au boot. Le test passif réel D5 et le test sonore explicitement autorisé sont PASS ; l'opérateur confirme avoir entendu Qbo. Les décisions énergétiques restent indépendantes de la disponibilité de la voix, d'AIML et du réseau. Les alertes énergétiques D5 conservent une formulation de secours déterministe. Aucun essai de décharge profonde ni changement de seuil matériel. Navigation, mouvements, recharge automatique et commandes HA restent hors périmètre.

## État du code et écarts

- `qbo_msgs/msg/ListenResult.msg` transporte sentence et confidence, sans identité de locuteur, horodatage de capture ou identifiant d'énoncé. Un horodatage de réception n'est pas un horodatage de capture. Le ListenAdapter existant est inactif en observation énergétique.
- Whisper publie sur /listen ; son inhibition lors du TTS et sa garde temporelle sont déjà en place. Vérifier la concurrence et les transcriptions tardives. Les traces de transcription ambiante doivent être désactivables avant l'ouverture de l'écoute autonome.
- `/aiml/generate_text` (GenerateText.srv) accepte type, text et context_json ; réponse success/response_text. Ce contrat ne suffit pas à interroger de façon typée une réponse contextuelle. RuntimeV2 dispose déjà de StructuredReply, StructuredAdapter, mécanismes sémantiques et abstention ; préserver le corpus historique qualifié, ses empreintes, et l'interface existante.
- Le chemin historique QueryAIMLAction peut appeler directement le TTS après AIML. Ne pas le réactiver comme voie parallèle de la nouvelle interaction.
- La mémoire énergétique SQLite est spécialisée, comporte son propre schéma, un identifiant d'application et un écrivain. Ne pas la transformer en journal de texte non borné.

## Responsabilités et flux

1. EventAdapter : normaliser les transcriptions qualifiées, réception monotone/UTC, qualité, source et disponibilité. Rejeter doublons identifiables, retours TTS et énoncés hors fenêtre ; ne pas assimiler une voix à une identité ou une autorisation.
2. World Model : faits énergétiques qualifiés, fraîcheur, profils observés ; éventuellement état récapitulatif de l'échange, sans exposer de verbatim dans les topics généraux.
3. System Mode Manager : seul propriétaire des décisions énergétiques ; aucun jugement fondé sur la promesse orale d'un humain.
4. Behavior Engine : propriétaire de la session, des transitions, priorités et délais ; une question en attente à la fois, contexte éphémère, rapprochement réponse/question et arbitrage avec une alerte urgente. Une petite machine d'état interne n'est pas un second moteur comportemental.
5. AIML V2 : interprétation linguistique contextualisée, formulation, abstention et demande de clarification. Aucune exécution, écriture HA ni décision énergétique. Prévoir un adaptateur typé spécifique DialogueTurn (nom proposé) en parallèle de GenerateText, à partir de la logique structurée existante. Transmettre exchange_id, turn_id, question_kind, texte reconnu ; rendre catégorie fermée de réponse, intention, raison, réponse textuelle, identifiants de corrélation. Les champs de contexte ne sont pas des faits matériels autorisés. Les questions énergétiques renvoient une demande de faits au SBE ; aucune estimation d'autonomie/SOC non mesurée.
6. Action Executor : requêtes AIML asynchrones et TTS via une arbitration commune avec D5 ; confirmer l'issue de l'appel, renvoyer les événements au Behavior Engine. Une phrase déjà soumise à Pico TTS ne peut pas être supposée annulable. L'ouverture de la fenêtre d'écoute ne se fait qu'après la fin TTS confirmée et la garde anti-écho. Pas de voie générale d'exécution d'intentions.
7. Bringup Manager : exécuter les profils autorisés. Étendre l'admission de démarrage, une fois par profil, dans l'ordre MINIMAL, VOICE_OUTPUT, VOICE_INPUT, CONVERSATION_ENGINE ; vérifier la disponibilité réellement observée des dépendances avant l'usage, distincte du lancement du processus. Respecter STOP manuel, refus et échec ; pas de boucle de relance. Garder l'interface web indépendante.

## Échange et transitions proposés

IDLE -> QUESTION_PENDING (phrase soumise) -> WAITING_REPLY (TTS terminé + garde) -> INTERPRETING -> RESPONDING -> WAITING_REPLY ou CLOSED. Échec, délai, arrêt manuel, interruption et alerte prioritaire peuvent fermer l'échange. Au redémarrage, ne pas réexécuter des actions anciennes ni rouvrir silencieusement les questions passées. Enregistrer l'interruption.

Deux origines : l'humain initie une question adressée à Qbo ; Qbo initie une demande en fonction d'un état vérifié. Choix validé par l’opérateur : adresse « Qbo » pour ouvrir un nouvel échange humain, puis fenêtre courte. Durant une question Qbo déjà ouverte, la réponse humaine peut être brève et sans mot d'adresse. Les délais seront configurables et qualifiés sur le robot, en tenant compte de la latence ASR/AIML. Une réponse après expiration ne peut pas être rattachée arbitrairement à l'ancienne question.

Exemple RECHARGE_REQUEST :
- « Oui, je m'en occupe » -> ACCEPT ; ne confirme pas une charge.
- « Dans cinq minutes » -> DEFER, délai demandé et borné si interprétable ; ne représente pas une autonomie restante ni un délai de sécurité.
- « Pas maintenant » -> REFUSE ; ne neutralise pas une alerte critique.
- « C'est fait » -> CLAIM_DONE ; attendre une observation cohérente du contrôleur.
- « Pourquoi ? » -> ASK_REASON ; expliquer les faits qualifiés et rouvrir éventuellement une courte fenêtre.
- Autre, ambigu ou confiance insuffisante -> ABSTAIN/CLARIFY ; ne pas convertir en acceptation.

La classe contextuelle est déterminée dans AIML V2 par un petit adaptateur/corpus dédié de réponses, sans modifier à l'aveugle le bank sémantique historique épinglé. Tester formulations positives, négations, ambiguïtés et changements de sujet. Le SBE reste maître des conséquences de la classification. Un état critique prime sur les délais, refus ou promesses ; l'absence de réponse n'est jamais une confirmation. La fermeture pour charge est fondée sur une déclaration fraîche et cohérente de QBoard3, non sur la parole ni sur une mesure du courant (absente).

## Mémoire persistante des interactions

Une mémoire logique Qbo, deux magasins SQLite locaux : conserver intact le fichier énergétique et créer un magasin dialogue distinct (chemin proposé ~/.local/share/qbo/memory/dialogue.sqlite3). Lier par energy_session_id et horodatage/identifiant de décision ; aucune dépendance bloquante entre les écrivains. Retenir la distinction entre faits, interprétations, propositions et résultats, sans reconstituer des faits depuis un texte.

Schéma minimal à valider :
- exchanges : exchange_id, origin, opened_utc_ns, closed_utc_ns, question_kind, energy_session_id, decision_stamp_ns, disposition, closure_reason.
- turns/events : event_id, exchange_id, turn_id, reply_to, utc_ns, elapsed_ms (monotone dans la session), actor, stage, text nullable, confidence nullable, intent_id/reply_class nullable, reason nullable, result nullable.
- Les stades distinguent question proposée, TTS_REQUESTED, TTS_CONFIRMED (audibilité non déduite), transcription acceptée, classification AIML, réponse, état énergétique observé, expiration. Une confirmation de l'opérateur peut compléter un essai réel.

Pas d'audio brut ni de verbatim d'ambiance dans cette mémoire. Ne pas enregistrer un texte simplement parce que Whisper l'a transcrit. Vérifier également les logs des nodes ; une transcription technique en mémoire vive n'est pas un échange accepté. Aucun fichier privé dans Git, export local explicite, rétention des textes de 90 jours (choix validé par l’opérateur, mesure énergétique inchangée à 90 j). Le stockage d'un échange ne constitue ni une identification biométrique ni une autorisation d'agir. L'état de la conversation est volatil ; les anciennes lignes ne sont pas automatiquement rejouées ni apprises comme des règles. Défaillance du stockage signalée, surveillance énergétique et alertes de secours maintenues.

## Qualification par étapes courtes

- D6A : reprendre les launch/profile existants, démarrage unique input/conversation après output, protections de confidentialité, disponibilité et diagnostics réels ; enregistrer la consommation Jetson partielle par combinaison de profils avec la mémoire déjà en service. Aucun ordre domotique, mouvement ou demande générique activé.
- D6B : contrat ROS typé AIML, classification des réponses (dont ambiguïtés et négations), cycle d'échange SBE, mémoire SQLite indépendante avec réouverture, expiration, interruption, pannes de service/stockage. Ne pas réintroduire d'appel AIML-to-TTS parallèle. Tests isolés sans changer l'énergie réelle.
- D6C : essai réel groupé, dialogue test explicitement autorisé (question neutre, sans simuler une batterie basse sur le graphe réel), question humaine, plusieurs formulations, vérification des résultats/horodatages et absence d'écho ; test de STOP manuel et d'indisponibilité AIML avec alerte de secours. Vérifier PASS/FAIL, première cause et traces expurgées. Qualification audibilité par l'opérateur.
- D6D : observation naturelle des demandes énergétiques sur Qbo, sans provoquer une situation critique et sans inventer d'autonomie. Le courant bidirectionnel futur permettra de corréler événements et mesures réelles.

Déclenchement et rétention des échanges validés : adresse « Qbo » et 90 jours. Les protections de confidentialité et la readiness restent à qualifier avant le déploiement D6. Les commandes terminal seront documentées à mesure qu'elles deviennent opérationnelles ; aucune commande fictive n'est présentée comme disponible.
