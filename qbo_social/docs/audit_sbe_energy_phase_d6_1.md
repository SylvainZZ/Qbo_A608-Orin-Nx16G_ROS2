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

## Première qualification réelle — 2026-12-29 (retour opérateur)

- Compilation des trois packages réussie après nettoyage des anciennes
  installations Python symlink de qbo_driver et qbo_social. Interface
  DialogueTurn générée ; Qbo redémarré. VOICE_INPUT et CONVERSATION_ENGINE
  lancés manuellement depuis le web.
- Lors du lancement AIML, l'opérateur a constaté une baisse de tension
  et entendu l'alerte réelle de demande de recharge. Il a branché Qbo.
  C'est une confirmation d'audibilité et d'un événement réel, distincte
  du test nominal D5 ; l'amplitude/durée de la chute, le courant batterie
  et la cause électrique exacte ne sont pas établis. Ne pas reproduire
  volontairement cette situation ni modifier les seuils matériels.
- Contrôle énergie installé 120 s à 14:12:51 UTC : PASS, 242 décisions
  et 242 comportements CHARGING, quatre profils présents, aucune
  proposition/speech inattendue, historique actif sans perte. Historique
  de la session quotidienne : 88 échantillons, 85 mesures Jetson valides,
  6.8–11.6 W, moyenne des échantillons 7.526 W ; cinq combinaisons de
  profils, donc ni moyenne isolée des quatre profils ni puissance totale
  du robot. La charge est déclarée, courant non mesuré.
- Premier dialogue_contract_check à 14:11:41 UTC interrompu avant readiness.
  Le finally affichait PASS car failures était vide, malgré zéro cas
  exécuté et KeyboardInterrupt. Résultat réel INCOMPLET, **pas qualifié**.
  L'interface web confirme quatre processus launch RUNNING ; ce n'est
  pas une preuve de disponibilité de Whisper ou d'AIML.
- Correction du probe : afficher les conditions bloquantes au changement
  et au moins toutes les 10 s ; qualifier AIML indépendamment de Whisper,
  puis vérifier les deux diagnostics et la confidentialité ; verdict PASS
  seulement si les 12 cas, les contrôles finaux et l'absence de FAIL
  sont satisfaits. Interruption -> FAIL, 0/N ou N/N cas et code 130.
  Trois tests unitaires locaux de régression PASS, dont Ctrl+C simulé.
  Prochain essai source sur robot sans recompiler ni arrêter les services.
  L'origine de l'attente de readiness reste à déterminer ; aucun seuil
  de disponibilité abaissé.

La stabilité énergétique à quatre profils est qualifiée au repos **en
mode charge déclarée**, pas le démarrage automatique des deux profils
supplémentaires sur batterie ni la conversation vocale.

## Correction du refus de démarrage AIML V2

Retour réel du probe corrigé : nœud AIML découvert, diagnostic niveau 2
frais, Mode v2, Ready False, Dialogue contract version 0 ; service absent,
0/12 cas puis interruption FAIL. L'interface web rapporte la présence
du processus launch, pas la disponibilité fonctionnelle. Plusieurs
autres nœuds étaient absents du relevé ROS CLI : cause non établie,
à vérifier indépendamment (état des services et découverte).
La revue du dépôt a trouvé un défaut D6.1 déterministe : aiml.py et
listen_whisper.py sont des sources épinglées du registre diagnostic V2.
Leurs empreintes et témoins de ligne n'avaient pas été requalifiés.
La vérification au démarrage devait donc refuser le chargement du
moteur. Le message exact du journal robot reste à confirmer.

Correction : requalifier uniquement les deux empreintes et déplacer
les cinq références statiques et dix-sept références dynamiques dont
le texte source est inchangé. Le code de référence est le commit
bbf22666650a82a6d7903ffebcd41b93aa36b78b.
Tous les autres hashes ont été vérifiés inchangés. Aucun événement,
règle, seuil, texte de réponse, autorisation, modèle ou pin sémantique
n'est changé. Les vérifications UnifiedRouter (sources et témoins)
et DialogDisambiguationRouter (688 passages, empreinte validée
9e69f15bfc9b15b6efe0c6a0645b2ca1c1bff372f8879b4f8280c4a63ff458f7)
passent localement sans charger le modèle. Test versionné
qbo_driver/test/test_aiml_source_provenance.py à exécuter avant
une prochaine modification d'une source auditée.

Recompiler qbo_driver uniquement avec les composants concernés arrêtés,
repartir sur un boot maîtrisé, requalifier les profils manuels et lancer
le probe source corrigé. Ne pas modifier le Bringup pour masquer
la distinction entre processus launch et disponibilité des fonctions.

## Qualification réelle finale D6.1

29 décembre 2026 à 14:35:38 UTC : PASS, suite synthétique réelle
sur service AIML installé, 12/12 classes/corrélations/délais corrects.
AIML V2 ready, route Whisper et confidentialité confirmées, aucune
publication d'intention exécutable générique. Ce résultat valide la
correction des références de sources, pas encore un dialogue parlé ni
la mémoire d'échange. Autorisation opérateur pour passer au boot D6.2.
