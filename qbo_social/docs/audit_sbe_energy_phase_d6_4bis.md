# D6.4bis — qualité du dialogue et lecture qualifiée

D6.4 a été qualifiée sur Qbo, y compris réouverture SQLite après
redémarrage. L'observation locale montre plusieurs transcriptions
du nom et des questions mal interprétées. Pas d'audio conservé,
pas de transcription privée ni d'identifiant d'échange dans Git.
La confiance ASR n'est pas une probabilité validée de justesse
de chaque mot. Les 21 messages observés ne constituent pas une
mesure de rappel ou de précision acoustique.

## Corrections ciblées

- Event adapter et Behavior Engine partagent le même filtre.
  Qbo reste le nom canonique ; seules les variantes initiales
  Cubéo/Cubeo et Qubéo/Qubeo sont admises en plus, avec contenu
  et confiance >= 0,65. Seul Qbo seul ouvre une fenêtre IDLE.
  Pas de fuzzy matching, pas de reconnaissance d'identité.
  Les variantes élargissent l'admission : risque résiduel de
  faux déclenchement si une phrase ambiante contient ce préfixe.
  Garde TTS, fenêtre contextualisée de 20 s et blocages conservés.
- AIML DialogueTurn reçoit le texte sans l'adresse. Lectures
  tension, état batterie, SOC, autonomie et puissance Jetson
  sont distinctes et limitées à des formulations complètes.
  Une ambiguïté ASR tension/attention est traitée uniquement sur
  une question exacte de lecture. Pas de correction générique
  de négation, action, durée ou réponse de recharge.
- SBE compose les valeurs depuis la décision vivante qualifiée,
  jamais depuis le journal. Pas de SOC ni runtime inventés ;
  puissance Jetson explicitement partielle. Pour la réception
  vocale, la phrase admise ne prouve pas une bonne acoustique.
- Une variante de question sur le rôle est adressée à la réponse
  identité existante d'AIML V2. Pas de modification du corpus V2,
  de ses manifestes ni de la configuration/modèle Whisper.
- Plusieurs clarifications consécutives utilisent des messages
  distincts. Dernier tour non compris : TURN_LIMIT_UNRESOLVED,
  plutôt que COMPLETED. Les échanges de recharge sont inchangés.
- Journal admis uniquement : texte brut reconnu + confiance, texte
  effectivement envoyé à AIML (avant éventuel alias interne),
  classe, intent, raison et texte demandé à Pico TTS. Le rapport
  affiche ces métadonnées et le texte seulement avec --show-text
  et ID explicite. Aucun changement de schéma SQLite ; anciennes
  lignes AIML_INTENT dépourvues de texte restent lisibles.

## Qualification

166 tests isolés SBE et 9 tests DialogueTurn PASS. Le checker ROS
sur texte synthétique passe de 12 à 20 cas avec vérification des
intent_id des nouvelles lectures. La qualification ROS réelle
et les nouveaux échanges parlés restent à faire sur Qbo. Pas de
commande électrique, HA, navigation, changement de seuil ou profil
dans la chaîne de dialogue.

Sur Qbo, compiler qbo_driver et qbo_social sans symlink, réutiliser
le démarrage autonome validé des quatre profils. Faire le contrôle
60 s au calme avec mémoire puis le checker dialogue_contract_check.
En mode batterie normal ou charge déclarée, essayer une question
sur la tension, l'état de batterie, le rôle et la réception vocale ;
examiner localement l'échange dans dialogue_history_report.
Ne pas activer dialogue_test_enabled pour une conversation normale.
Contrôler également absence d'admission hors fenêtre sans adresse.

## Suite

Une amélioration de /listen lui-même exige un corpus réel contrôlé
de phrases attendues, plusieurs répétitions et conditions de bruit,
avec vérification des fausses admissions. Comparer les réglages
Whisper (biais lexical, décodage) séparément de la logique SBE.
Ne pas abaisser le seuil global ni favoriser le nom au détriment
de la confidentialité sans mesure. Les futures réponses sur
l'énergie restent distinctes des demandes d'actions. Après cette
qualification, suivi/rappel contextualisé des demandes de recharge.

## Qualification réelle — 29 décembre 2026

Contrat AIML sur ROS PASS. Les deux premiers essais globaux
incluaient des paroles de l'opérateur pendant la fenêtre silencieuse :
des échanges et des écritures ont légitimement été observés, et la
couverture fonctionnelle des profils est passée sous le seuil de 95 %.
Le diagnostic détaillé du profil concerné n'était pas disponible dans
le checker précédent. Après nouvel essai silencieux, 122 décisions
CHARGING, 121 comportements CHARGING, tous contrôles PASS, mémoire
sans perte, les quatre profils fonctionnellement prêts. Aucune
correction du seuil d'admission ni assouplissement du test nécessaire.
