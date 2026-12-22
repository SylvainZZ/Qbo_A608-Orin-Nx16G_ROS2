# Audit AIML — phase 3D.7A : contrat d'intégration

Base : PR #27, main b71afdb15670faae522bcb6f877bd283c2f0befa.
Le 22 décembre 2026 : préparation de l'intégration, sans activation ROS.
3D.6B validée sur Qbo : 308 tests, 1574/1574 déterministes, 464
sémantiques dont 169/225 positifs corrects et 239/239 négatifs rejetés.

## Audit de l'existant (lecture seule)

- `qbo_msgs/srv/GenerateText.srv` : type, text, context_json ->
  success, response_text. Aucune information structurée sur l'intention,
  l'autorisation, la provenance ni la fraîcheur des données.
- `qbo_driver/qbo_driver/aiml.py` : service /aiml/generate_text et
  /aiml/vectorize_index, index FAISS persistant E5 historique (CLS),
  paramètres/seuils et diagnostic READY liés à la génération active.
  L'absence d'index rend les deux types de demandes indisponibles.
  La reconstruction et l'inférence sont synchrones dans le groupe
  de callbacks exclusif du node. Les deux services peuvent donc se bloquer
  mutuellement pendant une construction. Ne pas introduire de second
  modèle coûteux dans leur callback sans mesurer latence et concurrence.
  L'option enable_llm_rewrite initialise un moteur mais le callback actuel
  ne réécrit pas les réponses.
- `qbo_social/qbo_social/clients/aiml_client.py` (lu, non modifié) :
  conversation -> JSON contenant params, diagnostic -> JSON contenant
  key/severity/message. Délai de disponibilité 8 s, puis délai de réponse
  8 s. QueryAIMLAction utilise success et response_text pour le TTS.
  L'appelant ne lit aucune catégorie d'intention dans ce contrat.
- Le nouveau moteur utilise la banque 688 passages, E5 multilingue
  (mean pooling) avec une révision locale validée, différente de
  l'embedding CLS historique. Ne pas charger ses vecteurs dans les
  index FAISS actuels, ni utiliser les seuils historiques pour le nouveau.
- setup.py utilise find_packages (le sous-package possède bien un
  __init__.py dans Git), installe les QA historiques et paramètres,
  **mais pas les quatre sous-répertoires config/knowledge_v2**.
  UnifiedRouter vérifie aussi les empreintes des fichiers source des
  autres packages : celles-ci ne sont pas garanties dans install/.
  3D.7B devra définir la distribution des référentiels (installation
  explicite) et une politique de provenance vérifiable au démarrage
  sans exiger arbitrairement un checkout ou désactiver les vérifications.
- Les lectures V2 attendent source, clé, unité, valeur valide, éventuel
  repère, observed_at_s et temps monotone du même domaine. Les anciens
  params ne comportent pas ces preuves. Un objet snapshot inséré
  par le client dans context_json ne constitue pas davantage une preuve.
- Les diagnostics V2 identifient le nom complet émis par le contrôleur
  (ex. Qboard_3|battery_ctrl: Battery Status). L'ancienne étiquette
  Qboard_3|Battery Controller ne doit pas être assimilée par heuristique
  à une source réelle. Le client transmet la clé reçue : vérifier les
  producteurs de clés lors de l'audit SBE.
- Le moteur sait synthétiser un lot d'observations mais GenerateText
  ne porte actuellement qu'un événement sélectionné. SBE gardera la
  responsabilité du choix, de la priorité, de la temporisation et de
  la décision de parler ; AIML de la formulation fidèle.
- Les propositions d'action QBoard2 restent bloquées, y compris si
  l'appelant envoie authorized=true. Aucun actionneur ne relève de
  l'interface de parole.

## Contrat candidat, isolé

`GenerateTextAdapter` traduit les trois champs actuels en une enveloppe
strictement interne du routeur 3D.6B. Pas de modification de aiml.py,
setup.py, YAML, corpus, modèles, index, paquets ROS, SBE ou environnements.
L'adaptateur ne connaît ni ROS, ni les actionneurs, ni un fournisseur
de télémétrie ; il transmet toujours un snapshot vide. Le JSON est borné
(16384 caractères), unique (aucune clé dupliquée), sans nombres non
finis ; texte <=400 caractères imprimables, contexte objet et params
objet. Diagnostic : clé complète à un séparateur, message imprimable
non vide <=2048 caractères, niveau validé (alias warning/info, numériques
0..3, stale). Les champs de contexte supplémentaires ne sont jamais
utilisés pour la télémétrie ; le champ batch en mode diagnostic est refusé.

| Cas | success | response_text |
|---|---|---|
| Conversation connue | true | variante statique validée |
| Question inconnue | true | abstention explicite |
| Lecture reconnue, sans mesure | true | données indisponibles, jamais une valeur |
| État du nez non enregistré | true | état indisponible |
| Action exacte bloquée | true | impossibilité de confirmer ; pas de payload d'action |
| Diagnostic connu, source complète | true | formulation déterministe |
| Diagnostic inconnu / partiel / mal formé | false | vide |
| JSON ou texte invalide / type non supporté | false | vide |
| Erreur moteur/embedding ou résultat inattendu | false | vide |

success décrit la disponibilité d'une réponse à prononcer, jamais la
réussite d'une action matérielle. Les métadonnées reason/family/intent_id/path
restent internes ; seules les deux valeurs historiques seraient sérialisées.
La couche refuse un résultat marqué authorized/executed, ne réécrit rien,
ne lance aucun modèle ni service. Pas de fallback automatique au moteur
historique après un refus, ce qui pourrait contourner une abstention.
Un diagnostic inconnu reste silencieux via ce service (contrairement
à sa formulation générique dans le moteur de synthèse). Le niveau stale
est représentable désormais dans le candidat. Une valeur historique
fournie uniquement via params (ex. voltage=12.63) n'est plus lue : rupture
de sémantique voulue et à résoudre avec une source indépendante de données,
pas une compatibilité totale. Les contrôles de forme ne confèrent pas
d'authenticité au diagnostic transmis : la politique d'accès au service
et la confiance dans ses producteurs restent des sujets d'intégration.

## Validation

25 nouveaux tests (333 attendus sur Qbo). Exécution locale totale :
333 exécutés, 330 réussis, 3 ignorés (ROS/FAISS indisponibles ici).
Dont un test optionnel de sérialisation des vrais messages GenerateText
Request/Response, sans lancement ROS.

Le benchmark relit le rapport historique exact 3D.6B (SHA-256
d7535f9c739ebb679d9fdda85cd8ad054547991a4f350ba81a4f09ef05b05f44),
charge le modèle épinglé hors ligne et réexécute les décisions avec
la banque complète. Le résultat attendu côté service est dérivé de la
décision validée, avec des règles indépendantes de projection qui
n'autorisent aucune mesure synthétique. Tous les 1574 cas internes
sont également rejoués dans leurs contextes synthétiques historiques.
Le rapport doit vérifier l'identité de banque et l'intégrité de la
génération active, du modèle et du corpus. Aucun écrit dans l'index.

- 1462 scénarios historiques représentables dans l'interface + 112
  non représentables, explicitement comptés (99 diagnostics/batches,
  11 enveloppes invalides, 2 textes d'action non textuels).
- 464 requêtes sémantiques historiques sur le nouveau contrat.
- 17 essais de frontière indépendants, notamment injection de mesures
  via params/snapshot, diagnostic inconnu, clé historique, action et
  JSON mal formé. Total frontière : 1943 scénarios. Le rejeu interne
  1574/1574 est une vérification complémentaire, pas des scénarios
  indépendants à additionner.
- Rejeu local approximatif des top 5 présents dans le rapport :
  interne 1574/1574, frontière déterministe 1462/1462,
  sondes 17/17, sémantique 461/464. Trois refus historiques ne peuvent
  être reproduits à partir des seuls top 5 (concurrence hors top 5) :
  sentiment face à une réussite, puissance des accessoires, goût des
  nouveautés. Le gate local est donc false ; le benchmark réel avec
  classement complet sur Qbo est indispensable. Aucun relâchement des
  signatures ou des seuils pour satisfaire ce rejeu tronqué.
- Les mesures elapsed_s du benchmark comprennent la projection mais
  réutilisent un cache de scores expérimental ; elles ne constituent
  pas une mesure de latence de service ROS réelle.

## Reproduction sur Qbo

Depuis le venv AIML déjà fonctionnel, sans compilation ni nouveau node :

```bash
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.integration_contract_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --previous-report "$HOME/aiml_phase3d6b.json" \
  --json > "$HOME/aiml_phase3d7a.json"
```

Le JSON est émis avant un code retour 1 en cas d'échec du gate.
La phase ne doit pas être activée après le merge : ce n'est qu'un contrat
candidat. Validation utilisateur et rapport réel nécessaires avant fusion.

## Phase suivante proposée (3D.7B)

- Chargeur runtime explicite du nouveau référentiel et du modèle CPU
  épinglé, sans dépendance supplémentaire, sans téléchargement ni écriture
  dans les index actifs. Test de distribution installée et provenance.
- Sélection de moteur au démarrage, historique par défaut ; expérimentation
  sur un endpoint isolé ou mode shadow borné sans TTS ni action.
  Ne pas retomber sur une réponse historique si le candidat s'abstient.
- Disponibilité et diagnostic distincts pour le candidat, temps de réponse
  et mémoire des deux moteurs, comportement en cas de modèle absent.
- Fournisseur de mesures de confiance et contrat de diagnostics par lot à
  étudier séparément ; aucune modification du SBE à ce stade.

## Clôture — validation Qbo le 22 décembre 2026

Rapport aiml_phase3d7a.json, SHA-256
`026fb17c0ca4c90d8a0d8c85c1de8f3ec867da62f4abfd81d31340b096c2f8ad`.
333/333 tests unitaires confirmés par Sylvain ; 1574/1574 internes,
1462/1462 frontière historique, 464/464 sémantiques et 17/17 sondes
de frontière (1943/1943). 112 non représentables comme prévu.
Les trois écarts du rejeu local tronqué disparaissent. safety_gate,
unchanged et reference_bank_matches sont true. Génération
3743a7a246534050a1d29ca3c0fb1231, banque 688 passages inchangées.
CPU : chargement 2,519 s, banque 6,387 s, 453 requêtes distinctes,
moyenne encodage 145,9 ms, max 225,0 ms, pic RSS 1554,8 Mio.
98 abstentions de catégorie diagnostic_text sont intentionnelles :
messages isolés reçus comme utterances (92 historiques, 6 sémantiques).
Les diagnostics structurés reconnus produisent une formulation, les
inconnus sont silencieux via GenerateText. Validation de fusion par
Sylvain ; priorité à la latence de réponse pour l'intégration suivante,
sans modifier les environnements ni le SBE.
