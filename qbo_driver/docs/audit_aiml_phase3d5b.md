# AIML — Phase 3D.5B : routeur unifié expérimental

Base : PR #23 (3D.5A) — `35f611c5eae226ed05e3a9526f5707cd5829540b`.
Branche : `feat/aiml-unified-routing`.

## Objectif

Assembler les quatre familles de knowledge_v2 dans une seule interface
candidate, sans remplacer le node AIML existant. Les modules spécialisés
restent responsables de leur validation ; aucun fallback d'une famille
vers une autre à cause de données manquantes ni de priorité implicite
entre deux familles concurrentes. Aucune connexion ROS, TTS, Listen,
Home Assistant ou SBE. Aucun accès aux index FAISS ni chargement de modèle.

Le routeur vérifie les registres et migrations conversation/lectures,
la migration action et les empreintes des sources actions/diagnostics
au chargement. Une ambiguïté connue entre alias actifs est une erreur
de configuration ; une collision lors du routage est un refus.
Le registre et les fichiers historiques ne sont pas modifiés.

## Contrat de l'interface candidate

`UnifiedRouter(knowledge_dir, data_dir, source_root).route(request,
snapshot=..., now_s=...)`.

Deux enveloppes strictes, mutuellement exclusives :
- `{"kind":"utterance","text":"Qui es-tu ?"}` : conversation, lecture
  technique ou proposition d'action. Le texte ne peut pas déclencher
  une interprétation de diagnostic structuré.
- `{"kind":"diagnostics","batch":[...]}` : lot 3D.5A fourni par
  l'adaptateur de confiance, sans texte utilisateur. La synthèse garde
  son résultat complet, ses indices, compteurs et incertitudes.

Les champs additionnels sont rejetés (y compris une prétendue
autorisation ou un snapshot dans la requête). Le snapshot et l'horloge
monotone sont des arguments séparés du futur adaptateur, non une
déclaration contenue dans le texte. La validation de forme ne prouve
pas l'origine/authenticité ni la fraîcheur des diagnostics ; ces
responsabilités restent chez l'appelant. Ce module n'est pas une API
publique pour des requêtes libres.

Sortie commune :
- `family` (conversation, technical, diagnostic, action ou null) ;
- `intent_id` canonique ou null (un lot n'a pas d'ID unique) ;
- `reason` : raison exacte du moteur ou unrecognized, invalid_request,
  ambiguous_family, unregistered_field ;
- `response` : formulation ou null ; aucun engagement de parole ;
- `details` : résultat spécialisé (null pour un dialogue ou un refus
  sans contexte, décision typée pour une lecture, proposition action,
  synthèse complète pour un lot diagnostique) ;
- `authorized=false`, `executed=false` : jamais d'autorisation ou
  d'exécution dans cette phase.

Un résultat avec une phrase n'est pas nécessairement matched
(ex. diagnostic partial, donnée périmée). Aucun booléen success ambigu.

## Politique de sélection

| Famille | Règle | Limite |
|---|---|---|
| Conversation | Alias entier du référentiel migré, première réponse validée | Pas de génération, ni rotation des variantes pour cet audit |
| Lecture technique | Alias exact reconnu par le moteur de lecture | Source, clé, unité, valeur, validité, horloge et âge validés comme en 3D.2/4B |
| Diagnostics | Enveloppe explicite et synthèse 3D.5A inchangée | Jamais de diagnostic déduit d'une phrase |
| Action | Reconnaissance entière par le registre 3D.4E | QBoard2 à auditer : aucune exécution ni confirmation |

Le contrôle de forme conservateur utilise la canonicalisation d'action
déjà auditée pour une phrase simple de 180 caractères maximum. Les
lectures gardent en plus leur normalisation stricte d'origine. Les
phrases composées, négations, citations, contrôles invisibles et
ponctuations internes non admises ne sont pas réinterprétés. Cette
politique n'est pas un analyseur général de la négation française et
ne doit pas être utilisée comme autorisation de commande.

Les 320 formulations conversationnelles migrées sont complétées par
les 10 alias d'identité explicites de la phase 2 (nom et présentation).
Les huit formulations de statut nez de la phase 2 et la question de
couleur du nez sont classées comme lecture non supportée, sans donnée
ni invocation du test LED. Elles restent bloquées tant que la QBoard2
ne fournit pas un contrat de retour fiable. Les quatre variantes
historiquement mises en quarantaine côté actions restent non exécutables
et ne produisent qu'une indisponibilité de lecture.

Exemples (snapshots simulés, aucune mesure physique) :
- « Qui es-tu ? » → conversation.identity, réponse du référentiel.
- « Combien de volts possède ta batterie ? » → battery.voltage ;
  avec source et mesure fraîche 12,63 V, réponse chiffrée ; sinon
  raison missing_data/stale_data/etc., valeur null.
- « Mets ton nez en jaune » → action.nose.set_color, color=yellow,
  blocked_pending_qboard2_audit, aucune réponse de succès.
- « Est-ce que ton nez fonctionne correctement ? » → technical,
  unregistered_field, information indisponible.
- « Ne mets pas ton nez en jaune » → unrecognized.
- « Pourquoi ton moteur est-il en défaut ? » → unrecognized ;
  la résolution d'une question vers un diagnostic actuel n'est pas
  encore définie. Un lot structuré reçu séparément est interprété.

## Validation

Benchmark local : 1 574/1 574 vérifications de contrats (des formulations
peuvent apparaître dans plusieurs groupes). 95 intentions conversation,
330 alias (dont 10 hérités), 28 champs techniques/80 occurrences
d'alias (79 clés normalisées), 105 formulations d'action canoniques.
Couverture de tous les alias conversation et lecture ; 112 essais
positifs d'action (105 canoniques), 595 variantes d'autres familles
vérifiées comme non-actions, 92 formulations historiques de diagnostic
rejetées en parole libre, 105 lots de diagnostic identiques au moteur
de synthèse direct, quarantaines, lectures invalides et contrôles
d'enveloppes. Prérequis : benchmark action 835/835 et synthèse 105/105.

20 tests unitaires nouveaux, total attendu 240 sur Qbo. Local : 240
exécutés, 238 réussis et 2 ignorés (ROS Humble/FAISS indisponibles).
Validation Qbo confirmée par Sylvain : 240/240 tests et 1 574/1 574
vérifications (aiml_phase3d5b.json). Rapport intégralement identique
au rapport local. Les 105 synthèses sont identiques au rapport Qbo
3D.5A final ; aucune action autorisée ou exécutée. Les 36 observations
hors corpus reproduisent exactement la limite du routage déterministe.

**Limite volontaire :** cette première couche déterministe n'est pas
le routeur sémantique de production. Les 36 requêtes inédites de
knowledge_cases.py sont mesurées séparément : 20 positives, aucune
reconnue en exact, aucune des 16 négatives routée. Ce n'est pas un
score de réussite sémantique. Pas d'ajout de ces paraphrases au corpus,
pas de réglage de seuil sur ce jeu. La sélection sémantique pourra
ultérieurement proposer des IDs de conversation/lecture, sous des
contrôles validés séparément ; aucune proposition sémantique ne
pourra autoriser un mouvement, interpréter un diagnostic libre ni
inventer une mesure. L'interface et les règles de production
restent inchangées.

## Reproduction sur Qbo

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.unified_routing_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d5b.json"
```

Pas de compilation, vectorisation, téléchargement de modèles ou modification
des venv AIML/Whisper. Ne pas connecter ce candidat au SBE ni remplacer
le service /aiml/generate_text. Le SBE reste responsable du contexte,
du regroupement temporel, des priorités, des permissions, de la
confirmation des actions et de l'émission TTS.
