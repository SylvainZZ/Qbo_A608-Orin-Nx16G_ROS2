# Audit AIML — Phase 2 : fiabilité des réponses

Date : 21 décembre 2026. Branche feat/aiml-reliability.
Validation Jetson finale en attente ; phase 1 validée.

## Contrat et périmètre

AIML répond uniquement par du texte ; le SBE conserve la responsabilité
des actions et de la collecte d'état. Aucun changement de SBE, venv,
modèles, corpus QA, index, format d'embedding ou interfaces ROS.
LLM reste désactivé dans la configuration. Les seuils de démarrage
listen 0,70 / dialog 0,75 / diagnostic 0,88 sont conservés, avec marge
de 0,025. Paramètres de seuil en lecture seule après démarrage.
Ces valeurs ne constituent pas une calibration hors corpus.

## Sélection

- Recherche exhaustive dans le petit index existant par une seule
  opération FAISS ; regroupement des variantes par entrée QA distincte.
- Conversation, get et explain seulement. Les catégories set/test/command
  peuvent bloquer une réponse mais ne peuvent pas confirmer une action.
  Une question correspondant exactement à un diagnostic n'est pas
  traitée comme un diagnostic en conversation.
- Formulations normalisées exactes prioritaires (pas de seuil pour
  ces formulations présentes dans le corpus) ; doublons conversationnels
  de même domaine/composant départagés par score, conflits rejetés.
  Quelques paraphrases explicites de présentation sont normalisées.
- Autres formulations : seuil du type, recouvrement lexical substantiel
  et marge entre entrées distinctes ; synonymes limités au vocabulaire
  batterie. Garde-fou lexical de négation. Une reformulation valide mais
  éloignée du corpus peut être refusée. La similarité n'est pas une
  probabilité de confiance.
- Une réponse à paramètres exige des valeurs scalaires disponibles et
  valides ; champs numériques connus vérifiés, pas d'accolades résiduelles.
  Les données sont fournies par le demandeur (AIML ne mesure pas leur
  fraîcheur) ; un état opérationnel du nez ne peut pas être affirmé sans
  données, même si le corpus historique contient une telle formulation.
- Diagnostic : identité matériel + domaine, axe Pan/Tilt séparé,
  libellé normalisé connu et sévérité égale à celle du corpus, puis seuil.
  Un nouveau message ou une sévérité non documentée ne génère pas
  d'alarme substituée ; prévoir une mise à jour des QA dans une phase
  ultérieure. Aucun routage approximatif vers un autre contrôleur.

## Contrat GenerateText

Conversation : success=True pour une réponse ou une abstention explicite
(y compris données manquantes/confirmation non autorisée).
Diagnostic inconnu : success=False, texte vide.
Index indisponible, requête invalide : success=False, texte vide.
Les logs indiquent motif et score de la décision. Le diagnostic READY
de phase 1 désigne la disponibilité des index, pas la pertinence de
chaque réponse.

## Validation

Tests unitaires sur le corpus réel avec scores synthétiques, contrat
service avec doubles typés, stockage phase 1 ; 36 tests découverts,
34 réussis localement, 2 ignorés (ROS Humble/FAISS réel non installés).
Compilation Python réussie. Validation modèle réel sur Qbo requise.
Après compilation habituelle, activer le venv AIML existant et lancer :

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
  python -m qbo_driver.qbo_aiml.test_engine --policy
```

Le mode --policy exécute A–H, un ordre de nez et un diagnostic inconnu,
en utilisant le modèle et la génération réellement chargés (lecture
seule). Le code de sortie est non nul en cas d'échec. --batch et
--calibrate restent des tests de recherche brute sur le corpus, pas
une mesure de qualité en conditions ouvertes. Tester aussi le service
ROS et confirmer READY avec la même génération.

A : identité de Qbo ; B : présentation de Qbo ; C : abstention Japon ;
D : tension indisponible sans paramètres ; E : 12.63 V avec params ;
F/G/H : messages batterie/Pan/Tilt appropriés ; I : aucune confirmation
d'action nez ; J : aucun diagnostic inventé. Pas de vectorisation
nécessaire. Reporter les éventuels faux refus et scores, sans abaisser
globalement les seuils.

Phase 3 ultérieure : pertinence hors corpus/multilingue, latence,
concurrence et évaluation du LLM. Pas de modification SBE/venv.

## Validation intermédiaire sur Qbo — 21 décembre 2026

Le moteur réel a validé 10/10 scénarios A–J sur 209 entrées QA ;
chargement du modèle 3,2 s. La génération persistante
`3743a7a246534050a1d29ca3c0fb1231` est restée READY après redémarrage.
Le cas hors sujet (capitale du Japon, score 0,923) est correctement
refusé malgré un score aussi élevé que le diagnostic PAN.
Huit essais complémentaires via GenerateText ont été réalisés :
six réponses/abstentions satisfaisantes, deux à corriger (prénom,
consultation de l'état du nez).

## Correctif final ciblé (validation Jetson à réaliser)

- Formulations complètes de demande de nom/prénom normalisées vers
  « C'est quoi ton nom ? », variante déjà indexée. Pas de synonymie
  globale : demande concernant une autre personne, négation ou
  instruction explicite ne sont pas réécrites par ces alias.
- Formulations explicites de consultation de l'état du nez normalisées
  vers l'entrée explain historique « le nez est operationnel ».
  La politique interdit toujours cette affirmation sans télémétrie.
  La réponse explicite indique que l'information nécessaire manque ;
  aucun test ni autre action n'est déclenché. Il n'existe pas encore de
  contrat de télémétrie de confiance pour ce cas, même si des paramètres
  arbitraires sont fournis. Les ordres explicites de test restent bloqués.
- Génération des textes d'abstention et des paramètres manquants
  mutualisée entre GenerateText et test_engine. Le test vérifie le texte
  et, lorsque pertinent, le motif métier, pas seulement une absence de
  candidat. Les rejets hors corpus n'imposent pas de score précis.

Huit scénarios ajoutés au mode --policy (18 au total) :

| Cas | Question | Résultat attendu |
|---|---|---|
| K | Présente-toi s'il te plaît | Identité Qbo |
| L | Quel est ton prénom ? | Identité Qbo |
| M | Quel est ton rôle dans la maison ? | Abstention, connaissance insuffisante |
| N | Combien de volts possède ta batterie ? | Tension indisponible |
| O | Est-ce que ton nez fonctionne correctement ? | État non vérifiable, pas de test |
| P | Quelle est la météo demain ? | Abstention |
| Q | Combien font deux plus deux ? | Abstention |
| R | Ne mets pas ton nez en jaune | Abstention, aucune action |

Les alias sont intentionnellement limités ; l'ajout de connaissances
sur le rôle du robot ou l'élargissement de la compréhension sémantique
reste hors périmètre. Aucun changement de corpus, de format d'index,
de seuil, de venv ou de SBE ; aucune vectorisation requise.
42 tests découverts localement (40 réussis, deux ignorés faute de
FAISS réel / ROS Humble), dont validation des 18 cas avec scores
synthétiques et échec vérifié du test lorsqu'un mauvais texte
d'abstention est produit. Compilation Python OK.
Validation Jetson finale attendue : 42 tests et 18 scénarios réels.

## Validation finale sur Qbo — 21 décembre 2026

Sylvain confirme 42/42 tests unitaires (y compris les tests réels ROS et FAISS annoncés),
18/18 scénarios du moteur réel A–R et les vérifications manuelles batterie.
Modèle intfloat/e5-small-v2, 209 entrées, chargement 3,2 s.
Prénom : 0,998, identité correcte ; état du nez : 0,996, abstention spécifique ;
batterie fournie : 12.63 V, sans valeur : abstention ; négation : score 0,978,
aucune confirmation ; batterie/PAN/TILT : 0,943/0,923/0,924, réponses correctes.
Question hors corpus Japon : 0,923, météo : 0,949, calcul : 0,941, refus corrects.
Phase 2 validée pour le périmètre des tests et autorisée au merge sur main.
La phase 3A mesurera les embeddings sans altérer la génération persistante,
le corpus, les seuils, le SBE ni le venv AIML.
