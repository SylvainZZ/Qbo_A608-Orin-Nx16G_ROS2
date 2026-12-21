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
