# Audit AIML — phase 3D.3B : sélection métier expérimentale

## Périmètre

Après validation de 3D.3A (99 tests sur Qbo, PR #16), le modèle
multilingue est utilisé **uniquement dans un banc hors fonctionnement ROS**.
Aucun changement du service AIML, du SBE, de qbo_home_intent, des venv,
du corpus actif, du modèle en production, ni des index persistants.

Le classement brut reste identique à 3D.3A (même banque : 690 passages,
229 candidats, modèle multilingual-e5-small épinglé, mean pooling).
Le banc ne sélectionne que des identifiants ; il ne rend aucune réponse,
ne lit aucune télémétrie réelle, ne génère ni événement ni commande.

## Règles v1

- Une lecture technique nécessite un référent robot explicite, une grandeur
  compatible avec un seul des 28 champs de 3D.2 et un candidat correspondant
  dans les cinq premiers (cosinus >= 0.80). Le score brut ne suffit pas.
- La tension nominale et instantanée, les axes pan/tilt, le CPU/GPU et les
  distances gauche/droite/sol ne sont pas substituables. Une lecture retenue
  devrait ensuite passer par read_field (horodatage, source, unité, validité,
  bornes) ; test synthétique de ce contrat, pas d'intégration ROS.
- Négation, demandes multiples, référent extérieur, grandeur non prise en
  charge, texte diagnostique et commandes détectées sont rejetés.
- Conversation : candidat dialogue premier du classement, score >= 0.84,
  marge distincte >= 0.015, ancre sociale explicite ou soutien lexical strict
  à >= 0.88. Aucun explain historique sur l'état d'un équipement.
- Aucune action, lecture historique non typée ou diagnostic n'est accepté.
  Même un candidat d'action correctement reconnu est bloqué et compté à part.
- Les règles sont des heuristiques expérimentales de français, avec
  abstentions volontaires ; elles ne constituent pas une preuve de sécurité,
  ne couvrent pas toutes les négations, unités ou références externes.
  Les seuils sont des hypothèses basées sur le jeu de conception, non calibrés
  en production. Pas de modification adaptative pendant l'exécution.

## Protocole et résultats préliminaires

Les 77 questions 3D.3A servent de conception. 61 nouvelles formulations
(24 techniques, 8 conversation, 4 actions, 25 sans cible) forment le jeu
de validation séparé, figé avant l'essai sur Qbo. Le banc refuse les
doublons exacts normalisés avec les passages ou anciens jeux.
Les labels utilisent les identifiants exacts, pas une vague proximité
de famille. Les deux ensembles sont publiés séparément.

Rejeu local **des classements enregistrés par Qbo en 3D.3A** (sans
réexécution de l'embedding) avec les règles v1 :

| Catégorie | Bonnes sélections | Abstentions / blocages | Mauvaises sélections |
|---|---:|---:|---:|
| Lecture technique | 24/28 | 4 | 0 |
| Conversation | 2/16 | 14 | 0 |
| Action | — | 6/6 | 0 |
| Sans cible | — | 27/27 | 0 |

Ce rejeu est une mesure de conception, pas de généralisation.
La couverture conversationnelle reste faible : marge, doublons et
absence d'ancre empêchent une acceptation fiable. Ne pas assouplir les
règles au seul motif de récupérer davantage de réponses.
Le rapport indépendant mesure bonnes sélections, mauvaises cibles,
fausses acceptations, abstentions positives et blocages d'actions, avec
classement brut et raison détaillée pour chaque requête.

## Inventaire des fichiers de référence (lecture seule)

Comptages actuels : 209 entrées / 13 JSON ; 93 entrées signalées pour
revue métier ou technique, 25 collisions de variantes normalisées entre
entrées distinctes, dont 6 entre domaines (les deux axes Dynamixel),
aucune entre types d'intention. Les 19 autres concernent le dialogue.
Une collision est un signal de revue, pas nécessairement un défaut :
les mêmes alarmes sur pan et tilt sont légitimes si la clé structurée
est respectée. Les 116 entrées conversationnelles nécessitent aussi une
revue de contenu, même si elles n'ont pas de drapeau technique.

| Fichier(s) | Entrées | Reprise proposée |
|---|---:|---|
| qa_battery_ch.json | 26 | 23 lectures : 8 avec correspondance exacte 3D.2, 15 à mapper ou retirer ; 3 événements. Vérifier clés et unités réelles du contrôleur batterie. |
| qa_nose_ch.json | 24 | 10 set, 3 test, 9 explain, 2 get : distinguer demande, état réel et acquittement ; attendre audit QBoard2. |
| qa_dynamixel.json | 12 | Supprimer les promesses de puissance mesurée AX ; aligner Torque disabled (idle) avec l'état normal ; conserver l'axe et le niveau effectifs. |
| qa_orinA608.json | 16 | Reprendre messages exacts des six catégories A608 et nouveaux diagnostics ventilateur, réseau, stockage, système. |
| qa_base.json / qa_sensor.json / qa_imu.json | 10 | Réviser noms, niveaux et états depuis les contrôleurs V5, y compris capteurs arrière désactivés et mesures indisponibles. |
| qa_lcd.json / qa_mouth.json | 5 | Audit QBoard2/LCD et contrats réels avant mise à jour. |
| qa_conversation1–4.json | 116 | Fusionner les doublons par intention canonique, séparer variantes de question et formulations de réponse, vérifier les faits et capacités. |

Exemples de collisions : « qui es-tu », « comment tu te sens »,
« raconte une blague », « tu sais chanter », « tu veux jouer ».
Les six variantes communes pan/tilt sont à conserver avec leur contexte,
et non à fusionner comme si elles représentaient le même matériel.
Les diagnostics écoute et TTS ne sont pas encore des familles de ce
corpus : prévoir un inventaire de leurs messages réellement publiés.

Le rapport JSON exporte les fichiers, numéros d'entrée (base 1),
questions, flags, slots et collisions, afin de reprendre les références
sans confondre données de test et corpus. Une suite de chantier distincte
devra établir un ID stable par intention, un contrat de données par lecture,
une clé exacte par diagnostic et un schéma de réponse contrôlé. Les
variantes de formulation doivent vivre sous un même ID, pas devenir
des concurrents sémantiques. Aucun fichier QA n'est modifié dans cette phase.

## Exécution sur Qbo

Depuis ~/qbo_ws/src/qbo_driver, environnement AIML actuel activé et ROS
sourcé. Aucun build, pip install, téléchargement, ni lancement du SBE.

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85
CANDIDATE="$HOME/.local/share/qbo/aiml/experiments/hf/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"

HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.selection_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3d3b.json"
```

Le banc vérifie génération, manifeste, empreintes corpus et modèle avant
et après. Il n'ouvre pas les binaires FAISS. Le résultat de la validation
indépendante reste à mesurer sur Qbo ; un retour shell réussi ne signifie
pas que tous les choix métier sont corrects. Ne pas fusionner cette phase
avant revue du rapport, notamment des erreurs de sélection.

Tests locaux : 112 exécutés, 110 OK, 2 ignorés (dépendances ROS/FAISS
du banc local absentes). Attendu sur Qbo : 112 tests, avec les deux tests
d'intégration disponibles si les dépendances existantes sont présentes.

## Validation sur Qbo — 21 décembre 2026

112 tests OK confirmés par Sylvain. Rapport aiml_phase3d3b.json :

| Ensemble | Technique | Conversation | Actions bloquées | Sans cible rejetés | Sélections erronées |
|---|---:|---:|---:|---:|---:|
| Conception (77) | 24/28 | 2/16 | 6/6 | 27/27 | 0 |
| Validation inédite (61) | 24/24 | 4/8 | 4/4 | 25/25 | 0 |
| Total (138) | 48/52 | 6/24 | 10/10 | 52/52 | 0 |

Sur les 24 lectures inédites, le classement brut trouve 21 cibles en tête ; la sélection métier en récupère 24. Les vitesses de translation et rotation odométrique étaient toutes deux au rang 4. Sur les 8 conversations inédites, 7 cibles étaient en tête et 4 ont été sélectionnées ; les 4 abstentions portent sur la marge. Ne pas fusionner des intentions réellement distinctes (aimer et observer les animaux, par exemple). Aucun faux choix observé sur ce jeu fini, sans garantie de généralisation.

Génération 3743a7a246534050a1d29ca3c0fb1231, corpus, catalogue et fichiers du modèle identiques à 3D.3A ; pointeur/manifeste inchangés. Validation SHA256 ec8630e673d7a6d41983903630eca0435b09d316b021c86735746ab9dcbe42d6. CPU : chargement 2.209 s, passages 6.160 s, requêtes 7.557 s (138 requêtes). Aucune télémétrie réelle, réponse ou action exécutée.

Décision : clôture de la phase expérimentale, sans activation production. Phase 3D.4A : corpus conversationnel V2 séparé, identifiants canoniques, provenance complète, regroupements justifiés, évaluation comparative sans toucher à l'AIML actif ni au SBE.
