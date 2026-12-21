# Audit AIML — phase 3D.2 : lectures techniques

## Périmètre

Prototype hors ligne, indépendant de ROS, PyTorch, Transformers et FAISS.
Le contrôleur AIML, GenerateText, le corpus QA historique, les index
persistants, le modèle, le venv AIML, le SBE et qbo_home_intent restent
inchangés. Aucun accès aux actionneurs, et aucune valeur réelle demandée
au robot. L'objectif est de valider la séparation entre intention et
lecture des données avant un futur raccordement.

## Contrat expérimental

`technical_reads.py` expose deux étages :
- `resolve_intent(question)` : registre de formulations complètes
  autorisées, insensibles à la casse, aux accents, aux espaces et au
  point d'interrogation terminal. Ne supprime pas les négations ni
  les mots techniques. Les collisions de formulations sont refusées.
  Aucun classement vectoriel ni généralisation libre à cet étage.
- `read_field(field_id, snapshot, now_s)` : moteur de lecture structuré.
  Une future couche sémantique pourra proposer un identifiant mais
  devra encore valider le référent et l'intention de lecture. Ce
  moteur ne certifie pas à lui seul la qualité de cette classification.
  Pas de réponse si la donnée manque, est périmée, invalide ou issue
  d'une autre source.

Exemple de contexte SYNTHÉTIQUE (pas la tension effective de Qbo) :

```json
{
  "battery.voltage": {
    "source": "Qboard_3|Battery Controller",
    "key": "Voltage (V)",
    "unit": "V",
    "valid": true,
    "observed_at_s": 99.9,
    "value": 12.63
  }
}
```

Avec now_s = 100.0 et une demande de tension batterie : « La tension
actuelle de ma batterie est de 12,63 V. ». La lecture nominale n'utilise
jamais cette mesure : elle exige le champ _Nominal Voltage (V).
Pour l'odométrie le contrat exige également frame : odom pour la
position, base_footprint pour les vitesses.

La provenance (source + clé) et l'unité doivent correspondre à la
définition du champ. Booléens typés strictement, valeurs numériques
finies, zéro et valeurs signées licites, pourcentages 0–100,
bornes de Range reprises de la configuration mesurée précédemment
(avant 0,04–1 m et sol 0,10–0,80 m). Les valeurs textuelles de type
batterie et mode de charge sont limitées à une liste d'états explicites
expérimentale à confirmer sur les contrôleurs. Pas de coercition des
chaînes numériques ni des booléens depuis DiagnosticStatus ; le futur
adaptateur devra faire la conversion explicite (et gérer la locale).
Aucun domaine inconnu ou champ non disponible n'est substitué.

Les horodatages utilisent une même horloge monotone fournie par le
client. Limites expérimentales : 3 s pour diagnostics, 1 s pour
distances et 0,5 s pour odométrie/joint_states. Les caractéristiques
nominales sont étiquetées statiques, mais parce qu'elles proviennent
ici du même instantané diagnostic, elles exigent également une source
fraîche. On pourra définir ultérieurement un instantané de
configuration versionné indépendant. Les durées ne sont pas encore
validées sous charge ou selon la fréquence réelle des contrôleurs.
L'adaptateur devra établir l'origine, la qualité et l'âge de la mesure
réelle (pas seulement la date d'arrivée d'un ancien échantillon).
Les métadonnées fournies par le client ne constituent pas une preuve
d'authenticité ; aucune liaison ROS en production n'est incluse.

## Couverture initiale

28 champs, 59 formulations explicites : batterie (mesure, nominal,
capacité, type, secteur, mode de charge, extras estimés), Orin
(températures CPU/GPU, RAM/CPU/GPU %, puissance Orin, ventilateur RPM),
Dynamixel PAN et TILT (température, tension, position et couple),
distance avant gauche/droite et sol, position X et vitesses odométriques.

Noms d'origine = contrat expérimental normalisé basé sur les exemples
relevés lors de l'audit, non un inventaire validé de toutes les routes.
Les positions articulaires utilisent le nom du joint et non Position
Error. La puissance Orin n'est pas celle de l'ensemble du robot.

Pas d'autonomie estimée, puissance AX, courant des cellules, santé
batterie, mesures arrière désactivées, couleur nez, IMU, LCD ou bouche
tant que leurs contrats réels ne sont pas validés. Pas de requête
composée multi-champs dans cette première version. Pas de réécriture
LLM ni génération de variantes automatiques.

## Validation locale

- 29/29 formulations de contrôle résolues avec le champ et la valeur
  attendus (28 champs ; deux formulations de tension actuelle).
- 16/16 demandes hors registre sans annonce de valeur. Certaines sont
  de véritables questions techniques mais non couvertes ; ce sont des
  abstentions sûres, pas 16 preuves de compréhension sémantique.
- 255/255 contrôles négatifs de validité sur l'ensemble des champs
  (données absentes, origine et clé, unité, validité, horodatage,
  fraîcheur, valeur et trois contrôles de repère odométrique).
- 300/300 scénarios synthétiques ; les cas positifs sont des formulations
  enregistrées, pas un jeu inédit de paraphrases.
- 88 tests AIML : 86 réussis, deux ignorés localement (ROS Humble/FAISS
  absents). Validation sur Qbo à effectuer.

## Exécution sur Qbo

Depuis feat/aiml-technical-reads, dans ~/qbo_ws/src/qbo_driver,
avec ROS et le venv AIML habituels sourcés pour les tests :

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" python -m qbo_driver.qbo_aiml.technical_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --json > "$HOME/aiml_phase3d2.json"
```

Le benchmark ne charge aucun modèle, ne nécessite pas de compilation,
utilise exclusivement des valeurs fictives, et ne modifie aucun
index. Il compare le manifeste de la génération active aux empreintes
du corpus, puis les vérifie de nouveau à la fin. Il ne valide pas les
binaires FAISS. Le JSON contient les décisions et le total par famille.

## Suite

Avant branchement : inventaire des diagnostics et des messages des
contrôleurs réellement émis, collecte de snapshots non actionnants,
adaptation explicite des types/unités/repères, validation de la
fraîcheur et du retour des défauts. Définir un jeu inédit de questions
et mesurer séparément l'identification du champ (dont contrastes
nominal/mesure, pan/tilt, CPU/GPU, Orin/robot) et la validation
des valeurs. La liste de formulations est un garde-fou initial, pas
un remplaçant définitif du modèle multilingue. Les futures phases
conversation/intention pourront réutiliser ce contrat.

Révision du corpus de diagnostics : après inventaire, actualiser les
messages, sévérités et phrases tels que batterie PC Off, couple idle,
puissance AX, capteurs, Orin, Listen, TTS et QBoard2. Ne pas masquer
un nouveau défaut par une ancienne phrase sémantiquement proche.
Reconstruction FAISS contrôlée seulement après validation du corpus.
Aucune modification de ce corpus dans cette branche.

## Validation Qbo — 21 décembre 2026

88/88 tests confirmés sur Orin. Rapport aiml_phase3d2.json : 300/300
scénarios synthétiques, 29/29 formulations connues, 16/16 abstentions,
255/255 rejets de données invalides, 28 champs, 59 formulations.
Temps 2,358 ms pour 300 contrôles (7,86 µs par scénario en moyenne,
hors ROS/ASR/embedding/TTS). Fixture
`26e25917fd89374408434e1386f3a67caa469748b2df6cab95cb26eb17ed37b0`.
Génération `3743a7a246534050a1d29ca3c0fb1231` et les 13 empreintes
QA identiques au rapport phase 3D.1. Aucune valeur réelle acquise.

Décision : fusionner le prototype, conserver le moteur de production.
Les paraphrases nouvelles et les lectures composées restent non
couvertes. Les rejets hors registre ne démontrent pas la compréhension
sémantique. Phase 3D.3A : mesurer un routage sémantique expérimental sur
un jeu inédit, séparer famille, référent technique et intention, sans
réponse ni action. Phase 3D.3B : contrôler les candidats et ambiguïtés
sur un jeu de validation indépendant ; 3D.3C : formulation des réponses
avec préservation des faits. Venv, SBE, QA et index inchangés.
