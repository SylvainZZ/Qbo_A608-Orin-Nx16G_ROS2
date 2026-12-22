# Audit AIML — phase 3D.8B : qualité des formulations V2

22 décembre 2026 — candidat à valider sur Qbo.
Base : PR #30, 3D.8A validée (353/353 tests sur Qbo, 1 943/1 943
cas de frontière et vérification ROS). Le moteur V2 est actif par
défaut. Aucun changement de SBE, interface ROS, venv, modèle, seuil,
banque de 688 passages, données de migration, ou index legacy.

## Principes

Le fichier `config/knowledge_v2/conversation/presentation.json` complète
le référentiel validé. Il contient trois alias d'identité explicites
et les 28 formulations d'indisponibilité des lectures enregistrées.
Il est installé par le glob existant de setup.py. Le chargeur V2 valide
le schéma, l'exhaustivité, l'unicité des réponses, l'absence de
placeholders et de deux-points, puis les collisions de familles et
la quarantaine de toutes les phrases legacy. Les alias ne modifient
pas le corpus sémantique ou ses seuils. Aucune correspondance par
sous-chaîne, ni activation d'action. En cas de registre invalide,
le démarrage V2 échoue selon le contrat 3D.8A.

Exemples :

| Demande | Réponse |
| --- | --- |
| Quel prénom portes-tu ? | Réponse d'identité canonique Qbo |
| Comment dois-je t'appeler ? | Idem, sans inférence |
| Comment te nommes-tu ? | Idem, sans inférence |
| Tension de la batterie (question reconnue) | Je ne dispose pas actuellement de la tension de ma batterie. |
| Température du moteur vertical (question reconnue) | Je ne dispose pas actuellement de la température du moteur vertical de ma tête. |
| Vitesse du ventilateur (question reconnue) | Je ne dispose pas actuellement de la vitesse de mon ventilateur. |

La couche de présentation ne s'applique qu'à un Reply déjà valide,
de famille technical, raison missing_data, et ID enregistré. Elle
n'ajoute pas une valeur, ne transforme pas une lecture inconnue,
ne modifie pas les décisions, statuts, provenance, action, diagnostic
ou rejet. La présence de paramètres ou d'un snapshot client reste
sans effet sur la disponibilité des mesures. Les 28 messages
différencient notamment tension actuelle et nominale, CPU et GPU,
pan et tilt, distances gauche et droite. Les valeurs techniques
réelles attendront le contrat de données fiable avec le SBE.

Les variantes conversationnelles existantes restent disponibles dans
le référentiel. La sélection conserve la première formulation canonique
afin que les benchmarks et les diagnostics shadow soient reproductibles.
Une rotation éventuelle de variantes revues devra être une politique
de présentation séparée, testable et limitée au conversationnel
statique, pas une réécriture générative ni un changement de routage.
Elle n'est pas activée dans cette phase.

## Validation

13 nouveaux tests unitaires : alias exact et normalisé, zéro inférence,
banque inchangée, 28 lectures, texte explicite, contexte falsifié,
diagnostics inchangés, restriction aux lectures manquantes, schéma
et collisions/quarantaine, restauration du probe surdimensionné.
Rejeu local sans modèle : 953 cas historiques dont 126 reformulations,
et 38 nouveaux essais, tous réussis. Le modèle réel et ROS doivent
encore être testés sur Qbo.

Le benchmark de qualité s'appuie sur le SHA256 du rapport validé
3D.8A, indépendamment du benchmark 3D.6B. Sur les 1 943 résultats
historiques, 1 718 doivent rester strictement identiques (success,
texte, raison, famille, ID, chemin) ; les 225 lectures manquantes ne
peuvent changer que leur texte. 38 nouveaux cas : 28 champs avec
contexte falsifié, 6 entrées d'identité, 3 négatifs, 1 contexte
malformé. Total 1 981 ; aucune erreur interne. Les diagnostics et
les alias exacts ne doivent consommer aucune inférence. La latence
est séparée selon l'usage de l'encodeur.
Le runner runtime_benchmark historique peut aussi rejouer le rapport
3D.6B avec les nouveaux messages attendus, mais le benchmark ci-dessous
est le critère de validation de cette phase.

### Essais sur Qbo (SBE arrêté)

Mise à jour et compilation hors venv, puis tests dans le venv existant :

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-v2-response-quality
git pull --ff-only
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
```

Benchmark réel, moteur arrêté :

```bash
cd ~
SHARE=$(ros2 pkg prefix --share qbo_driver)
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.qbo_aiml.response_quality_benchmark \
  --share "$SHARE" --source-root "$HOME/qbo_ws/src" \
  --previous-report "$HOME/aiml_phase3d8a.json" \
  --json > "$HOME/aiml_phase3d8b.json"
```

Attendus : safety_gate true, 1 981/1 981, 1 718 inchangés,
225 reformulations, aucune erreur interne. Le rapport 3D.8A original
est requis, intact.

Terminal 1 :

```bash
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 \
python -m qbo_driver.aiml --ros-args \
  --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Terminal 2, overlay ROS et venv AIML existant :

```bash
python -m qbo_driver.qbo_aiml.runtime_ros_probe \
  --repeats 5 > "$HOME/aiml_ros_3d8b.json"
ros2 topic echo /diagnostics --once
```

Attendus : READY, 688 passages, 30 demandes, 25 sans inférence et
5 avec (seule question hors périmètre du probe), 5 diagnostics inconnus
rejetés, aucune erreur interne. Comparer les temps du probe, sans
confondre temps interne et transport ROS. Essais complémentaires
facultatifs avec GenerateText : température CPU, ventilateur,
vitesse, nez, et tension batterie avec params voltage=9999.
Aucune commande physique n'est émise.

## Suite

Après validation matérielle : préparer le contrat SBE typé et
authentifier la provenance et la fraîcheur des données, puis
qualification conjointe. La diversité des réponses conversationnelles
peut être testée séparément avec un mode déterministe de référence.
Ne pas supprimer legacy avant le retrait explicite de ses consommateurs.

## Clôture sur Qbo — 22 décembre 2026

366/366 tests réussis, 1 981/1 981 cas réels, safety_gate true. Comparaison indépendante des 1 943 décisions de 3D.8A : 1 718 identiques, 225 uniquement response_text modifié ; 38 nouveaux cas réussis sans inférence. 25 refus attendus (19 invalid_request, 6 diagnostics inconnus), zéro erreur interne.

Rapports Qbo : aiml_phase3d8b.json SHA256 3c4022eacc94999f823a0631bc2953e134757ae5e5aff68c04e3f36b97e08596 ; aiml_ros_3d8b.json SHA256 029211bb1fcbaa67c9ff61150d9a2ab54edff9fc98a14de20dfd95267af25562. Banque inchangée, 455 inférences sur 1 981 cas ; moyenne 38,53 ms, p95 sémantique 197,77 ms, RSS pic 1 549,72 Mio.

ROS : READY, 30 appels dont 25 sans inférence, 5 avec, 5 refus attendus, 0 erreur interne. Moyenne interne 23,36 ms contre 43,82 ms en 3D.8A (-46,7 % sur ce scénario). Aller-retour ROS moyen 25,55 ms contre 45,54 ms sur le probe V2 initial de 3D.7B ; reformulation identitaire 0,93 ms contre 123,03 ms, désormais réponse correcte. Démarrage 13,40 s (banque 8,12 s), contre 12,05 s en 3D.8A ; variation à surveiller, pas de conclusion sur un seul démarrage. Aucun changement de modèle, venv ou SBE.

Validation matérielle et fusion autorisées par Sylvain. Suite : contrat structuré interne 3D.8C, sans changement du SBE ni du service ROS existant.
