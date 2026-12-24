# Vision — phase 3B.3 : comparaison d'identités et abstention

23 décembre 2026 — branche `feat/vision-recognition-reliability`.
Prérequis : phase 3B.2 validée. Aucun changement de SBE, AIML, environnement,
modèle SFace, données privées, seuil de production ni services ROS.

## Analyse de l'existant

`FaceDatabase::match` retient le meilleur score cosinus strictement positif
d'un seul embedding, sans deuxième candidat ni mesure de séparation entre
personnes. Les maxima sont sensibles aux échantillons atypiques et au nombre
d'exemples par personne. À égalité exacte le premier échantillon gagne.
Le nœud ajoute le nom gagnant à l'historique avant de vérifier suffisamment
la similarité et utilise la majorité historique avec le score de la dernière
comparaison. Le vote peut donc produire un prénom différent du candidat
dont provient le score, et les égalités du vote ne sont pas explicitement
résolues. Ce sont des causes possibles d'une confusion d'identité, non une
preuve de la cause d'un incident historique. La correction temporelle est
réservée à 3B.4.

## Banc hors ligne

`face_identity_benchmark` charge en lecture seule la base privée existante
via le chargeur validé en 3A.2. Aucun nœud ROS, caméra, inférence SFace,
enrôlement, commande d'actionneur ou écriture de base. Le programme ne
publie que des agrégats : aucun nom, vecteur, chemin de fichier individuel,
résultat par personne ou par exemple. Les erreurs sont génériques.
Les vecteurs doivent être finis, de dimension 128, de norme non nulle
numériquement. Le calcul du banc est limité à 512 embeddings chargés.

- Référence : leave-one-out exact, maximum cosinus, seuil strict > 0,45,
  ordre de la base en cas d'égalité. Calcul en double, donc de légères
  différences numériques au voisinage d'une frontière avec le code
  de production en float sont possibles.
- Comparaison connue : une empreinte retirée à la fois, puis exclusion
  de toutes les copies exactes de cette empreinte appartenant à la
  même personne. Si aucun exemple genuine distinct ne reste, le cas
  est compté comme non évaluable. Les doublons exacts entre personnes
  restent des conflits à signaler. Le banc compte les paires de doublons,
  pas les fichiers distincts; il ne déduit pas de doublons proches.
- Pseudo-inconnu : retrait de toute l'identité de la requête.
  Les candidats restants ne contiennent aucune empreinte de cette identité.
  Ce n'est pas une validation sur des personnes réellement nouvelles.
- Deux modes d'agrégation par personne : maximum des cosinus ou moyenne
  des trois meilleurs (ou des références disponibles si moins de trois).
  Une marge compare deux personnes distinctes, pas deux empreintes.
- Grille exploratoire : seuils 0,35 / 0,45 / 0,55 / 0,65 / 0,75,
  marges 0 / 0,05 / 0,10 / 0,15, égalités numériques rejetées;
  une ligne legacy à 0,45 sans abstention d'ambiguïté en complément.
  Cas connu : correct, erroné, abstention (ambiguïté ou score insuffisant).
  Pseudo-inconnu : accepté à tort ou rejeté.
  Les distributions résument les scores genuine, meilleurs imposteurs
  et leurs écarts sur les cas comparables (min, p05, médiane, p95, max).
- S'il reste un seul candidat, la marge n'est pas mesurable, seul le seuil
  s'applique; ce nombre est explicitement rapporté. Une base de deux
  personnes ne permet donc pas de qualifier la marge en pseudo-inconnu.
  Les prises de vue proches et la taille limitée de la base peuvent
  influer sur les statistiques. Pas de choix automatique de paramètres,
  ni de prétention à un taux de reconnaissance en conditions réelles.

## Validation sur Qbo

Arrêter les nodes vision et les actionneurs; aucun lancement ROS nécessaire.
Effectuer les commandes avec l'utilisateur habituel, sans sudo.

```bash
cd ~/qbo_ws/src
git switch feat/vision-recognition-reliability
git pull --ff-only

source /opt/ros/humble/setup.bash
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash

cd ~/qbo_ws/build/qbo_vision
ctest --output-on-failure -R '^test_face_'

cd ~/qbo_ws/src/qbo_vision
python3 -m unittest discover -s test -p 'test_face_*.py' -v

ros2 run qbo_vision face_identity_benchmark
```

Attendu : 13 tests C++, 56 Python. Le rapport doit être complet si au
moins deux identités et des références distinctes sont présentes.
Les résultats des politiques ne sont pas des assertions de réussite :
des erreurs ou abstentions sont précisément ce que l'audit doit mesurer.
En cas de données insuffisantes ou invalides, le programme se termine
en erreur (code 2) sans divulguer les données. Ne pas modifier la
base ni ajouter de photos pour faire passer le banc.

Transmettre uniquement le rapport agrégé. Les fichiers de la base
restent dans le stockage privé et ne doivent pas être envoyés.
Une validation indépendante et temporelle, avec consentement des
participants, sera nécessaire avant de retenir un réglage.



## Résultats Qbo — validation

13 tests C++, 56 Python validés. Rapport intégral des 41 politiques obtenu
sur 2 identités, 30 empreintes : aucun doublon exact intra/inter-identité,
30 essais connus évaluables et 30 pseudo-inconnus avec un seul candidat.

| Politique (seuil / marge) | Correct / erroné / abstention | Pseudo-inconnus acceptés |
| --- | --- | --- |
| Legacy 0,45 / 0 | 26 / 0 / 4 | 0/30 |
| Max 0,35 / 0,10 | 28 / 0 / 2 | 11/30 |
| Max 0,45 / 0,10 | 26 / 0 / 4 | 0/30 |
| Max 0,55 / 0,10 | 23 / 0 / 7 | 0/30 |
| Max 0,65 / 0,10 | 19 / 0 / 11 | 0/30 |
| Max 0,75 / 0,10 | 15 / 0 / 15 | 0/30 |
| Top3 0,45 / 0,10 | 25 / 0 / 5 | 0/30 |

Max : genuine min/médiane/max 0,2400/0,7545/0,9068;
imposteur 0,2160/0,3252/0,3997; écart genuine-imposteur
0,0019/0,3969/0,5662. Top3 : genuine médian 0,5893, imposteur
médian 0,2953, écart médian 0,3019. Tous les cas connus ont une
marge genuine positive, mais certaines empreintes sont faibles.
Aucune confusion mesurée dans ces folds; l'ancien vote temporel
reste une hypothèse non démontrée pour les confusions historiques.

**Décision validée :** maximum par personne, seuil strict 0,45,
marge 0,10 (égalité numérique rejetée) comme politique candidate
3B.4. Ne pas réenrôler ni changer les empreintes. Trois confirmations
consécutives à tester; validation indépendante réelle à venir
en 3B.5. Le pseudo-inconnu à deux identités ne teste pas la marge.

**État final : phase 3B.3 validée.**
