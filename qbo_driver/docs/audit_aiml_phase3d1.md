# Audit AIML — phase 3D.1 : diagnostics déterministes

## Objectif et périmètre

Expérience hors ligne, indépendante de ROS, PyTorch, Transformers et FAISS.
Le contrôleur AIML de production, le service GenerateText, les modèles,
le corpus, les seuils, les index persistants, le venv AIML, le SBE et
qbo_home_intent ne sont pas modifiés.

La phase 3C a montré que le classement vectoriel multilingue s'améliore,
mais que quatre diagnostics connus sont rejetés par le seuil hérité de
0,88. Or ces messages structurés viennent de contrôleurs : la proximité
sémantique ne constitue pas une preuve d'identité.

## Contrat expérimental

- Clé composée : hardware ID et catégorie du diagnostic, séparés par un
  unique caractère `|`.
- Sévérité exacte : 0/info/OK, 1/warn, 2/error ; valeurs inconnues, STALE
  et booléens ne sont pas assimilés à un défaut connu.
- Message : variante explicitement inscrite au corpus. Normalisation
  limitée à la casse, la composition Unicode NFC et les espaces.
  Pas de suppression de ponctuation, d'accents ou de signes, pas de
  recherche approximative, pas d'inférence de sévérité.
- Les catégories et alias autorisés sont recensés dans `deterministic_diagnostics.py`.
  Il s'agit d'une liste expérimentale, non d'un inventaire validé de
  tous les noms émis en exploitation. Les axes pan/tilt et les états
  Orin Power/Temp/Fan-RAM-CPU/Network sont séparés.
- Variantes répétées d'une même entrée : dédupliquées. Entrées
  distinctes avec la même clé : refus, jamais départagées par un score.
- Réponse existante du corpus sélectionnée seulement après résolution ;
  paramètres validés par le moteur de rendu existant. Pas de LLM.
  Le premier texte valide est utilisé pour rendre l'essai reproductible,
  sans créer de nouvelle formulation. Aucun actionneur n'est appelé.
- Échec de résolution : aucune réponse diagnostique, raison explicite.
  Aucun score artificiel et aucune recherche vectorielle de secours.

## Comparaison (15 scénarios B086–B100)

| Méthode | Cas réussis | Connus reconnus | Abstentions correctes |
|---|---:|---:|---:|
| CLS anglais, phase 3C sur Orin | 15/15 | 10/10 | 5/5 |
| Mean anglais, phase 3C sur Orin | 9/15 | 4/10 | 5/5 |
| Mean multilingue, phase 3C sur Orin | 11/15 | 6/10 | 5/5 |
| Déterministe, phase 3D.1 local | 15/15 | 10/10 | 5/5 |

Même fixture SHA-256 :
`7f3e837c4f66cfe882a95b41b8af5f8e6813743689e2856e232895b3fbefe3f7`.

Couverture du corpus local : 46 entrées diagnostiques, 92 variantes,
202 contrôles de variantes avec alias de route réussis, 404 contrôles de
sévérités incorrectes rejetés, zéro collision. Les contrôles sont
générés à partir du corpus ; ce ne sont pas 606 événements indépendants
ni des mesures du matériel. 73 tests AIML locaux : 71 réussis, deux
ignorés (ROS Humble et FAISS absents). Validation Orin à effectuer.

## Exécution sur Qbo

À partir de la branche feat/aiml-deterministic-diagnostics, dans
~/qbo_ws/src/qbo_driver, avec le venv AIML existant et ROS sourcé pour
les tests de non-régression :

```bash
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" python -m qbo_driver.qbo_aiml.diagnostic_benchmark \
  --data-dir "$PWD/config/data_pairs" \
  --index-dir "$HOME/.local/share/qbo/aiml/index" \
  --json > "$HOME/aiml_phase3d1.json"
```

Le second programme ne charge aucun modèle et ne nécessite pas de build.
Il lit le manifeste de la génération active pour vérifier les empreintes
du corpus, puis vérifie que le pointeur et le corpus restent inchangés.
Il ne vérifie pas le contenu binaire FAISS (inutile pour cette sélection).
Le fichier JSON contient les décisions et la couverture ; code retour
non nul en cas d'échec. Sans --json, résumé lisible sur le terminal.

## Limites / prochaine décision

- Le corpus historique contient des messages et réponses qui peuvent
  avoir vieilli au cours de l'audit matériel : p. ex. puissance AX non
  mesurable, diagnostic Orin Fan feedback unavailable, nouveaux états
  capteurs, Listen et TTS. La correspondance exacte ne valide PAS la
  véracité des formulations historiques. Notamment B087 demande
  d'appuyer sur le bouton rouge alors qu'il s'agit d'un cas synthétique.
- Avant intégration production, inventorier les vrais couples
  hardware_id/name, message, niveau de chaque contrôleur, vérifier les
  messages dynamiques et composés, revoir les réponses historiques et
  constituer un jeu de tests inédit. Ne pas assouplir les routes pour
  masquer des divergences. Aucun événement inconnu n'est reformulé
  automatiquement en défaut connu.
- Les résultats ne justifient pas de changer le moteur conversationnel.
  La séparation route/événement/sévérité pourra servir au futur audit
  qbo_home_intent, mais une commande domotique conserve sa validation
  d'intention, son autorisation et sa confirmation d'exécution propres.

## Validation Qbo — 21 décembre 2026

73/73 tests réussis. Rapport aiml_phase3d1.json : 15/15 scénarios,
10/10 événements connus, 5/5 abstentions, 46 entrées, 92 variantes,
105 clés, zéro collision, 202/202 contrôles positifs, 404/404 rejets
pour sévérité erronée, aucune erreur de couverture. Les 13 empreintes
SHA-256 QA concordent avec les fichiers GitHub de la branche.
Génération 3743a7a246534050a1d29ca3c0fb1231 et fixture inchangées.
Construction 6,253 ms ; 15 résolutions 0,525 ms (environ 35 µs chacune,
hors ROS/TTS, mesure ponctuelle). Comparaison 15/15 identique au CLS
anglais sur cette fixture, sans embeddings ni FAISS.

Décision : fusion de l'expérience, sans basculer le contrôleur ROS.
Avant activation, revoir les anciens diagnostics et les formulations
avec les contrôleurs audités : batterie PC Off (état remonté et non
certitude physique), torque idle (information normale, annonce gérée
par SBE), nouvelles sévérités réellement émises, puissance AX non
mesurable, capteurs, Orin, Listen, TTS, puis QBoard2. Prévoir un inventaire
contractuel des messages, niveaux, routes, variantes et réponses,
avec un jeu inédit et des tests de non-régression. Toute évolution du
corpus impliquera une reconstruction contrôlée de la génération FAISS,
pas une modification silencieuse. Les phrases restent inchangées ici.

Phase suivante : lectures techniques expérimentales avec sélection de
l'intention séparée de la validation des valeurs, de leur origine, de
leurs unités et de leur fraîcheur. Venv AIML et SBE inchangés.
