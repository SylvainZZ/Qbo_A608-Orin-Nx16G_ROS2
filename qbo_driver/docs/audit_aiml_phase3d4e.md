# AIML — Phase 3D.4E : référentiel candidat des actions

## Périmètre

Base : phase 3D.4D (PR #21, 8158cee545abccd36041bd3adc8fe378452605e7).
Le référentiel `config/knowledge_v2/actions` est indépendant des trois
familles précédentes. Aucun changement de l'AIML actif, du SBE, des
contrôleurs, des QA historiques, des index FAISS persistants ou de
l'environnement AIML. Aucun service ROS n'est utilisé par ce candidat.

## Inventaire et migration

Les 13 entrées anciennes de type set/test (77 variantes) concernent
uniquement le nez. Le ledger `migration.json` conserve le fichier,
les indices de ligne logique et de variante, le texte original, la
décision et les paramètres. 40 variantes rattachées, 37 en quarantaine.
Les templates couleur valides sont développés sur une liste finie,
pas interpolés avec un texte libre. Les 105 formulations distinctes
incluent quelques variantes naturelles explicites supplémentaires.

Deux seules intentions candidates :

- `action.nose.set_color` avec argument color parmi red, blue, violet,
  green, yellow, magenta, white, off.
- `action.nose.test_leds` sans argument.

Les codes physiques 0 à 7 restent un détail du contrat ROS de référence,
ils ne sont jamais émis par le candidat. Une demande de code brut,
un état du nez, une vérification non explicite, une cible non précisée
ou un libellé ambigu n'autorise aucun candidat. Pas de clignotement,
de restauration sans historique, de choix de couleur aléatoire,
de déplacement ou d'action domotique.

## Reconnaissance

Correspondance exacte de la phrase entière sur une grammaire finie.
Normalisation casse, accents, espaces, apostrophes françaises, tirets
et une ponctuation finale. Aucune similarité embedding/LLM pour décider
d'une action. Pas de recherche par sous-chaîne, de contexte hérité, de
négation, de condition, de citation, d'ordre multiple ni de paramètre
brut. Une formulation inédite est rejetée même si elle est plausible.
La normalisation travaille sur le texte ASR reçu, elle ne garantit pas
que ce texte reproduise correctement l'intention orale humaine.

Exemple de proposition pour « Mets ton nez en jaune » :

```json
{
  "action_id": "action.nose.set_color",
  "arguments": {"color": "yellow"},
  "status": "blocked_pending_qboard2_audit",
  "authorized": false,
  "executed": false,
  "response": null
}
```

Le candidat ne contient aucune destination ROS exécutable. Il ne valide
ni autorisation ni résultat et ne produit pas de confirmation vocale.
Les phrases hors liste renvoient None ; pas de déduction ni d'ordre
transmis. Ce n'est pas encore une interface SBE.

## Audit du contrat QBoard2

Sources vérifiées par empreintes SHA-256 textuelles (CRLF et dernier
saut de ligne normalisés) et témoins littéraux :
`qbo_msgs/msg/Nose.msg`, `qbo_msgs/srv/TestLeds.srv`,
`qbo_arduqbo/src/controllers/nose_controller.cpp`.
Le contrôleur affecte last_color_ avant l'appel driver_->setNose.
Le diagnostic color_code/color_name ne constitue donc pas une mesure
physique de la LED. De plus, testNoseLedsCallback renvoie success=true
même dans sa branche code<0 (message « Nose test sent, no response
expected »), alors que last_nose_action_ok=false. Le sens exact du
retour driver et la confirmation du matériel devront être audités.
Ne pas confondre réception, acceptation, exécution et résultat vérifié.
Aucune modification de ce contrôleur ici : à reprendre lors de la
validation QBoard2.

## Intégration future

Le SBE sera responsable de la priorité, de l'autorisation, de la
séquence et des confirmations selon les capacités du robot. Les
contrôleurs exécutent et rapportent leur état réel. L'AIML reformule
seulement les résultats confirmés. Une synthèse multi-diagnostics
pourra être une autre capacité de formulation, sur un lot structuré
choisi par le SBE, avec maintien des sévérités et des incertitudes.
Les futures intentions domotiques suivent une séparation analogue,
mais le package qbo_home_intent n'est pas modifié ici.

## Validation

- 194 tests AIML locaux : 192 réussis, deux ignorés (ROS Humble/FAISS
  non disponibles), 14 nouveaux tests.
- 799/799 cas du banc candidat : positifs/négatifs indépendants,
  migration de chaque variante, expansions des templates et
  non-collision avec les autres familles historiques.
- Non-régression diagnostics : 707/707 statiques, 630/630 wrapper,
  329/329 dynamiques.
- Ce banc ne valide aucune action réelle et ne charge aucun modèle.
- Validation Qbo confirmée par Sylvain : 194/194 tests (17,869 s),
  799/799 cas du rapport aiml_phase3d4e.json, 76 candidats bloqués,
  723 rejets, aucune exécution.
- Complément avant fusion : 36 formulations distinctes supplémentaires,
  attendues indépendamment du registre. 835/835 cas locaux et contrôle
  d'égalité de l'inventaire couvert (105/105, aucune formulation absente
  ni inattendue). 192/194 tests locaux, deux ignorés comme précédemment.
  Ce complément concerne uniquement le banc et ses assertions ; pas de
  modification du moteur. Il n'a pas été rejoué sur le Jetson avant fusion.

Depuis l'environnement AIML existant, sans compilation :

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.action_knowledge_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2/actions" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d4e.json"
```
