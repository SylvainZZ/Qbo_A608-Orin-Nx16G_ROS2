# AIML — Phase 3D.4D : diagnostics dynamiques et composites

## Périmètre

Phase 3D.4C fusionnée par PR #20, base
`06172bc5b5167cfd351aad7057a834b7b56f7f1d`.
Les tests de cette phase sont hors ligne, sans ROS, FAISS, GPU, LLM,
ni modification de l'environnement Python ou du SBE. Aucun changement
des contrôleurs, de la logique AIML active ou des QA historiques.
Les index persistants ne sont ni ouverts ni modifiés.

## Contrats candidats

Le fichier `config/knowledge_v2/diagnostics/dynamic.json` complète
les événements statiques : 87 règles, 7 groupes, 8 couples source/statut
(les deux noms possibles du node TTS), 55 IDs distincts, dont 2 déjà
présents pour les messages Orin simples. Les règles distinguent :

- Orin : puissance, températures CPU/GPU, utilisation moyenne
  RAM/CPU/GPU, stockage, ventilation, indisponibilité, jtop.
- Listen : messages de capture effectivement préfixés par
  `Audio capture: `, dont microphone absent/ambigu, source incorrecte,
  changement de route, erreur PulseAudio, erreur Whisper.
- TTS : sortie Pulse indisponible (WARN ou ERROR), configuration audio,
  délai, retour non nul des exécutables connus, annulation et WAV invalide.
  Les détails libres, identifiants de périphérique ou stderr ne sont
  jamais interpolés dans la parole ; seuls les nombres typés le sont.
  Les messages vides ou multiligne, les exécutables non listés et les
  erreurs libres hors contrat restent non reconnus.

Le moteur appelle d'abord le référentiel statique inchangé dans son
mécanisme de sélection. Quelques formulations statiques (Orin, Listen)
sont corrigées sans changer les IDs, les événements ou les contrats.
Puis il applique un contrat par source + catégorie + format + sévérité.
La réponse est déterministe, sans embedding ni LLM. Tous les chemins
de source sont épinglés par empreinte SHA-256 normalisée et témoins
littéraux à des lignes du code. Les messages composés par plusieurs
fonctions (préfixe de capture, erreurs runtime) tracent les deux sources.

## Mesures et sévérités

Profil de seuils de `config/OrinA608Diag_param.yaml` vérifié sur le
dépôt : puissance 40/60 W, température 65/70 °C, RAM/CPU/GPU 80/95 %,
stockage 85/95 %. C'est le profil de référence de l'audit, pas une
lecture live des paramètres. Les seuils C++/Python ou ROS configurables
ne sont pas modifiés. Avant une éventuelle intégration, il faudra
garantir la cohérence avec les paramètres effectivement chargés.

Les nombres ont exactement une décimale, sans exposant, unité injectée,
NaN ni infini. Bornes de validation candidat : température -40..200 °C,
pourcentages 0..100, puissance 0..10000 W (borne de parsing prudente,
pas seuil constructeur). Pour un diagnostic High, la valeur doit
être compatible avec WARN ou ERROR. Le contrôleur calcule le niveau
avant l'arrondi à une décimale : près du seuil, la valeur affichée
peut correspondre à deux niveaux. Le moteur conserve ces possibilités,
puis confronte le maximum au niveau ROS global. Exemple 60.0 W
peut être WARN ou ERROR selon la mesure originale ; aucune précision
supplémentaire n'est inventée. Les valeurs sont des mesures signalées,
pas des valeurs lues à la demande.

## Composites Orin

La composition n'est autorisée que pour les quatre catégories qui
agrègent réellement leurs messages (Power, Temp, Fan/RAM/CPU, System).
Séparateur exact `; `, ordre conforme au producteur, un événement
par emplacement (CPU, GPU, RAM, fan, etc.). Un fragment inconnu,
un double événement pour un même emplacement, un niveau agrégé
incompatible ou un ordre invalide invalide le message entier.
Un défaut jtop indique l'absence de snapshot ; il ne peut coexister
avec une mesure de snapshot (CPU/RAM système restent possibles).
Les exceptions jtop libres contenant un séparateur potentiel sont
refusées en composite pour éviter de les interpréter comme de vrais
événements. Les détails d'exception ne sont jamais prononcés.
Listen et TTS ne sont jamais décomposés en sous-événements.

## Migration et limites

Le registre et les 92 variantes historiques de 3D.4C restent intacts
sur le plan des contrats : 41 rattachées, 51 en quarantaine.
Les anciens libellés Orin ne sont pas ressuscités par similarité ;
ils sont remplacés par des contrats pour les nouveaux événements réels
du code. Les anciens diagnostics QBoard2 et estimations AX restent
exclus. Pas d'authentification, de fraîcheur de message ni de preuve
de publication live : à traiter au niveau de l'intégration/adaptateur.
Le parser ne déclenche ni parole ni action. Il n'est pas branché à ROS.

## Validation

- Tests AIML locaux : 180 exécutés, 178 réussis et 2 ignorés localement
  (ROS Humble/FAISS indisponibles), 21 nouveaux tests.
- 707/707 cas du banc statique conservés.
- 630/630 cas statiques rejoués via le wrapper (les 77 essais de choix
  alternatif de variante restent au banc statique, wrapper index 0).
- 329/329 cas dynamiques (cas explicites indépendants et couverture
  générée de chaque expression, plus mauvais matériel).
- Aucun test GPU, compilation, téléchargement ou écriture d'index requis.
- Validation Qbo confirmée par Sylvain : 180/180 tests, 707/707 statiques,
  630/630 non-régression, 329/329 dynamiques (rapport aiml_phase3d4d.json).
- Avant fusion, sept formulations numériques ont été réécrites pour la
  parole sans deux-points. Le banc vérifie leur absence dans toutes les
  réponses dynamiques, sans changer messages sources, IDs, seuils ou
  valeurs. Retest local après modification : 178/180 réussis, deux ignorés,
  707/707 statiques, 630/630 non-régression, 329/329 dynamiques. La
  validation Qbo ci-dessus précède la retouche rédactionnelle.

```bash
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v

PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.dynamic_diagnostics_benchmark \
  --knowledge-dir "$PWD/config/knowledge_v2/diagnostics" \
  --data-dir "$PWD/config/data_pairs" \
  --source-root "$PWD/.." \
  --json > "$HOME/aiml_phase3d4d.json"
```
