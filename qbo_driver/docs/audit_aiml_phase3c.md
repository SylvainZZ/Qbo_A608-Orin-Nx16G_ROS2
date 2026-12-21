# AIML — phase 3C : comparaison multilingue E5

Base : PR #12 (phase 3B), 58/58 tests réels et rapport de 100 scénarios
validés sur Qbo. Le CLS actuel reste la production. Phase 3C = expérience
hors ligne, même corpus et mêmes scénarios ; aucun changement de politique,
seuil, venv, dépendance, SBE ou qbo_home_intent.

## Modèle candidat

`intfloat/multilingual-e5-small`, révision épinglée
`4a4cddf9cf6d77a61cc1c73f824ec2127773db85`. La fiche du modèle décrit
384 dimensions, 12 couches, une moyenne masquée normalisée et les préfixes
query/passage, y compris pour le français.
Sources : https://huggingface.co/intfloat/multilingual-e5-small et
https://huggingface.co/intfloat/multilingual-e5-small/tree/4a4cddf9cf6d77a61cc1c73f824ec2127773db85.
Le poids Safetensors fait environ 471 MB, tokenizer et fichiers associés
~22 MB supplémentaires. Prévoir au moins 1 GiB libre pour le téléchargement.
Ne pas télécharger les doublons PyTorch bin, exports ONNX ou OpenVINO.
Le choix de ce modèle ne présume pas de sa pertinence réelle sur Qbo.

## Méthodologie

Les trois configurations sont réévaluées avec les mêmes 100 cas figés :
- current_cls_qp : anglais, CLS, index FAISS persistants ;
- experimental_mean_qp : anglais, mean, index en RAM ;
- multilingual_mean_qp : multilingue, mean, index en RAM.

La comparaison anglais mean / multilingue mean isole le changement de
modèle avec le même pooling et les mêmes préfixes. La comparaison
CLS production / multilingue mean mesure l'écart global, pas le seul
effet du modèle. Tous les encodages CPU, lots corpus 32, requêtes unitaires.
Les modèles sont chargés successivement pour limiter la mémoire.
La phase 3B est rejouée avec le modèle anglais existant : comparer
génération, signature, SHA256 des scénarios et résultats de référence.
Le candidat est chargé par chemin absolu local, fast tokenizer et
Safetensors, sans code distant ni téléchargement pendant le benchmark.
Le script vérifie les fichiers requis et leur empreinte avant/après ;
la révision correspond au snapshot demandé au téléchargement.
Les index de production et le corpus sont revalidés au début/à la fin.
Pas d'appel à rebuild, pas de sauvegarde d'index ni de modification YAML.

Mesures : top1/top5/MRR des 69 cas annotés avec cible, distributions
des scores bruts positives/négatives par groupe, couverture et erreurs
de la politique existante, 31 abstentions attendues, gains/pertes par
cas entre méthodes (rang et politique), temps de chargement/encodage.
La mesure des temps inclut les deux poolings calculés sur la même passe
et ne constitue pas un benchmark de latence ROS. Les scores ne sont pas
des probabilités. Seuils et filtre lexical volontairement inchangés :
le résultat final peut rester plafonné malgré un meilleur classement.
Les 100 cas servent de référence comparative, pas de validation
indépendante après ajustement ou d'estimation statistique générale.

## Démarche Qbo

Arrêter le contrôleur AIML si lancé. Aucun colcon ni pip nécessaire.

```bash
cd ~/qbo_ws/src
git fetch origin
git switch feat/aiml-multilingual-benchmark
git pull --ff-only
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
PYTHONPATH="$PWD:$PYTHONPATH" python -m unittest discover -s test -p 'test_aiml*.py' -v
```

Téléchargement ponctuel du candidat dans un cache isolé. Le venv existant
(contient huggingface-hub 0.36.0) sert uniquement à télécharger les fichiers
publics, sans installation ou mise à jour. Les variables de cache sont
locales à cette commande et ne modifient pas le cache du modèle anglais.

```bash
EXP="$HOME/.local/share/qbo/aiml/experiments/hf"
REV=4a4cddf9cf6d77a61cc1c73f824ec2127773db85

HF_HOME="$EXP" HF_HUB_CACHE="$EXP/hub" HF_HUB_DISABLE_XET=1 \
HF_HUB_OFFLINE=0 TRANSFORMERS_OFFLINE=0 REV="$REV" \
python - <<'PY'
import os
from huggingface_hub import snapshot_download
path = snapshot_download(
    repo_id="intfloat/multilingual-e5-small",
    revision=os.environ["REV"],
    cache_dir=os.environ["HF_HUB_CACHE"],
    allow_patterns=["config.json", "model.safetensors", "tokenizer.json",
                    "tokenizer_config.json", "special_tokens_map.json",
                    "sentencepiece.bpe.model"],
    token=False, max_workers=2,
)
print("Snapshot:", path)
PY
```

Dans le même terminal, sans modifier globalement HF_HOME/HF_HUB_CACHE :
```bash
CANDIDATE="$EXP/hub/models--intfloat--multilingual-e5-small/snapshots/$REV"
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 PYTHONPATH="$PWD:$PYTHONPATH" \
python -m qbo_driver.qbo_aiml.multilingual_benchmark \
  --data-dir "$PWD/config/data_pairs" --candidate-dir "$CANDIDATE" \
  --json > "$HOME/aiml_phase3c.json"
```

Le JSON contient les métriques et toutes les décisions et rangs par cas.
Transmettre aiml_phase3c.json après succès. Sans --json, le mode texte
imprime le résumé et les transitions. Ne pas relancer pour les deux modes.
Si téléchargement ou chargement échoue (p. ex. tokenizer), transmettre le
message sans installer de paquet ni changer le venv. Le code ne tente
aucun téléchargement de secours pendant les mesures.

## Suite

La phase 3D évaluera séparément conversation (compréhension tolérante),
lecture technique (paramètre et valeur valides), diagnostic (route,
message et sévérité), commande (intention et confirmation séparées).
Ces principes et métriques pourront être adaptés à qbo_home_intent,
avec contraste entre équipements, pièces, intentions opposées et
exécution simulée, avant intégration réelle. Ce package reste inchangé.
Ne pas calibrer sur le jeu servant à valider une future décision :
prévoir un jeu de validation inédit réservé avant tout choix de seuil.

## Tests

63 tests AIML découverts localement, 61 réussis, 2 ignorés (ROS Humble
et FAISS absents), dont un passage synthétique des 100 cas dans le nouveau
chemin candidat. Aucun modèle réel téléchargé ni exécuté sur Orin ici ;
l'essai Qbo reste à réaliser.

## Validation sur Qbo — 21 décembre 2026

63/63 tests réussis (12,920 s). Benchmark réel sur Orin, 100 cas, dont
69 avec une cible et 31 abstentions attendues. Génération de production
`3743a7a246534050a1d29ca3c0fb1231` inchangée.

| Mode | Top 1 / 69 | Top 5 / 69 | MRR | Politique / 100 | Diagnostics / 15 |
|---|---:|---:|---:|---:|---:|
| E5 anglais CLS (production) | 41 | 54 | 0,6883 | 55 | 15 |
| E5 anglais mean | 38 | 50 | 0,6376 | 49 | 9 |
| E5 multilingue mean | 47 | 63 | 0,8024 | 51 | 11 |

Les trois modes respectent les 31 abstentions attendues, sans sélection
erronée observée. Le multilingue améliore la recherche brute (21 rangs
améliorés, 10 dégradés par rapport au CLS), notamment sur les paraphrases
(top 5 : 17/20 contre 11/20) et les lectures techniques (13/15 contre 9/15).
Il ne suffit cependant pas à améliorer la politique actuelle : 45
abstentions lexicales non souhaitées persistent et quatre diagnostics
connus passent sous le seuil 0,88 (B088, B089, B090, B095).
Temps de chargement / corpus / requêtes : anglais 0,914 / 7,050 / 4,685 s ;
multilingue 1,540 / 6,246 / 5,765 s. Mesures ponctuelles, non extrapolées.

Décision : fusionner uniquement l'outillage expérimental ; conserver le
modèle, le pooling, les seuils et les index de production. Phase 3D.1 :
comparer une recherche déterministe des diagnostics par route, événement
explicite et sévérité ; ne pas utiliser la similarité vectorielle pour
valider un événement connu. Tester les rejets et les collisions avant
une éventuelle intégration ROS. Le venv AIML, le SBE et qbo_home_intent
restent inchangés.
