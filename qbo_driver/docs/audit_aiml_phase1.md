# Audit AIML — phase 1 : fiabilité (21 décembre 2026)

## Référence avant correctifs

Qbo, A608 / Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
Base Git : 54789bf. Venv AIML à conserver sans modification :
Python 3.10.12, PyTorch 2.5.0a0+872d972e41.nv24.08 (CUDA 12.6
disponible), transformers 4.41.2, faiss-cpu 1.13.2, NumPy 1.26.4.
Modèle E5 intfloat/e5-small-v2 (CPU), Qwen désactivé.
Aucun changement des dépendances, du cache des modèles, des QA ou du SBE.

Les 13 fichiers QA fournissent 672 variantes, dont 92 diagnostics.
Les anciens index ont disparu lors des compilations. Revectorisation
initiale : 6,948 s (temps client ROS inclus), 1,8 Mo de fichiers.
Au repos après vectorisation : ~3,07 Go de RAM système, aucun swap,
CPU ~50,3 °C, VDD_IN ~7,06 W (échantillons de la campagne initiale).
A, E, F, G, H corrects ; B imprécis ; C hors domaine renvoyait une
confirmation de commande ; D paramètre voltage non remplacé.
Les scores bruts F/G/H étaient 0,943/0,923/0,924 au seuil 0,88.

## Nouveau contrat

- Interfaces inchangées : /aiml/generate_text (qbo_msgs/srv/GenerateText),
  /aiml/vectorize_index (std_srvs/srv/Trigger). En l'absence de génération
  valide, la réponse à une demande de texte retourne success=False,
  response_text vide. Les services restent actifs pour reconstruire.
- Racine persistante configurable par index_dir (démarrage uniquement),
  par défaut ~/.local/share/qbo/aiml/index. Le package ne distribue plus
  d'index généré ; les données QA restent dans le share ROS.
- Embedding inchangé : CLS, normalisation L2, IndexFlatIP, préfixes query:
  et passage:. Modèle partagé, lots de 32 par défaut (1 à 128,
  paramètre embedding_batch_size au démarrage). Le sous-index diagnostic
  réutilise les vecteurs du corpus principal, et ne réencode pas le modèle.
  L'ordre des fichiers est déterministe ; les arrondis/ties peuvent changer
  marginalement avec le batching.
- Une génération UUID contient index.faiss, index.json, diag.faiss,
  diag.json, manifest.json. Les métadonnées incluent la version du format,
  le modèle/révision (si renseignée par Transformers), la dimension,
  les SHA-256 des fichiers QA et des quatre fichiers générés. Les deux
  mappings sont comparés au corpus, le type, métrique et dimensions FAISS
  ainsi que le nombre de vecteurs sont vérifiés avant activation.
  Modifier les QA (même leur formatage) exige une nouvelle vectorisation.
- Reconstruction puis relecture/validation des deux index avant remplacement
  atomique de current.json. Un échec avant ce remplacement ne modifie pas
  la génération active. Les générations précédentes restent sur disque ;
  aucun nettoyage automatique (ne pas effacer pendant l'utilisation).
  Si les QA ont changé, une ancienne génération peut rester en mémoire
  après un échec mais ne sera pas acceptée au prochain démarrage.
  Les fsync précèdent la publication ; si le dernier fsync du répertoire
  échoue après le rename, la publication reste visible mais la durabilité
  après coupure électrique n'est pas garantie.
- Pas de migration automatique des anciens fichiers non versionnés :
  reconstruire une fois dans la nouvelle racine.
- /diagnostics : qbo_aiml: AIML Status, 1 Hz hors opération bloquante.
  UNAVAILABLE (ERROR), REBUILDING (WARN), READY (OK), DEGRADED (WARN si
  reconstruction échouée avec génération précédente encore active).
  Champs : état, chemin, génération, nombres de variantes, taille de lots,
  compteurs, durée et dernière erreur de reconstruction.
  La vectorisation est encore synchrone et bloque les autres callbacks
  pendant son exécution ; on publie l'état avant et après. Les requêtes
  en attente ne sont pas traitées en parallèle. Pas de garantie de
  disponibilité temps réel ou de détection d'une corruption disque
  après chargement en mémoire ; la validation se fait au chargement.
- Arrêt compatible Humble via try_shutdown.

## Installation et validation

Compilation hors venv, avec l'outil Setuptools isolé déjà disponible :
```bash
cd ~/qbo_ws
PYTHONPATH="$HOME/.local/qbo-build/setuptools79:$PYTHONPATH" \
  colcon build --symlink-install --packages-select qbo_driver --allow-overriding qbo_driver
source install/setup.bash
source ~/venvs/aiml/bin/activate
cd ~/qbo_ws/src/qbo_driver
python -m unittest discover -s test -p 'test_aiml*.py' -v
HF_HUB_OFFLINE=1 TRANSFORMERS_OFFLINE=1 python -m qbo_driver.aiml \
  --ros-args --params-file ~/qbo_ws/src/qbo_driver/config/qbo_aiml.yaml
```

Dans un autre terminal ROS sourcé :
1. Premier démarrage sans index : diagnostic ERROR, demande de génération
   connue retourne False, services disponibles.
2. Appeler /aiml/vectorize_index, vérifier 672/92, état READY, current.json.
3. Rejouer A/E/F/G/H (résultats appropriés, formulation non déterministe).
4. Arrêter et relancer sans vectoriser : même UUID, READY.
5. Recompiler puis relancer : même UUID, mêmes compteurs de variantes.
6. Revectoriser : UUID nouveau, 672/92, ancienne génération conservée.
7. Test d'absence/corruption avec une racine d'essai via index_dir,
   distincte de l'index opérationnel, ou utiliser les tests unitaires.

Le test_engine standalone lit maintenant par défaut la racine persistante ;
  --index-dir reste disponible pour la surcharge. Les tests de pertinence
  ne sont pas une mesure hors corpus.

Tests hors matériel : cas de stockage avec un backend simulé et
contrat ROS avec messages simulés ; deux tests utilisent FAISS et les
messages ROS réels lorsqu'ils sont présents. Validation Jetson à réaliser.

## Hors périmètre

Phase 2 : sélection de catégories, seuils et abstention hors domaine,
paramètres de réponse obligatoires, confirmations d'action et routage.
C et D ne sont pas corrigés ici. Phase 3 : concurrence et performance,
évaluation Qwen et modèles multilingues. Aucun changement de venv ou SBE.

## Validation Jetson — 21 décembre 2026

22 tests réussis, dont FAISS réel et sérialisation des messages Humble.
La reconstruction a produit 672 variantes principales et 92 diagnostics
en 9,087 s (10,213 s côté client), génération
`3743a7a246534050a1d29ca3c0fb1231`.
Démarrage hors ligne, réponse connue, redémarrage puis recompilation
(2,60 s) : même génération et diagnostic READY confirmés par Sylvain.
Phase 1 validée. Ne pas reconstruire pour la phase 2 si les QA restent
inchangées.
