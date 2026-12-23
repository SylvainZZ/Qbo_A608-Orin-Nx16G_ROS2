# Qbo Vision — 2A.3 : association spatiale et occultations

23 décembre 2026, branche feat/vision-tracking-reliability.
Prérequis : résultats 2A.2B dans audit_vision_phase2a2.md.
Périmètre : tracker seulement, un seul interlocuteur publié, pas de
reconnaissance biométrique, pas de follower/moteur, aucun changement SBE,
messages ROS, modèles, dépendances, pilote caméra ni environnement.

## Politique

- SEARCH : YuNet global, tous rectangles et landmarks valides conservés
  en mémoire pour l'image actuelle. Priorité initiale déterministe :
  taille normalisée (65 %), proximité centre (25 %), score (10 %).
  Égalité départagée par géométrie, pas par ordre des lignes du détecteur.
- CANDIDATE : trois observations (paramètre existant) compatibles avec le
  rectangle précédent; intervalle source <=200 ms. Aucun autre candidat
  ne peut compléter cette série. En cas d'ambiguïté ou absence, abandon
  de la candidature. Aucun ID/pose en SEARCH ou CANDIDATE.
- TRACKING : KCF et Kalman comme en 2A.2B. Toutes les 0,4 s source,
  recheck YuNet **global** (au lieu de local avant global), comparaison
  des candidats avec mesure KCF et prédiction Kalman; IoU >=0,30,
  écart de centre <= demi-dimension et ratio de taille 1/1,6 à 1,6.
  Un candidat unique compatible garde la session, même si un autre
  visage est plus grand ou mieux scoré. Plusieurs compatibles = ambiguïté,
  abandon; aucun compatible = abandon dès ce recheck (plus de seconde
  vérification manquée tolérée). Cette prudence peut augmenter les pertes
  si YuNet ne voit plus un profil; à mesurer. KCF reste seul entre rechecks.
- Récupération KCF locale 2A.2B conservée, strictement limitée à une
  détection brute YuNet dans la ROI, nouvelle mesure valide. Une
  récupération ne reporte plus la vérification globale. Si celle-ci est
  due, elle prend la décision finale sur la même image.
- Après une perte KCF non récupérable ou recheck incompatible : priorité
  spatiale bornée de 600 ms source, `target_hold_s` (0 désactive,
  maximum 2 s). Retour compatible avec dernier rectangle brut peut
  démarrer une nouvelle candidature, mais jamais reprendre l'ancien ID.
  Durant la réserve, une autre cible non compatible n'est pas sélectionnée.
  À expiration, retour à sélection libre et remise à zéro de candidature.
  Stream invalide, disable, changement caméra/calibration, reset du filtre
  ou gap temporel réinitialisent la réserve. Aucune pose prédite publiée.
- Haar reste déchargé par défaut. Opt-in historique possible : repli
  initial hors réserve; si YuNet explicitement désactivé, recheck Haar
  possible, sans garantie multi-visage. Pas de Haar pendant récupération
  KCF ni réserve. Détections globales et locales utilisent même validation;
  exception globale traitée par invalidation stream, nouvelle image
  réessayée sans désactiver définitivement YuNet.

**Limites** : association géométrique, pas identification. Croisement ou
remplacement d'une personne dans la même zone entre deux vérifications
peut encore tromper KCF/YuNet. Une occlusion détectée n'est pas une
autorisation de mouvement : seule une nouvelle mesure validée peut
produire une pose. Le recheck global peut augmenter le temps CPU et
l'âge des images; mesurer sur Orin. Pas de mémoire de visage enregistrée.

## Diagnostics

association_checks, association_ambiguities, loss_association_ambiguous,
multi_face_detector_frames (rechecks/acquisitions globaux avec >1
candidat valide), last_global_candidates (dernière détection globale
valide, pas un nombre continu de personnes), target_hold_pending,
target_hold_starts/waits/expirations/reacquisitions.
`faces_detected` du message garde sa sémantique historique : nombre brut
sur image détecteur avec cible suivie/candidate, sinon zéro en SEARCH,
ou 1 en KCF seul. Ce n'est pas un compteur exhaustif en continu.
Les compteurs de récupération locale restent distincts du résultat final
d'une vérification globale qui peut encore mettre fin à la session.

## Validation

Tests C++ autonomes : 48 frame contract, 66 motion, 41 association
(155 contrôles, UBSan OK); syntaxe du probe Python OK. Compilation
complète ROS/OpenCV et validation réelle requises.

```bash
cd ~/qbo_ws/src
git switch feat/vision-tracking-reliability
git pull --ff-only
cd ~/qbo_ws
colcon build --symlink-install --packages-select qbo_vision --allow-overriding qbo_vision
source install/setup.bash
cd build/qbo_vision
ctest --output-on-failure -R '^test_face_(frame_contract|track_motion|target_association)$'
```

Refaire les 11 vérifications ROS isolées (phase 2A.1).
Caméra overlay et tracker réel comme phase 2A.2B, sans follower.
1. Refaire A1 à 1,20 m face caméra, A2/A3 et déplacement (expect-stable),
   puis mur LEGO (expect-empty).
2. Faire commencer le suivi d'une personne; seconde personne entre sur
   côté, plus proche mais sans recouvrement. Les deux restent visibles.
   `python3 ~/qbo_ws/src/qbo_vision/tools/face_motion_ros_probe.py --expect-stable --require-multiple --seconds 20`.
   Attendu : une session et plusieurs détections, aucune erreur.
3. Cible sort ou masque son visage, seconde personne reste hors zone.
   Tester occultation courte puis absence >600 ms, observer le retour
   SEARCH et une nouvelle session. Vérifier visuellement aucune bascule
   immédiate vers la seconde personne pendant la réserve. Pour un départ
   définitif après suivi initial, `--expect-tracks 2 --seconds 20`.
4. Croisement lent de deux personnes, en observant l'absence de pose
   ancienne quand association ambiguë. Un nouvel ID est acceptable,
   ne pas conclure à l'identité à partir de la seule géométrie.
5. Contrôler perte/reprise caméra et diag avant/après chaque exercice.
   Les probes ne conservent aucune image, aucune identité ni position
   personnelle, uniquement des agrégats. Les cas de croisement nécessitent
   aussi une observation humaine (le probe ne sait pas qui est suivi).

## Résultats réels 2A.3 — 23 décembre 2026

| Exercice | IDs | Âge médian / max ms | Intervalle max ms | Résultat |
|---|---:|---|---:|---|
| A/B (nouveau probe, non strict) | 6 | 55,349 / 92,020 | 436,017 | contrat PASS, stabilité non validée |
| C (deux visages) | 7 | 58,680 / 115,815 | 300,007 | FAIL strict |
| D (occultation) | 4 | 56,513 / 85,064 | 132,017 | PASS contrat |
| E (changement interlocuteur) | 3 | 57,025 / 94,121 | 332,013 | FAIL (2 attendu) |
| F (LEGO sans visage) | 0 | 56,489 / 64,224 | — | PASS (594 SEARCH) |

Premier résultat A/B fourni (11 IDs, sans compteurs nouveaux) identique
au résultat 2A.2, exclu de la comparaison. Tous les probes nouveaux :
aucune erreur de contrat, aucun changement direct d'ID observé ni
nouvelle session sans SEARCH observé. C : 41 observations avec plusieurs
détections; aucun changement d'identité réel ne peut être déduit des IDs.
Viewer actif. Pas de diagnostics isolés C et D.

Diagnostic final cumulé : 15471 images reçues/acceptées, 0 rejet;
10 timeouts; 59 sessions/59 pertes (28 KCF update, 23 recheck,
8 stream, 0 ambiguïté). 1002 rechecks/23 misses, 331 KCF refreshes;
94 échecs KCF + 1 géométrie, 82 tentatives/67 succès (81,71 %),
15 échecs, 13 non autorisées. 54 détections globales multi-visage;
51 réservations, 32 expirations, 18 réacquisitions (une autre fin
possible par reset stream). Les sorties volontaires sont incluses.
L'augmentation des misses et timeouts n'est pas attribuable avec
certitude au global ou au viewer (conditions et durées différentes).
Association partiellement validée, continuité non validée.
Suite : [2A.3B — confirmation hybride et mesures](audit_vision_phase2a3b.md).
