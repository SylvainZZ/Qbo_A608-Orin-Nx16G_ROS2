# Vision — phase 4 : reconnaissance nominale et mouvement (checkpoint)

24 décembre 2026 — branche feat/vision-recognition-reliability.
**Fusion de consolidation, phase non finalisée.** Le périmètre est
qbo_vision uniquement. Le SBE, AIML, Whisper, leurs environnements,
la RealSense, les firmwares, la résolution caméra, la calibration,
les modèles ONNX, qbo_msgs et les données biométriques privées
n'ont pas été modifiés dans cette phase.

## Acquis et consolidation

- Phases 3B.1 à 3B.4 : entrée synchronisée au timestamp exact, contrôle
  d'âge, exclusion KCF seul, SFace, comparaison et état temporel.
  L'extraction réelle en audit a produit 938 embeddings exploitables,
  sans erreur d'inférence, crop/embedding invalide ou extraction
  périmée ; cadence ≈ 2,46 Hz, traitement moyen 29,503 ms, P95
  33,419 ms, âge source moyen 117,098 ms (objectif provisoire 100 ms
  non atteint). Les 938 extractions ne prouvent pas la stabilité
  biométrique, car elles étaient en embedding_audit_only.
- Phase 3B.3 : banc agrégé hors ligne sur 2 identités et 30 signatures ;
  politique max par personne / seuil 0,45 / marge 0,10 : 26/30
  corrects, 4 abstentions, 0 erreur, 0/30 pseudo-inconnus acceptés.
  Petite base, pas de validation sur véritables inconnus.
- Qbo : sources/install des quatre YAML cohérents, overlay usb_cam
  corrigé sélectionné, compilation qbo_vision réussie.
- Commit 1b33228 : lancement autonome nominal réutilisant la caméra
  calibrée ; tracker actif, deux audit flags false ; follower optionnel,
  profil fluidity candidate, tête/base/scan désactivés. Trois nodes et
  interfaces image/observation/résultat vérifiés sur Qbo. Le bringup
  historique reste distinct ; SBE non lancé lors des essais.
- Commit 035a149 : min_face_size_px paramétrable en YAML au démarrage,
  défaut 80, lecture seule en exécution, plage de configuration 40–640.
  Ajout de Small face rejections et Low quality rejections. Compilation
  et chargement du paramètre vérifiés sur Qbo. Aucune modification du
  seuil biométrique, marge, confirmations, base ou cadence.

## Validation réelle nominale statique (4.2)

Mode nominal, SFace chargé, base privée prête (2 identités/30 embeddings,
aucun nom ou vecteur dans ce compte rendu). Une personne préalablement
enregistrée, Qbo immobile :

- Deux résultats unknown puis confirmation à la troisième publication,
  0,800 s entre timestamps source de la première comparaison publiée
  et de la confirmation (pas une latence de bout en bout).
- 35 résultats positifs tous corrects, même face_id, aucun nom erroné
  observé ; durée entre première/dernière reconnaissance 14,33 s,
  cadence ≈ 2,37 Hz.
- Similarité min 0,620 / moyenne 0,796 / max 0,825.
- Révocation à la perte : known=false, unknown, similarité nulle,
  header nul, face_id de la session précédente.
- Cette validation concerne une personne connue en situation statique,
  pas un taux général de reconnaissance.

## Essais en mouvement (4.3) et interruptions

Robot immobile, personne en mouvement, sans Follower ni SBE.

- Premier essai latéral : 15 résultats positifs corrects, même face_id,
  similarité 0,762–0,823 (moyenne 0,789), confirmation 0,836 s,
  cadence 2,28 Hz, mais seulement 6,97 s entre première/dernière
  publication ordinaire alors que l'opérateur indique être resté
  visible environ 20 s.
- Répétition : commande time timeout 30s terminée en 30,234 s,
  code 124 normal. 9 résultats positifs sur une première session,
  révocation, nouvelle session et trois résultats unknown dont deux
  séparés de 14,37 s sans résultat. La commande n'impose pas une
  publication continue. Le changement de session montre aussi une
  perte/reprise du suivi.
- Diagnostics ciblés : entre T+4 et T+25, 52 paires acceptées
  supplémentaires, 0 extraction éligible, 0 nouvelle inférence,
  0 rejet de paire. Tracker majoritairement TRACKING et flux présent.
  La taille minimale 80 px était auparavant codée en dur avant
  extraction. Les nouveaux compteurs ont rendu la cause mesurable.

### Paramètre de taille et comparaison des seuils

Variations des compteurs entre premier et dernier relevé (pas leur total
depuis le démarrage) :

| Indicateur | 80 px | 60 px |
| --- | ---: | ---: |
| Paires acceptées | 61 | 54 |
| Refus de taille | 60 | 54 |
| Refus de qualité | 0 | 0 |
| Extractions éligibles | 1 | 0 |
| Embeddings exploitables | 1 | 0 |
| Erreurs d'inférence | 0 | 0 |

La cause du blocage de l'extraction lors de ces essais est confirmée :
critère de taille insuffisante. Les deux essais n'ont pas des tailles
faciales ni une géométrie d'observation strictement comparables. Le
seuil 60 px ne constitue pas un réglage qualifié et ne résout pas
à lui seul le problème. Des pertes de suivi restent distinctes.
Le YAML versionné conserve 80 px ; 60 px n'est qu'un essai local
réversible. 50 px a été envisagé, jamais testé.

### Géométrie réelle et défaut de mesure

L'opérateur est debout, Qbo est au sol ; les repères mesurés au mètre
sont des distances horizontales au sol, pas la distance au visage.
Le Tracker utilise fx*h_reference/hauteur_px, fx ≈ 462,30622 px,
h_reference=0,21 m. La taille est max(largeur, hauteur). Pour un visage
plus haut que large, 80/60 px correspondent théoriquement à ~1,21/1,62 m
de distance estimée. Cette estimation n'est pas une mesure indépendante
de distance optique ou au sol : pose caméra et visage, inclinaison,
taille réelle et cadrage influencent les valeurs.

Un premier affichage AWK était erroné à cause de la locale française
(conversions décimales et comparaisons, distance affichée 1 ou 0 m,
qualité 0). Ne pas exploiter ces champs ni les verdicts de seuil issus
de cette trace. Forcer LC_ALL=C sur les deux commandes de la pipeline
et convertir explicitement en nombres, ou lire les valeurs ROS brutes.

Mesure corrigée : 34 observations YuNet, face_id constant, hauteur
~60,1 à 100,5 px, qualité arrondie 1,000, distance publiée ~1,62 à
0,97 m. Cohérence interne avec le modèle monoculaire ; 34/34 passent
le critère de taille 60, 15/34 passent 80. Cela ne démontre ni
l'extraction effective ni l'identification pour ces observations.
L'évolution de la taille à posture supposée constante reste à clarifier.

### Derniers essais, point d'arrêt

À 1 m au sol, seuil 60 px : une exécution de topic echo de 30,207 s
n'a reçu aucun résultat. La répétition (30,219 s) a reçu deux
résultats unknown à ~1,590 et 1,604 m estimés, qualité YuNet élevée,
espacés de 0,400 s. Aucune identité confirmée dans ces relevés.
Les hauteurs déduites du modèle (~61,1 et 60,5 px) sont proches
de la limite ; le seuil est un suspect mais la cause exacte de ce
dernier essai n'a pas été confirmée par diagnostic simultané.
Les résultats unknown à score nul ne montrent pas si la comparaison
était suffisamment discriminante.

Un avertissement Camera calibration unavailable or mismatched
est apparu au lancement, environ 114 ms après activation du tracker.
Les résultats obtenus bien plus tard démontrent que des observations
valides ont ensuite été traitées ; possible transitoire de démarrage,
non établi comme cause de l'interruption. Vérifier le CameraInfo et
les dimensions si l'avertissement persiste. Pas de nouvelle calibration.

**Décision : pause de ce chantier.** Pas de qualification de
reconnaissance en mouvement, Pan & Tilt + reconnaissance, rotation
base, réacquisition biométrique, véritable inconnu, enrôlement réel
version actuelle ou intégration SBE. Pas de diminution supplémentaire
des seuils ni de nouvelle campagne avant reprise.

## Reprise minimale

1. Vérifier branche/install et le lancement autonome nominal sans
   Follower, SBE ni mouvements ; confirmer modèle/base et présence
   de données, pas uniquement la topologie ROS.
2. À la position réelle d'utilisation, mesurer taille/cadrage (image
   debug si besoin) et les variations des compteurs de refus/éligibilité
   en même temps que les résultats. Identifier si le blocage est
   géométrique ou biométrique avant de modifier un seuil. Ne pas
   engager une campagne sans identité confirmée au point de départ.
3. Valider 60 px ou une autre valeur avec des essais comparables
   connus et inconnus consentants, erreurs/abstentions et révocation,
   puis le déplacement latéral et la réacquisition devant Qbo immobile.
4. Passage au Pan & Tilt seulement avec le profil 2B.4C qualifié et
   limites driver correspondantes, base physiquement immobilisée,
   autorisation explicite. Rotation base ensuite dans un environnement
   dégagé, sécurité vérifiée. Aucune fusion n'est une autorisation
   d'activer des mouvements.
5. Intégrer le SBE après validation Vision. FaceAdapter a encore un
   seuil 0,60, ignore les unknown et maintient son cache ; WorldModel/
   BehaviorEngine maintiennent aussi un contexte. Traiter les révocations
   et séparer identité active de mémoire sociale. Consolider le bringup
   sans dupliquer les launch ; aucun changement SBE dans ce checkpoint.
6. Rangement final : conserver le code nominal et les tests automatisés,
   regrouper les profils/outils d'audit, retirer uniquement les
   éléments confirmés obsolètes. Ne pas effacer les audits ni les
   données privées. Actualiser le guide selon l'état final.

Les tests automatisés antérieurs n'ont pas été rejoués dans cette phase
pour le nouveau paramètre ; compilation et essais décrits sur Qbo
sont les seules validations nouvelles revendiquées.
