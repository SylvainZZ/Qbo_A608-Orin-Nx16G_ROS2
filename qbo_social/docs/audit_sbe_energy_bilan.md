# Bilan de l'audit SBE et autonomie énergétique

**Période : 29–30 décembre 2026.** Branche
`feat/sbe-energy-reliability`, base HA validée `6ba0d77`.
Dernier code d'exploitation qualifié en réel : `9e93251`.
Plateforme Qbo : A608 / Jetson Orin NX 16 Go, Ubuntu 22.04,
JetPack 6.1, ROS 2 Humble.

## Résultat et architecture retenue

Premier SBE énergétique autonome en décision, sur robot immobilisé.
Les composants historiques restent dans le dépôt ; le lancement
énergétique n'instancie que les fonctions strictement nécessaires.

- Event Adapter : acquisition diagnostique unique, normalisation et
  admission bornée des paroles adressées.
- World Model : état courant qualifié, provenance, fraîcheur et mémoire
  énergétique persistante locale ; jamais de substitution par l'historique.
- System Mode Manager : décideur énergétique, priorités et temporisations ;
  sépare observation, manque, contradiction, déclaration et décision.
- Behavior Engine : proposition/explication, démarrage des profils
  autorisés, dialogue contextualisé et suivi des demandes de recharge.
- Action Executor : frontière d'exécution restreinte ; appels de profil
  autorisés une seule fois, TTS et interprétation AIML par contrat typé.
  Les intentions génériques exécutables ne sont pas publiées.
- Bringup Manager : exécute les profils ; admission par boot, ordre et
  vérification fonctionnelle des dépendances ; STOP manuel prioritaire.
  Interface web indépendante, reprise en main manuelle conservée.

Ordre de démarrage autorisé sur cette installation :
MINIMAL → VOICE_OUTPUT → VOICE_INPUT → CONVERSATION_ENGINE.
VISION non activé ; NAVIGATION désactivé. Les autres fonctions
historiques, HA et l'automatisation électrique ne sont pas réactivées.

## Qualification par phase

| Phase | Preuve |
|---|---|
| A | Référence réelle QBoard3/A608/Bringup sur batterie ; diagnostics et graphe passifs. |
| B1/B2 | Acquisition normalisée, valeurs absentes/null, validité et expiration ; récupération réelle après perte d'adaptateur. |
| B3 | SQLite persistant, deux sessions réelles, absence de données inventées, réouverture et conservation. |
| C1/D1 | Rejeux des états, stabilité réelle 300 s en NORMAL sur MINIMAL ; aucune intention exécutable. |
| D2/D3 | Chaîne installée et autorisation unique de démarrage MINIMAL ; STOP manuel respecté. |
| D4/D5 | Démarrage autonome réel après boot, MINIMAL puis VOICE_OUTPUT ; test TTS confirmé par opérateur. |
| D6.1/D6.2 | Contrat AIML typé et démarrage autonome des quatre profils, disponibilité fonctionnelle distincte de RUNNING. |
| D6.3/D6.4 | Questions-réponses réelles, adresse Qbo, fenêtre contextualisée, garde TTS, expiration, SQLite local et corrélations. |
| D6.4bis | Lectures énergétiques qualifiées et rapport de dialogue ; preuve de fenêtre silencieuse sans écriture de paroles ambiantes. |
| D6.5 | Deux essais réels PASS (60 s et 300 s), WARN logiciel temporaire, demande, délai, annulation par déclaration extérieure, mémoire et restauration. |

Les comptes rendus détaillés A à D6.5 sont dans ce répertoire ;
[phase D6.5](audit_sbe_energy_phase_d6_5.md),
[architecture du dialogue](architecture_dialogue_d6.md) et
[commandes terminal](COMMANDES_TERMINAL.md).

## Politique et données

- QBoard3 LiFePO4 13,2 V / 10 Ah nominal ; seuils déclarés de référence
  de l'installation WARN 12,2 V, ERROR 11,5 V. Aucun seuil matériel,
  firmware, filtre ou protection modifié. Relèvement WARN logiciel
  réservé à un essai borné explicite ; seuil critique fixe.
- Les états NORMAL, LOW_BATTERY, CRITICAL, ENERGY_SAVING,
  CHARGING, EXTERNAL_POWER et INSUFFICIENT_INFORMATION découlent
  de diagnostics qualifiés ; charge externe déclarée ≠ courant mesuré.
- Le VDD_IN A608 désigne la puissance partielle Jetson, pas celle du robot.
  Mesures réelles au repos MINIMAL autour de 6,8–6,9 W ; elles ne
  permettent pas une estimation d'autonomie.
- Suivi de recharge : demande explicite 60..900 s, minimum de rappel
  60 s annoncé si demandé plus court ; défaut 120 s sans réponse,
  300 s pour refus/délai non chiffré. Quatre tentatives maximum par
  épisode ; criticité indépendante et prioritaire.
- Mémoire énergie et dialogue distinctes (SQLite local, 90 jours),
  horodatées et reliées. Paroles admises et demandes TTS seulement,
  pas d'audio brut ni de journalisation de transcriptions ambiantes.
  Les rapports de texte nécessitent une demande explicite.

## Non-régression de clôture — hors robot (30 décembre 2026)

Sources du dernier commit vérifiées par empreintes Git des blobs.
Les anciennes doublures de service AIML/Whisper ont été actualisées
pour DialogueTurn et ParameterDescriptor ; tests du nouveau service
corrélé (60/300 s), disponibilité/refus et confidentialité des logs.
Aucun changement du code d'exploitation dans cette préparation.

| Suite | Résultat |
|---|---|
| SBE | 184/184 |
| Driver (AIML, ASR, TTS, Orin, provenance, contrats) | 521 PASS / 533 cas, 12 SKIP (ROS/FAISS/diagnostic_updater absents ici) |
| Bringup pur (boot, processus, verrou, readiness) | 34/34 ; tests avec types ROS à relancer sur Qbo |
| Interface Python | 105/105 |
| Interface JS (DOM/HTTP simulés) | 21/21 |
| C++ politique batterie | 22/22 vérifications isolées |
| Provenance AIML | PASS, banque de 688 entrées, empreinte inchangée |

Pas de ROS réel, Jetson, audio physique ou build colcon dans
l'environnement de développement. Les cas ROS/FAISS ignorés ne sont
pas annoncés comme réussis. Les tests de politique critique/rappel
à échéance restent simulés, sans stress matériel.

## Confidentialité et livraison

Comparaison de la branche avec la base : pas d'ajout de base SQLite,
audio, logs d'essai, clés, token ou configuration de domicile ; contrôle
des chemins versionnés et recherche ciblée de secrets dans les fichiers
modifiés. Ce contrôle n'est pas un audit exhaustif de l'historique.
Les anciens identifiants de qualification et mentions personnelles
non nécessaires dans trois documents de travail ont été retirés de la
version courante, sans réécriture Git.
Les chemins des mémoires privées sont ignorés (.gitignore SQLite).
Conserver les exports et détails de dialogue hors GitHub.

## Dernière validation sur Qbo (avant fusion)

Qbo immobilisé, chargeur branché, quatre profils fonctionnels.
Ne pas lui parler pendant la fenêtre silencieuse de 60 s.

```bash
cd ~/qbo_ws/src
git pull --ff-only
source ~/qbo_ws/install/setup.bash
bash qbo_social/scripts/audit_sbe_final_check.sh
```

Le script exécute les rejeux source ciblés, le service AIML sur texte
synthétique et le contrôle runtime installé, puis lit les seuils
et paramètres de test/confidentialité. Aucun redémarrage, commande
de profil, demande électrique, relèvement de seuil, test TTS ou
abonnement aux transcriptions. Il s'arrête sur la première erreur ;
un PASS n'établit pas à lui seul l'inhibition physique. Le document
et les tests de clôture seuls ne nécessitent pas de reconstruction.

**Première clôture sur Qbo, le 30 décembre à 06:08:52 UTC
(`f404c83`) :** services actifs, sources propres, SBE 184/184 PASS ;
Bringup 71/73, deux erreurs de doublure dans
`test_manager_process_policy`. Les deux appels de refus tentaient
de remplir le champ ROS `profile_state` (int32) avec le Mock non
configuré de `get_state()`. Les états ERROR après échec et RUNNING
après START manuel sont désormais explicitement simulés et vérifiés.
Les tests vérifient également l'absence de nouvelle tentative ou
d'arrêt. Le défaut a été reproduit hors robot avec une doublure
stricte du champ int32 ; aucune modification du manager ni du
code d'exploitation. La première exécution est FAIL ; les étapes
suivantes n'ont pas été exécutées.

### Résultat final sur Qbo — PASS (30 décembre 2026)

Contrôle intégral relancé sur `05de0c8`, validé par l'opérateur.
Contrat AIML à 06:24:05 UTC ; observation runtime à 06:24:08 UTC.
Sources suivies propres (sous-modules exclus), aucun chemin
non suivi et non ignoré. Les trois services systemd
`qbo_social_energy`, `qbo_bringup` et `qbo_interface` sont actifs
avant et après le contrôle.

| Contrôle | Résultat sur Qbo |
|---|---|
| SBE, rejeu source | 184/184 |
| Bringup, processus et politique, interfaces ROS réelles dans les fixtures | 73/73 |
| Driver, provenance AIML, contrat et ASR | 49/49 |
| Interface, verrou des profils (fixtures) | 11/11 |
| Total tests source ciblés | 317/317 |
| Service AIML réel, textes synthétiques | 24/24 (classes, délais 60/300 s, corrélation, intention) |
| Route Whisper, disponibilité et confidentialité | PASS |
| Fenêtre d'observation calme, 60 s | PASS |

Les 122 décisions et 122 sorties comportementales sont NORMAL ;
245 observations du dialogue sont IDLE. Les quatre profils attendus
sont disponibles ; les trois profils vocaux/dialogue sont READY
sur les 122 échantillons de décision. Aucun avertissement, parole
imprévue, demande de bootstrap, demande de recharge ou intention
générique exécutable. Le mode NORMAL constaté ne constitue pas
une confirmation physique de charge ou de branchement.

Mémoire de dialogue : aucun nouvel événement, file vide, zéro perte,
rétention configurée 90 jours. Mémoire énergétique : écriture active,
session inchangée et lisible sur disque, 192 échantillons dont 185
valides pour la puissance Jetson, zéro échantillon inventé, zéro
échantillon stale/null et zéro perte déclarée par le writer.
La puissance observée sur l'ensemble de cette session (incluant
les transitions de profils) varie de 7,1 à 14,1 W ; moyenne des
échantillons 8,72 W, non pondérée en temps. Ce n'est ni la consommation
totale du robot ni une estimation d'autonomie.

**Limite d'horodatage relevée :** le résumé de cette session
contient `started_utc_ns=51179787904` (environ 51 s après l'époque
Unix 1970), incohérent avec la date de qualification. Le writer
utilise l'horloge système UTC au démarrage ; un démarrage avant
synchronisation est une hypothèse à vérifier, pas une cause prouvée.
Le PASS confirme la persistance et la progression des écritures,
pas l'intégrité chronologique de toute la session. Vérifier la
synchronisation au démarrage et le traitement des premières
mesures/session non datables avant toute exploitation quantitative
de l'historique (tri, rétention, durée/Wh). Aucun horodatage ni
historique privé modifié pour la clôture.

Vérifications finales sur les paramètres effectifs :
WARN 12,2 V, ERROR 11,5 V, tests d'annonce et de dialogue désactivés,
`log_transcripts=false`, `block_on_call=true` ; tous PASS.
Les vrais échanges vocaux et la mémoire corrélée restent qualifiés
par D6.3–D6.5 et non par les 24 textes synthétiques du dernier test.
Pas de batterie faible naturelle provoquée, de rappel réel à
échéance, de courant de charge mesuré ni de preuve d'inhibition
physique par ce contrôle.

**Statut :** audit SBE clôturé le 30 décembre 2026 après PASS global
et validation explicite de l'opérateur. Le code d'exploitation
qualifié reste celui de `9e93251` ; le présent bilan constitue
une mise à jour documentaire après `05de0c8`. Fusion fast-forward
sur main validée par l'opérateur, branche de travail conservée.
La limite d'horodatage reste un point de suivi identifié ; aucun
changement de comportement supplémentaire dans cette clôture.

## Suite (hors périmètre de cet audit)

- Mesure QBoard3 bidirectionnelle en courant, intégration Wh et
  caractérisation par profils, SOC/autonomie seulement si qualifiés.
- Qualification acoustique Whisper et correction naturelle du délai
  dans un échange ; ne jamais déduire une durée d'une transcription
  ambiguë.
- Décisions d'économie par profils sans perdre protections et
  supervision, expérimentation distincte avec validation utilisateur.
- Lectures Home Assistant qualifiées (heure, énergie, solaire,
  alimentation) optionnelles, sans dépendance de la surveillance locale.
- Aucun déplacement, navigation ou recharge automatique, commande
  réelle HA ou arrêt autonome du système dans cette livraison.
