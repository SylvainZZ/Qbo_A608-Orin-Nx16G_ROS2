# QBoard2 — Phase 2A : couche série V2/V3
22 décembre 2026 — branche feat/qboard2-audit, base 2d067d2.
RC1 validée physiquement (voir audit_qboard2_phase1.md).
Aucun nouveau flash, ni modification du SBE, des venv, des contrôleurs
métier ou chaînes diagnostiques empreintées AIML.

## Contrat et décisions

- Négociation initiale à partir de GET_VERSION 0x40 : tête ID 1,
  versions 2 et 3 uniquement, version inconnue refusée. Le manager
  vérifie l'ID reçu, non sa variable id initialisée à zéro. Un
  contrôleur d'une carte non détectée n'est pas chargé. Les ports
  désactivés ne sont plus ouverts (le profil tête ne touche pas
  QBoard1). Version connue pour la durée de vie du driver ; pas de
  reconnexion automatique ni changement de firmware à chaud.
- V2 : maintien des commandes historiques, dont retour 55 de zéro
  ou un octet (octet V2 non initialisé volontairement ignoré).
  Timeout des tests LED V2 au moins 4 s car bloquants 3,2 s.
  V3 : rejet local des demandes 4B sans trafic ; contrôleur audio
  historique non chargé même si demandé par la configuration.
  0x56 disponible seulement en V3, niveau 0..4, armement par 53,
  44 masque 20 bits aligné en haut, 45 couleurs 0..7.
- Retour V3 0x58 (19 octets, schéma 1) strictement décodé :
  flags, masques BE, compteurs LE, âge du niveau, cohérence
  armement, test et watchdog. Une réponse invalide ne modifie
  pas les données appelant. État demandé n'est pas preuve optique.
- readHeadStatus : verrou non bloquant pour télémétrie ; une
  transaction fraîche alimente cache partagé. cachedHeadStatus :
  lecture sans I/O, âge monotone demandé explicitement, cache
  invalidé sur échec de lecture ou transaction de commande tête.
  Aucun traitement métier ni publication à 25 Hz dans ce lot.
- Lecture tête bornée à 46 octets et délai total (pas par octet),
  100 ms maximum en V3 une fois négociée ; checksum et échappement
  stricts, NACK distinct, mutex RAII et exception série capturée.
  Attente mutex V3 ≤100 ms (donc attente + lecture peuvent atteindre
  200 ms). Pas de garantie temps réel : l'écriture passe encore
  par CerealPort, et le protocole n'a pas de numéro de séquence,
  un ACK très tardif de même commande peut être ambigu. Pas de
  retry automatique d'une écriture.
- Les codes négatifs restent des échecs : -2 absence carte,
  -3 verrou occupé, -4 sérialisation, -5 écriture, -6 lecture/
  timeout/trame, -7 format réponse, -8 non supporté, -9 argument
  invalide, -10 status invalide, -11 NACK explicite.
- Mutex std::timed_mutex (RAII) conservant la distinction base/tête ;
  verrouillage de GET_VERSION après détection ; les autres échanges
  base restent sur leur chemin existant et doivent être retestés
  en non-régression. Décodeur CComando : suppression des lectures
  non alignées de h/f/l ; base Jetson little-endian inchangée.
- Le diagnostic Arduqbo Status conserve ses clés historiques ;
  ajout capacité V3/audio V2, statut de lecture, âge hôte, nez,
  masque actif décimal, animation, compteur watchdog/rejets.
  Une lecture V3 non disponible déclenche WARN si état de startup
  OK. Les clés conditionnelles d'état ne contiennent jamais de
  valeur inventée. La seconde étape traitera les diagnostics
  métier et reconnaissance AIML des nouveaux messages ; vérification
  du référentiel actuel : fichiers modifiés non empreintés dans
  les registres diagnostics intents/dynamic.
  L'âge hôte du snapshot n'est pas l'âge du niveau mesuré sur AVR.

## Validation locale
Test C++ test_head_status : version, schéma, masques, cohérence,
âge monotone, invalidation, framing, NACK, contrats 56/58. Compilation
native C++ de la couche série et de qbo_head_probe. Probe V3 exécuté
sur pseudo-terminal Linux face au véritable HeadCore/Protocol RC1
compilés sur hôte : PASS, incluant animation et watchdog. Ce n'est
pas un test ROS2 ni une preuve de timing physique. Emulation V2 sur
pseudo-terminal : lecture 4B, commande nez et ancien ACK 55 à un
octet OK ; demandes numériques refusées sans émission. Cinq tests
de régression du dépôt compilés et exécutés localement : tous OK
(Dynamixel feedback/guard, snapshot, base guard, odométrie).
Warnings historiques
CerealPort non corrigés ici. L'hôte ne dispose pas de ROS2 Humble.
Tests Jetson et régression CTest requis avant merge.

## Banc sur Jetson

Robot sur socle, moteurs base désactivés. Vérifier ports libres.
Après git pull --ff-only et compilation du seul qbo_arduqbo :

```bash
cd ~/qbo_ws/build/qbo_arduqbo
ctest --output-on-failure -R 'test_head_status|test_sensor_snapshot|test_base_command_guard|test_odometry_velocity|test_dynamixel_feedback|test_dynamixel_command_guard'
source ~/qbo_ws/install/setup.bash
ros2 node list
fuser /dev/ttyQboard2 /dev/ttyDmx
ros2 run qbo_arduqbo qbo_head_probe /dev/ttyQboard2
ros2 run qbo_arduqbo qbo_head_probe /dev/ttyQboard2 --exercise
```

Pas de node ROS créé par qbo_head_probe : ros2 run sert seulement à
lancer l'exécutable. Le premier essai est en lecture ; le second teste
les commandes visuelles, cache, NACK, watchdog et autotests ; extinction
best effort en sortie. Ne jamais lancer en parallèle du manager ou
du probe Python. Le lancement sur V2 en lecture seule identifie la
carte mais n'émet aucune commande visuelle.

Puis, une fois probe terminé :

```bash
ros2 run qbo_arduqbo qbo_arduqbo --ros-args \
  --params-file ~/qbo_ws/src/qbo_arduqbo/config/qboards_head_v3_bench.yaml
```

Profil de lecture seul, toutes les fonctions métier désactivées.
Observer ID 1 / Version 3, port1 ignoré, état fresh, code retour 1,
absence de tout contrôleur audio. Terminal 2 :
```bash
ros2 topic echo /diagnostics --once
timeout 8s ros2 topic hz /diagnostics
```

Phase 2B ultérieure : états confirmés côté nose/mouth, arbitrage,
ACK vs test terminé, diagnostics métiers, sources AIML et services.
Phase 2C séparée : enveloppe TTS, cadence, lissage et synchronisation.


## Validation réelle sur Qbo — 22 décembre 2026

- CTest fonctionnel : 6/6 PASS sur Jetson Humble.
- Probe C++ : ID 1, V3, puis PASS status, cache, mask, nose, NACK,
  animation, watchdog, asynchronous tests. Après exercice : 78 acceptées,
  1 rejet et 1 watchdog déclenchés volontairement.
- Manager isolé : QBoard1 non ouverte, QBoard2 détectée, aucun contrôleur
  métier chargé, diagnostic OK à 1 Hz, échantillon frais (âge 0 ms).
- Flake8, uncrustify (43 fichiers) et xmllint (ordre des éléments de
  package.xml) restent non conformes dans la suite complète ; dette
  distincte des six tests fonctionnels, non traitée ici.
- Phase 2A validée, poursuite sur la même branche en phase 2B.
