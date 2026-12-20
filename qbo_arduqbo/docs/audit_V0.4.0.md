# Qbo — Fiche d'audit qbo_arduqbo V0.4.0

Date : 20 décembre 2026. **Clôture fonctionnelle de l'étape bas niveau pour les scénarios testés, avec réserves.** Cette version consolide la validation de la base (audit V0.3.0) et la qualification des Dynamixel (PR #6). Il ne s'agit pas du rapport global V1.0.0, ni d'une qualification de sécurité ou de navigation autonome.

## Références et périmètre

- ROS 2 Humble, Ubuntu 22.04.5, Jetson Orin NX 16 Go / A608, JetPack 6.1 / L4T 36.4.0. `qbo_arduqbo` 0.1.4, deux exécutables : `qbo_arduqbo` et `qbo_dynamixel`.
- QBoard1 ATmega1280 V5.0.0, QBoard2 ID 1 version 2, QBoard3 d'origine. Firmware QBoard2 non modifié. D435 débranchée pendant les relevés initiaux.
- PR #5 base, fusion `1449ec95af49f6ef1524d13873330a2e0734771b`. PR #6 Dynamixel : lot 1 `2d3699809bcb041337b4683f028069e9063f428a`, lot 2 `0404eb0a97a8859fa8a7b698ad852f086b6d762a` (code effectivement compilé/testé). Les résultats ci-dessous proviennent des retours console transmis par Sylvain, pas d'un accès direct au robot ni d'une mesure instrumentale indépendante. Le commit de documentation n'introduit pas de code exécutable.
- Port `/dev/ttyDmx`, 1 Mbit/s, protocole 1.0 ; AX-18A ID 1 PAN et ID 8 TILT. Configuration d'origine de l'essai conservée (neutres 530/520, limites -70/+70° et -30/+20°, max 2 rad/s, limite couple 800, veille 20 s). Contrat ROS et procédure : [dynamixel_setup.md](../dynamixel_setup.md).

## Synthèse de l'état bas niveau

| Bloc | Résultats acquis | Réserves |
|---|---|---|
| QBoard1 / base | Firmware V5, communications, odométrie et watchdog ROS 0,5 s ; arrêt ACK, refus obstacle et timeout testés sur socle ; essai rectiligne initial au sol cohérent (≈52 cm mesurés pour ≈52,84 cm de pose nette). | Pas de qualification navigation autonome ; parcours retour/rotation non concluant, calibration au sol et délais d'arrêt à compléter. |
| IMU | Gravité +Z corrigée, mesure immobile proche de 9,81 m/s², cadence ≈20 Hz ; inclination testée. | Orientation non fournie ; fusion ROS et vérification axes/covariances à traiter avant navigation. |
| Capteurs | Snapshot V2, Range valides/frais, topics historiques conservés. IR sol et lasers avant fonctionnels sur cibles testées ; arrière `DISABLED` en V5. | Champ libre : avant inconnu/non publié, pas une preuve d'absence d'obstacle ; SRF10 arrière instables dont I2C error ; marche arrière non qualifiée, couvertures et conditions de mouvement à traiter. |
| Batterie / LCD / expression | Communication et diagnostic batterie, modes M1/M4, extinction rétroéclairage batterie, commandes LCD/nez/bouche vérifiés. | Seuils et pannes non exhaustivement testés ; animation bouche sur parole à traiter avec TTS ; microphones historiques remplacés par ReSpeaker. |
| Dynamixel | Correctifs lots 1/2, essais statiques et petits mouvements PAN/TILT, verrou manuel et remise en veille. | Réserves électriques, TF globales, commandes en suivi continu et cas de panne détaillés ci-dessous. |

## Lot 1 — Retours d'état et diagnostics

Avant : ancienne position republiée avec timestamp courant, vitesse/effort à zéro, état logiciel du couple, lecture des registres insuffisamment validée, alertes masquées au repos, estimation de puissance sans mesure de courant.

Après : lecture indépendante et bornée de chaque registre ; lecture vitesse AX ; invalidation des publications position/TF si mesure manquante, vitesse vide si indisponible, effort vide. Mode articulaire, limite réelle/configurée et couple physique/logiciel distingués ; charge relative, puissance indisponible ; alertes et communication visibles même en veille.

Validation matérielle : joint_states 15,150 Hz environ (intervalles 52–80 ms sur le relevé lot 1, σ ≈2,16 ms sur 97 échantillons), deux positions/retours vitesse valides, mode AX joint, aucune erreur de registre observée, limite couple 800, états de couple cohérents. Températures 32–33 °C ; tension interne 9,1 V PAN, 9,2 V TILT. TF statiques `base_link → base_pan_link` = (0,045, 0, 0,350 m) et rotation Z, `base_pan_link → head_tilt_link` translation nulle et rotation Y ; tilt proche de -0,59 à -0,88°. Messages initiaux tf2_echo résolus dès réception ; pas de qualification géométrique indépendante.

## Lot 2 — Commandes et couple

Correctifs : validation complète de JointState, limites en ticks à partir de l'intersection logiciel/matériel, vitesse AX non nulle (0 en registre signifie vitesse maximale), écriture vitesse puis position puis torque enable si requis. Lecture/contrôle de la limite et du couple ; pas de réécriture systématique de Torque_Limit. Défaut d'écriture verrouillé, désactivation tentée et relue. Initialisation mode avant retours d'état, démarrage sans réveil si couple désactivé. Veille commune sur commande acceptée (horloge monotone) et verrou manuel jusqu'à réactivation explicite dans le même processus. Les verrous sont perdus au redémarrage ; pas un mécanisme d'arrêt d'urgence certifié. Aucun changement de paramètres YAML au lot 2. Les modifications dynamiques individuelles des limites/neutre/couple exigent couple désactivé ; le fonctionnement dynamique des paramètres n'a pas été exhaustivement retesté.

### Résultats sur Jetson

| Essai | Résultat et preuve |
|---|---|
| Lot 1 | Compilation réussie (42,2 s), CTest 4/4. Warning colcon d'overlay déjà sourcé ; pas d'erreur de compilation. |
| Lot 2 | CTest 5/5, 0 échec, 0,02 s : `test_dynamixel_feedback`, `test_dynamixel_command_guard`, `test_sensor_snapshot`, `test_base_command_guard`, `test_odometry_velocity`. |
| Initialisation | IDs 1/8 modèle 18, ready ; warning initial de position absent. Les deux couples étaient déjà inactifs et sont restés désactivés ; pas de log de transition attendu. Diagnostics OK. |
| A/B/C | Dimensions incorrectes et vitesse négative : `Rejected malformed joint command`. Vitesse nulle : utilisateur confirme aucun défaut de communication. Pas de relevé brut avant/après de chaque rejet ; ne pas assimiler à une preuve d'arrêt physique. |
| PAN positif | Consigne 0,15 rad / 0,3 rad/s, mouvement visible ; vitesses rapportées 0,139 à 0,325 rad/s, retour à zéro. Veille observée au log. Pic supérieur à la consigne d'environ 8,5 %, pas de mesure de vitesse indépendante. |
| Verrou manuel PAN | Service false accepté, commande 0,15 rad tentée, service true accepté ; utilisateur confirme essai OK. Réactivation à position courante (erreur rapportée 0, Moving False), couple physique/logiciel True, verrou manuel False, erreurs None ; TILT resté désactivé. Log de veille PAN ultérieur. Pas de capture intermédiaire du diagnostic verrou True ni de position. |
| Veille | PAN et TILT : logs `Torque disabled (inactivity)` observés. Temporisation 20 s configurée ; pas de chronométrage indépendant du délai exact. |

### Positions lues lors des quatre mouvements successifs

| Mouvement | Consigne rad | Mesure rad | Écart absolu (degrés) |
|---|---:|---:|---:|
| PAN aller | 0,15 | 0,138058275 | 0,68 |
| PAN retour | 0 | 0 | 0 |
| TILT aller | 0,10 | 0,086925574 | 0,75 |
| TILT retour | 0 | -0,005113269 | 0,29 |

Écart lu inférieur à un degré sur ces échantillons, les positions de l'autre axe restent proches de leur précédente valeur. Pas de goniomètre indépendant, relevés éventuellement après mise en veille, aucune conclusion de précision absolue, de stabilité sous charge ou de réglage PID. Des retours de vitesse TILT et PAN non commandés de ±0,0465 rad/s ont également été observés ; cause mécanique/quantification non établie. Le signe négatif en mouvement commandé n'a pas été capturé pour les deux axes ; les conversions de signe sont testées unitairement. Diagnostics après l'essai manuel : PAN 33 °C/9,1 V, TILT 33 °C/9,2 V ; cela ne détecte pas les creux transitoires.

## Registre d'anomalies — clôture fonctionnelle avec réserves

| ID | État V0.4.0 | Action résiduelle |
|---|---|---|
| ARD-006/007 | Lot 1 et 2 corrigés et testés dans les scénarios ci-dessus. | Signes de vitesse en mouvements commandés, mesures physiques indépendantes, réglages dynamiques, démarrage couple actif et pertes de bus en mouvement non exhaustivement validés. |
| DXL-01 | Électrique ouvert. Les AX-18A sont spécifiés 9–12 V, recommandé 11,1 V ; 9,1/9,2 V lus au repos. | Mesurer tension transitoire/courant et capacité thermique du régulateur QBoard2 avant utilisation prolongée/suivi continu. Pas de modification arbitraire de l'alimentation. |
| DXL-02 | Mode 1.0 testé ; paramètre protocole accepte 2.0 mais handler figé 1.0. | Clarifier/valider le paramètre lors d'une évolution justifiée ; ne pas configurer 2.0. |
| DXL-03 | TF tête cohérentes au repos, effort vide et valeurs Unavailable documentés. | Vérifier URDF, propriétaires TF, attentes des consommateurs et absence de données périmées, signe des axes et géométrie physique avant vision/navigation. |
| DXL-04 | Tests unitaires de séquencement et garde commande passés, suivi RQT/follower inspecté statiquement. | Essais réels des consommateurs et cadence sous charge ; sécurité des écritures ambiguës/absence actionneur à tester sur banc avec simulations, pas sur moteur en mouvement sans protocole. Les verrous ne persistent pas au redémarrage. |
| DXL-05 | `dynamixel_state_rate_hz` dans YAML non explicitement appliqué à l'Updater. | Revoir cohérence paramètre/documentation si besoin de modifier la cadence de diagnostic. |
| ARD-001/002/013 | Non-régression CTest, base testée sur socle et premier trajet rectiligne réel. | Calibration et répétabilité sur sol, délais d'arrêt, perte de transport, fusion odométrique ROS. |
| ARD-003/004/005/009/011/012 | Correctifs snapshot et fonctionnement nominal ; pas de clôture générale des modes dégradés. | Contrats d'erreur/latence, RAII, accès UDEV, test absence de carte, tests complémentaires. |
| ARD-008/010 | Arrière désactivé, capteurs/odom améliorés ; puissance Dynamixel indisponible à juste titre. | Couverture capteurs, TF statiques et estimation puissance base à clarifier. |

La clôture concerne l'étape de fiabilisation bas niveau fonctionnelle dans les scénarios testés, non l'exploitation autonome sans surveillance. Aucun nouvel actionneur/firmware, aucune modification de limites mécaniques, aucune suppression de garde-fou n'est nécessaire pour clôturer cette phase documentaire.

## Prochaine étape de la feuille de route

1. Conserver cette référence Git et vérifier le retour du robot sur `main` après fusion ; ne pas écraser le patch local RealSense. La gestion des secrets HA, l'anomalie de gitlink RealSense et la provenance des firmwares restent des sujets suivis séparément.
2. Reprendre l'audit `qbo_driver` (écoute, Pico TTS, audio, diagnostics Jetson et interfaces), en préservant les fonctions opérationnelles. Animation de bouche pendant la parole à étudier, pas sur simple audio général.
3. Ensuite seulement, cartographie et simplification bringup/SBE, interface HA, vision et navigation en cohérence avec la feuille de route de Flash. Home Assistant ne doit pas être requis pour les fonctions essentielles et protections locales. Pas de refonte globale, ni nouvelle brique sans justification.

Sources : [PR #5](https://github.com/SylvainZZ/Qbo_A608-Orin-Nx16G_ROS2/pull/5), [PR #6](https://github.com/SylvainZZ/Qbo_A608-Orin-Nx16G_ROS2/pull/6), [documentation Dynamixel](../dynamixel_setup.md), [ROBOTIS AX-18A](https://emanual.robotis.com/docs/en/dxl/ax/ax-18a/). Les mesures et confirmations utilisateur du 20/12/2026 sont synthétisées sans prétendre reproduire de nouveaux essais.
