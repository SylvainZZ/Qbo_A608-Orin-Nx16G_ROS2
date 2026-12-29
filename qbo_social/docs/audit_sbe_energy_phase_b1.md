# Audit SBE énergie — B1 : observations normalisées

## Clôture de la référence A

Sur Qbo, le 29/12/2026 à 09:23 UTC, l'opérateur a exécuté le probe versionné du commit 1ebc140 : 8/8 tests portables et 7/7 groupes acquis PASS, tous diagnostics OK. Batterie 12,89–12,90 V, mode 4, status 35, alimentation externe False ; Jetson VDD_IN 6,8–7,0 W, CPU 51,5–51,8 °C, GPU 48,5–49,1 °C ; Jtop Fresh et âge 0,46–0,47 s. MINIMAL seul, NAVIGATION désactivé. Graphe : aucun éditeur sur intent_raw et intent, seul abonné /qbo_interface_web. Pas d'Action Executor détecté. Robot sur batterie, roues dégagées confirmé lors d'A3. Ce graphe ne prouve pas l'inhibition physique.

## B1 — Contrat purement observationnel

Module `qbo_social/energy_observations.py`, indépendant de ROS et non raccordé aux composants actifs à ce stade. Une seule représentation normalisée, destinée à être branchée à l'adaptateur existant en B2. Le probe A3 reste inchangé pour comparaison. Aucun lancement, client de pilotage ou changement de seuil matériel.

- 7 groupes fondés sur les identités réellement observées : Qboard_3 / Battery Status, orin-nx-16g / groupes Power, Temp, Fan/RAM/CPU, System ; qbo_bringup_manager / qbo_bringup/manager ; System / Arduqbo Status.
- Identité hardware_id + catégorie exacte après le préfixe diagnostic_updater. Nom complet conservé ; ambiguïté en présence de deux noms frais pour le même groupe ou de doublons dans une trame. Limite : des éditeurs portant exactement le même hardware_id et nom dans des trames distinctes ne sont pas distinguables par ces seuls champs.
- Valeur typée, unité explicite, texte brut autorisé, qualité par champ ; valeurs invalides/absentes/périmées deviennent null, sans reprise de l'ancienne valeur. Le niveau du diagnostic reste indépendant de la qualité. Un ERROR peut contenir des mesures valides, STALE invalide les mesures.
- Fraîcheur par groupe (3 s batterie/Jetson/Arduqbo, 6 s Bringup, critères initiaux de supervision et non de protection). Horloge monotone à réception ; comparaison du stamp ROS avec l'horloge ROS locale, qui doit être comparable. Une date future de plus de 2 s est invalide, une date nulle/absente est invalide. Trames répétées ou hors ordre ne renouvellent pas la fraîcheur ; en cas de réinitialisation de l'horloge source, une réinitialisation contrôlée du cache peut être nécessaire.
- Jtop : état Fresh, âge cumulatif inférieur à 3 s et stamp commun avec les groupes A608 dépendants. Les champs Jtop non qualifiés deviennent inutilisables ; les mesures CPU/RAM indépendantes sont préservées. Les mesures de tension, courant et puissance VDD_IN ne concernent que Jetson.
- Liste Bringup explicite 'none' devient []; une clé absente devient null. Pas de présomption de profil actif.
- Les limites de format/plausibilité du parseur (p.ex. 0–100 % et température -40 à 200 °C) ne sont pas des seuils d'alarme.
- Pas de décision ni déduction de SOC/autonomie. Courant batterie, SOC, puissance totale, autonomie restent null. Contradictions entre faits (octet QBoard3, état des bits, charge, profil) et hystérésis à traiter dans les étapes suivantes.

Qualités : VALID, MISSING, INVALID, STALE, UNAVAILABLE, AMBIGUOUS ; PARTIAL est un agrégat de groupe lorsque ses champs ont des qualités différentes. Les valeurs d'un groupe peuvent être partiellement exploitables ; le futur arbitre doit tester les champs nécessaires et non présumer le mode NORMAL.

## Validation

Tests portables du module avec doubles de messages et valeurs A3 : 19/19 PASS avant commit. Tests sur ROS réel à réaliser (probe B1).

```bash
cd ~/qbo_ws/src/qbo_social
python3 -B test/test_probe_energy_a3.py -v
python3 -B test/test_energy_observations.py -v
python3 -B scripts/probe_energy_b1.py --seconds 20
```

Le probe B1 lit le module directement depuis le checkout. Aucun rebuild ni redémarrage nécessaire. Il demande que les sept groupes soient intégralement valides dans le cas nominal A3 ; un diagnostic matériel non OK ne signifie pas automatiquement une erreur de normalisation. Il affiche les causes d'indisponibilité, les données non mesurées et vérifie l'absence d'éditeur SBE et d'Action Executor. Option --json pour un snapshot local détaillé.

Suite : après qualification du probe, B2 raccordera la source unique au pipeline existant et remplacera les doubles interprétations de l'Adapter/Inspector en périmètre observationnel. Les décisions et actions resteront désactivées.
