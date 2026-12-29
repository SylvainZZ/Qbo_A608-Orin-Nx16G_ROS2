# Audit SBE — énergie et autonomie décisionnelle

## Phase A — Référence du 29 décembre 2026

Base validée : `main` / `6ba0d77` (audit HA B4.5 en lecture seule).
Branche de travail : `feat/sbe-energy-reliability`.
Plateforme : Seeed A608, Orin NX 16 Go, Ubuntu 22.04, JetPack 6.1, ROS 2 Humble.
Aucun changement des contrôleurs, du firmware, des seuils ni des profils.

### A1 — Constats statiques

- SBE v0.1.2 : event adapter, world model, behavior engine, system mode manager, action executor.
- Les décisions démarrent en NORMAL avant mesure ; LOW_BATTERY et CRITICAL_BATTERY sont commentées.
- CHARGING repose uniquement sur External Power ; le mode charge déclaré et les contradictions ne sont pas analysés.
- Les clés critiques sont globales, non identifiées par leur source, et émises seulement au changement.
- L'inspecteur suit uniquement les sources déjà vues par hardware_id, pas chaque catégorie exigée ; une source attendue jamais vue et une catégorie absente peuvent rester invisibles.
- Le niveau STALE (3) et les valeurs absentes doivent être traités explicitement, jamais comme OK.
- Mapping du manager : noms nus Battery Status / A608 Temp, alors que les catégories réelles ont un préfixe de nœud (confirmé A3).
- Watchdog historique et règles automatiques de profils ; une mesure inconnue est notamment assimilée à un niveau 0 dans VOICE_DEFAULT.
- WorldState sans état énergétique ; pas de publication initiale/periodique fiable dédiée à l'énergie.
- Le dashboard et le manager ont leurs propres interprétations. Aucun deuxième moteur de décision à ajouter.
- Action Executor : l'envoi asynchrone d'une demande de profil ne confirme pas son exécution. Hors périmètre d'activation.

### A2 — Inventaire physique et logiciel (fourni par l'opérateur)

- HEAD et origin/main sur 6ba0d77 ; sous-module RealSense modifié, conservé sans nettoyage.
- Services Bringup et interface actifs. Terminal ROS_DOMAIN_ID non défini (défaut 0), ROS_LOCALHOST_ONLY=0.
- Découverte ROS CLI initialement vide ; le probe direct rclpy A3 retrouve les nœuds attendus. Cause du retour CLI vide non prouvée.
- Base, batterie, IMU activés. Robot immobile, roues dégagées sur socle ; alimentation batterie confirmée.
- Le profil MINIMAL est déjà actif ; aucun lancement de profil effectué pour l'essai.

### A3 — Relevé réel passif

Acquisition de 20 s à 09:15:23 UTC, résultats fournis par l'opérateur. Ce relevé est historique et non une télémétrie en direct. Les PASS du probe initial portent sur la réception répétée (3/3), pas sur la validation exhaustive des seuils ou de la sécurité.

| Source / catégorie | Échantillons | Niveau | Dernière mesure / plage |
|---|---:|---|---|
| Qboard_3 / battery_ctrl: Battery Status | 17 | OK | 12,90 V stable, âge réception 0,76 s |
| System / qbo_arduqbo: Arduqbo Status | 18 | OK | QBoard1 V5, QBoard2 V3, batterie/base/IMU/LCD/nez/bouche actifs |
| orin-nx-16g / A608 Power | 20 | OK | VDD_IN 6,8 W, 6,8–7,4 W ; 5,072 V / 1,344 A (Jetson uniquement) |
| orin-nx-16g / A608 Temp | 20 | OK | CPU 51,6 °C (51,4–52,0), GPU 48,7 °C (48,5–49,0) |
| orin-nx-16g / A608 Fan/RAM/CPU | 20 | OK | PWM 24 %, RPM 1735 ; RAM 13,8 %, CPU 5,5 %, GPU 0 % |
| orin-nx-16g / A608 System | 20 | OK | Jtop Fresh, âge 0,93–0,95 s ; MAXN, Jetson Clocks OFF |
| orin-nx-16g / A608 Storage | 20 | OK | stockage 4,7 % utilisé (information secondaire) |
| qbo_bringup_manager / qbo_bringup/manager | 10 | OK | MINIMAL seul, aucun profil en erreur, NAVIGATION désactivé |

QBoard3 : LiFePO4 13,2 V / 10 Ah nominal ; status 35 (0x23), mode 4 (Battery operation), External Power=False, Power PC=True, Power Qboard=True. Cohérent avec la confirmation physique. Pas de mesure du courant batterie, SOC ni autonomie fiable ; VDD_IN représente le Jetson et non le robot complet.

Graphe : aucun éditeur de /qbo_social/intent, un abonné non identifié lors du probe initial ; le code qbo_interface contient un abonnement passif compatible avec cette observation. Identifier l'abonné par le probe versionné. Ce relevé ne prouve pas l'absence de toute commande motrice.

### A4 — Périmètre retenu / suites

1. Observer et normaliser : identité hardware + catégorie, valeurs, unité, qualité, âge par groupe, diagnostic brut, absence au démarrage ou péremption, tests déterministes ; aucune commande.
2. World Model : une représentation commune des faits, indépendante de leur interprétation. SBE arbitre les modes via le System Mode Manager ; Behavior Engine propose des intentions/traces.
3. Observation explicite et fail-closed : aucun appel de pilotage, aucun Action Executor, aucune publication exécutable ni demande automatique de profil, pas de navigation/recharge. Préserver la supervision et les protections du socle.
4. Priorités proposées à qualifier : critique observé > information insuffisante/contradictoire > batterie faible > charge déclarée cohérente > normal. Distinguer alimentation, santé et décision. Ne pas confondre charge déclarée et courant de recharge mesuré.
5. Les tests de données critiques/manquantes/contradictoires sont isolés et simulés ; aucun test par décharge profonde/surchauffe. Rejeu avant qualification réelle de 5 min au repos. HA et AIML V2 en secondaire.
6. Extension future : courant batterie signé (positif décharge, négatif charge, inconnu null), énergie cumulée/SOC/autonomie uniquement après qualification et calibration. Ne modifier aucun firmware ni seuil dans cet audit.

### Probe versionné

Depuis le terminal ROS du robot, sans lancer de nouveau profil :

```bash
cd ~/qbo_ws/src/qbo_social
python3 -B scripts/probe_energy_a3.py --seconds 20
```

Le probe identifie les groupes exacts, les valeurs autorisées, les niveaux, les dates de réception et les endpoints ROS des intentions. Il ne crée ni publisher applicatif ni client de pilotage. Ses critères (3 messages minimum, âge local 3 s/6 s, clés présentes) sont des critères de référence d'acquisition, pas des seuils métier. Une valeur textuelle présente ne signifie pas qu'elle est valide. Le graphe ne prouve pas l'inhibition physique. Le nouveau script doit être qualifié sur Qbo ; le relevé A3 ci-dessus provient du probe temporaire précédent.

Ne pas publier de logs bruts contenant des informations privées. Aucun fichier de configuration domicile ne doit entrer dans Git.

Tests portables du probe (messages ROS simulés, sans robot) : 8/8 PASS avant commit. Commande : `python3 -B test/test_probe_energy_a3.py -v` depuis qbo_social. La compatibilité de l'exécution ROS réelle reste à vérifier avec le probe versionné.
