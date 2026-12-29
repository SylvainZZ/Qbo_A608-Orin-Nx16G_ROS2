# Audit SBE énergie — B2 : raccordement observationnel au World Model

## B1 qualifiée sur Qbo

29/12/2026, 09:31 UTC, retour opérateur du probe B1 sur commit c3c3a6c : 8/8 tests A3 et 19/19 tests B1 PASS ; 7/7 groupes VALID, démarrage sans mesures PASS. Batterie 12,9 V (status 35, mode 4, alimentation externe False); Jetson VDD_IN 6,8 W, CPU 51,8 °C, GPU 48,7 °C, Jtop Fresh âge 0,96 s. MINIMAL seul, NAVIGATION désactivé. Les quatre valeurs non mesurées restent null et aucun éditeur d'intentions n'est présent.

## B2 — Périmètre et contrat

Raccordement des observations validées aux classes existantes, en opt-in explicite `energy_observation_only=true` :
- SocialEventAdapter crée uniquement un DiagnosticsAdapter en mode énergie (un abonnement à /diagnostics). Pas d'Inspector, de FaceAdapter ou de ListenAdapter dans ce mode.
- DiagnosticsAdapter emploie EnergyObservations (B1) et publie le snapshot complet à 1 Hz, y compris les valeurs absentes et périmées, dans SocialEvent /qbo_social/events, type ENERGY_OBSERVATIONS, source diagnostics_adapter.
- SocialWorldModel reçoit les faits via le bus existant, vérifie le contrat et l'horodatage, puis publie SocialEvent /qbo_social/energy_state, type ENERGY_STATE_UPDATED, source world_model à 2 Hz. Pas de modification de qbo_msgs ni de faux WorldState social. Ce topic est la vue du World Model, à consommer ensuite par l'arbitre.
- Le World Model ne normalise pas de nouveau les diagnostics : vérification du contrat, conservation du snapshot, vieillissement continu de ses mesures et de Jtop via les mêmes règles B1. Un événement répété, trop ancien, mal formé ou de source incorrecte ne renouvelle pas la fraîcheur. Expiration du flux après 3 s, valeurs null ; retour avec une observation nouvelle et valide.
- Les messages utilisent l'horloge ROS locale comparable, plus âge monotone. L'identité logique du producteur ROS n'est pas une authentification DDS ; les doublons strictement indiscernables restent une limite.
- Pas de décision, d'intent_raw/intent, de service de pilotage ou d'Action Executor. Pas de modification de profil/firmware. La voie legacy des deux classes demeure inchangée et non qualifiée ; l'ancien Inspector est absent de la voie énergie, pas supprimé globalement. Ne pas utiliser les anciens launches SBE pour cet essai.

## Validation

Tests purement logiciels avant commit : 19/19 régressions B1 et 10/10 tests transport World Model PASS. Les nœuds ROS réels restent à qualifier. Le probe versionné crée les deux nœuds existants directement depuis les sources avec le paramètre explicite ; aucun build nécessaire. Refus de démarrer si SBE déjà visible ou éditeurs d'intentions présents.

```bash
cd ~/qbo_ws/src/qbo_social
python3 -B test/test_probe_energy_a3.py -v
python3 -B test/test_energy_observations.py -v
python3 -B test/test_energy_world_state.py -v
python3 -B scripts/probe_energy_b2.py --seconds 20
```

Qualification groupée (~36 s) : démarrage sans données, diagnostics réels, un seul abonnement SBE, MINIMAL inchangé, ni intent ni action ; arrêt et redémarrage uniquement de l'adaptateur passif créé par le probe, état périmé puis récupération réelle. Les contrôleurs et le Bringup ne sont jamais arrêtés. Le graphe ne prouve pas l'inhibition physique.

## Évolution convenue à cadrer après B2 : mémoire durable

Base SQLite locale sur SSD, hors Git ; consommateur de la vue du World Model, pas de nouvel accès diagnostics. Proposition (à valider) : échantillon nominal 10 s et transitions profil/alimentation, rétention 90 jours, sessions identifiables, qualité et horodatages, profil ou combinaison de profils réellement actifs, tension batterie, consommation VDD_IN limitée au Jetson, températures/charge. Courant batterie, SOC, énergie totale et autonomie restent non mesurés. Base désactivable, écriture hors callback critique, comportement explicite en cas de stockage indisponible, aucune dépendance HA. Pas de stockage de données sociales, réseaux, identités ni règles privées.

Évaluations de puissance future par profils : essais autorisés, durée/cohérence des sessions qualifiées, mesures comparables et séparation de la consommation de base des surcoûts ; intégration des W en Wh seulement sur intervalles avec mesure fraîche. Aucun pilotage autonome ni variation de profil durant B2. Le protocole d'essais pilotés et les estimations d'autonomie nécessiteront une validation séparée et les mesures de batterie futures.
