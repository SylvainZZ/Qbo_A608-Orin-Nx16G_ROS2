# Audit SBE énergie — B3 : historique persistant

## Référence B2 (robot réel, passif)

Retour du 29 décembre 2026 à 09:44 UTC : 8 + 19 + 10 tests PASS,
38/40 snapshots entièrement valides, MINIMAL inchangé, batterie 12,9 V,
VDD_IN Jetson 6,8 W. La perte de l'adapter passif invalide les valeurs
du World Model, son redémarrage restaure les observations réelles.
Une seule souscription diagnostics SBE, aucun publisher d'intentions.
Ces résultats ne prouvent pas l'inhibition électrique des mouvements.

## Périmètre B3

Le World Model reste la source de l'état courant. Il transmet une vue
compacte de ses observations qualifiées à un writer SQLite local
(fichier, et non base mémoire). Aucun second collecteur ROS, aucune
lecture d'historique pour réinitialiser l'état actuel, aucune décision,
aucun exécuteur, aucune commande de profil, moteur, charge ou HA.
Le mode historique est opt-in, désactivé par défaut et limité ici au
mode energy_observation_only. Le comportement historique du SBE hors
de ce mode n'est pas réactivé par B3.

- Table sessions : identifiant unique, type daily/qualification,
  début et fin UTC, paramètres de cadence et de rétention.
- Table samples : UTC, temps écoulé monotone dans la session,
  motif initial/interval/transition, stamp des observations, valeurs
  numériques typées, qualités par champ et source (niveau diagnostic,
  âge, stamp), alimentation, mesures Jetson, profils et sélection
  d'états des contrôleurs. NULL est distinct de 0 et False.
- Pas de transcription de diagnostics bruts, de configuration
  domicile, de dialogue ni d'information personnelle.
- SQLite version de schéma 1, refus des bases incompatibles,
  création privée 0600 hors worktree Git ; writer unique dans un thread,
  file bornée non bloquante côté timer, WAL, synchronous=FULL.
  Compteurs accepted/written/dropped et état du stockage visibles dans
  le snapshot ; échec de stockage isolé de l'observation. Relancer le
  World Model après résolution d'une panne du writer.
- Échantillonnage nominal toutes les 10 s et à la transition des
  états/qualités sélectionnés (intervalle minimal 1 s pour ces
  transitions ; changements ultra-brefs peuvent être coalescés).
  Les variations numériques ordinaires ne déclenchent pas une écriture
  supplémentaire.
- Rétention par défaut 90 jours, purge à l'ouverture puis quotidienne
  en activité, basée sur UTC : une horloge système correcte est
  nécessaire. Les sessions fermées vides et périmées sont éliminées ;
  les sessions interrompues restent identifiables (fin NULL).
  La purge n'est pas une sauvegarde et ne garantit pas une réduction
  immédiate de la taille du fichier. Aucun export automatique.
- Chemin quotidien proposé : ~/.local/share/qbo/energy/energy.sqlite3.
  Le probe utilise une autre base persistante :
  ~/.local/share/qbo/energy/audit_b3.sqlite3. Il ne supprime pas
  l'historique d'essais précédents (hors politique de rétention).
  Le writer doit rester unique pour chaque base.

## Sémantique énergétique

VDD_IN W représente le périmètre Jetson mesuré et non la consommation
totale du robot. Courant batterie, SOC, puissance totale et autonomie
restent NULL/NOT_MEASURED. Même lorsque la tension est valide, aucune
estimation de charge ou de temps restant n'est fabriquée.
Le rapport local calcule min/moyenne arithmétique/max des échantillons
Jetson valides et les combinaisons de profils observées ; ce n'est pas
une moyenne temporelle, un comptage Wh ni un coût individuel de profil.
Un futur essai comparatif devra contrôler les combinaisons de profils,
la charge de calcul, les conditions, les durées et la couverture des
mesures ; aucune expérimentation autonome n'est activée par B3.

## Qualification

Tests portables avec snapshots simulés et vraies bases SQLite
temporaires : 17 tests B3 PASS, 19 B1 et 10 B2 PASS dans l'environnement
de développement. La qualification ROS sur matériel reste à effectuer.
Depuis qbo_social, avec environnement ROS du robot déjà chargé :

    python3 -B test/test_probe_energy_a3.py -v
    python3 -B test/test_energy_observations.py -v
    python3 -B test/test_energy_world_state.py -v
    python3 -B test/test_energy_history.py -v
    python3 -B scripts/probe_energy_b3.py
    python3 -B scripts/energy_history_report.py --db ~/.local/share/qbo/energy/audit_b3.sqlite3 --limit 4

Préconditions : roues dégagées/inhibition physique conservée, MINIMAL
actif, aucun SBE existant, aucun publisher d'intentions. Le probe
instancie ses deux nodes passifs depuis les sources, établit une
première session avec données réelles puis expiration de son propre
adapter ; ferme le writer et rouvre la même base dans une seconde
session. Il vérifie la conservation de la première session, la
présence des transitions, de NULL en perte de données, la validité
des mesures et l'absence d'intentions. Aucun contrôleur ni service
système n'est arrêté ou commandé. Les deux sessions sont conservées.
Il teste fermeture/réouverture, pas une coupure d'alimentation ni
redémarrage complet du robot. SQLite améliore la durabilité sans
garantie face à une panne physique du stockage.

Après B3 réel PASS, décider séparément l'activation quotidienne et
enchaîner avec le modèle de décision énergétique passif (phase C).

## Résultat réel B3 — 29 décembre 2026 à 10:01 UTC

Commit qualifié : 20d0f7f. Retour opérateur : les 54 tests unitaires
et le probe réel PASS. Deux sessions de qualification fermées,
7/7 puis 4/4 écritures réalisées, aucune perte ni erreur SQLite.
La première session reste identique après réouverture ; un intervalle
périmé y est conservé avec valeurs NULL. Jetson VDD_IN : 6,8 W sur
4 échantillons valides puis 6,8–6,9 W sur 3 (moyenne d'échantillons
6,83 W). MINIMAL seul, aucune estimation inventée, aucun éditeur
d'intentions ni commande. Historique local conservé hors Git.
Il s'agit d'une réouverture SQLite et non d'un redémarrage électrique.
B3 validée ; l'activation quotidienne reste une décision distincte.
