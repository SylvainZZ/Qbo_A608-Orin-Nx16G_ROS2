# Audit SBE — C1 : décision énergétique en observation / D1 nominal

## Périmètre

Après B3 PASS réel, le System Mode Manager existant acquiert un
mode explicite `energy_decision_only=true`. Ce mode est désactivé
par défaut, ne crée que l'abonnement /qbo_social/energy_state,
le publisher /qbo_social/energy_decision et un timer de 0,5 s.
Le code legacy (profils automatiques, auto-intentions, etc.) n'est
pas instancié dans ce mode. Behavior Engine social, Action Executor,
HA et navigation non lancés. Aucun client de service de pilotage.
Ne pas utiliser les anciens launches SBE pour D1.
Le World Model reste propriétaire des observations ; le manager
n'interroge ni /diagnostics ni SQLite. La politique Python pure est
un auxiliaire de ce manager, pas un nouveau moteur ROS.

Contrat : SocialEvent ENERGY_DECISION_UPDATED, source
system_mode_manager, distinct des intentions exécutables, JSON avec
mode retenu, candidat instantané, confirmation en cours, raisons
stables, contradictions, manques, faits qualifiés, simple
recommandation non exécutable. action_executed=false,
intent_published=false. La trace journalisée change seulement quand
la décision/candidat/raisons changent ; heartbeat 2 Hz pour supervision.
Aucune annonce vocale, aucun changement de profil automatique.

## Sémantique vérifiée dans le code source

Référence : qbo_arduqbo/src/controllers/battery_controller.cpp
au commit parent 20d0f7f (code non modifié).
- Status : bits 5..3 mode 1 courant constant déclaré, 2 tension
  constante déclarée, 3 pleine déclarée, 4 fonctionnement batterie ;
  bit 2 externe, bit 1 PC, bit 0 QBoard. Comparaison exacte avec les
  champs dérivés et le libellé déclaré par le contrôleur.
- External Power seul n'est pas une preuve de charge. Mode 4 avec
  externe True et mode 1/2/3 sans externe sont contradictions à
  qualifier sur matériel. Power PC False alors que le SBE fonctionne
  est un conflit apparent, pas une preuve d'état électrique ;
  QBoard False reste un drapeau non expliqué.
- Battery Controller: Empty battery (ERROR) avec tension valide
  est le critique déclaré par le contrôleur. Battery Controller:
  Power PC Off (ERROR) ne signifie pas batterie vide.
  Low battery (WARN) est une batterie faible déclarée. Battery OK
  (OK) plus observations nécessaires cohérentes peut donner NORMAL.
  Les seuils de tension restent uniquement ceux du contrôleur,
  pas de second seuil SBE. Les scénarios basse tension sont simulés.
- A608 Temp : ERROR/WARN + TJ valide => critique/économie déclarés
  sur la base de cette sévérité ; aucune nouvelle consigne thermique.
  Température ou puissance VDD_IN indisponible => informations
  insuffisantes si aucun critique valide. VDD_IN reste Jetson.
- Vérification MINIMAL, compte/liste des profils actifs, absence
  d'erreurs de profils, batterie contrôleur déclarée active.
  L'état des autres équipements reste observationnel, pas de
  conclusion sur leur alimentation réelle. Champs optionnels de
  charge CPU/RAM/GPU non requis pour le mode nominal.
- Courant batterie, SOC, puissance totale et autonomie restent null.
  Charge déclarée cohérente ne confirme pas le courant de recharge ;
  Fully charged déclaré ne permet pas de publier un SOC=100.
  LOW pendant charge déclarée conserve LOW mais recommande surveillance,
  plutôt que demande d'un nouveau branchement. LOW + Fully charged
  déclaré est incohérent.

## Priorités et temporisation proposées

CRITICAL (alerte critique fraîche) > INSUFFICIENT_INFORMATION
(contradictions/données nécessaires manquantes) > LOW_BATTERY >
ENERGY_SAVING (WARN température) > CHARGING (déclarée) >
EXTERNAL_POWER (pleine déclarée) > NORMAL (batterie cohérente).
Le manager n'utilise comme état courant ni un ancien diagnostic ni
une mesure historique. Snapshot World Model valide, stamps ROS
comparables, âge monotone + transport propagé, âge source contrôlé,
rejeu/événements anciens/futurs rejetés. Perte du WM ou du flux
adaptateur à 3 s => information insuffisante ; mêmes limites par
groupe B1/B2. Les données périmées deviennent null.

Critique, information insuffisante et alertes nouvelles passent
immédiatement (à l'exception des retours depuis un mode critique
vers une alerte moins sévère et LOW vers économie). Modes favorables
et ces retours demandent 5 s stables + au moins deux stamps batterie
distincts. Pas d'hystérésis supplémentaire en volts ; temporisation
logicielle de retour à la normale. Un candidat différent réinitialise
la confirmation ; le mode précédemment retenu reste visible comme
précaution, explicitement distingué du candidat instantané. Perte
d'une observation critique n'est pas confirmation d'un retour normal.
L'option energy_confirmation_s est configurable, 5 s proposé.
Critique ne déclenche aucun arrêt automatique ni commande électrique.

## Tests

26 nouveaux tests de rejeu isolé, sans ROS et sans robot, avec
normaliseur B1 et World Model B2 effectifs : normal, faible, critique,
alertes thermiques, charge CC/CV déclarée, pleine, contradictions
octet/libellé/alimentation, contrôleur/profils, données périmées,
rejeu, retour à la normale. Les fixtures de seuils et sévérités sont
simulées, pas des mesures matérielles additionnelles. Régressions
B1/B2 PASS ; B3 non modifié. Syntaxe manager/probe vérifiée.
Qualification ROS réelle à faire avec le probe groupé, durée 300 s
par défaut, 30..900 s configurable. Aucun cas critique simulé sur
le réseau ROS du robot.

## D1 — robot réel, nominal, roues dégagées sur socle

Conditions : MINIMAL seul, Qbo réellement sur batterie, aucun SBE
déjà actif, aucun éditeur d'intentions. Surveiller physiquement.
Arrêter le probe si Qbo affiche une anomalie (Ctrl+C). Le probe ne
pilote ni profil, ni contrôleur, ni alimentation. Il commence par
observer le manager avant le World Model/adapter (inconnu attendu).
Après confirmation NORMAL, fenêtre nominale 5 min ; compteur de
modes, min/max batterie V, Jetson W et TJ, transitions horodatées.
Qualification nominale : au moins 95% de snapshots NORMAL, minimum
1 snapshot par seconde sur la fenêtre ; seuls NORMAL et information
insuffisante transitoire sont admissibles ; pas de décision/action
exécutable. Une alerte réelle ou un changement d'alimentation pendant
l'essai interrompt ou invalide la qualification nominale : ne pas
chercher à provoquer le seuil. Historique SQLite séparé audit_c1,
fin de session et écritures vérifiées (pas le démarrage quotidien).
Les mesures de comportement en variation contrôlée des profils
restent à qualifier séparément.

Depuis qbo_social, environnement ROS habituel chargé :

    python3 -B test/test_probe_energy_a3.py
    python3 -B test/test_energy_observations.py
    python3 -B test/test_energy_world_state.py
    python3 -B test/test_energy_history.py
    python3 -B test/test_energy_policy.py -v
    python3 -B scripts/probe_energy_c1.py --seconds 300

Le graphe ne prouve pas l'inhibition physique. Le probe ne peut pas
confirmer un courant batterie, une protection matérielle ni la
sécurité autonome d'une procédure de charge ; aucune activation de
Behavior Engine ou Action Executor avant sa qualification distincte.

## Résultat réel C1/D1 — 29 décembre 2026, 10:19 UTC

Retour opérateur sur d69a8c7 : 80 tests unitaires PASS. Démarrage
INSUFFICIENT_INFORMATION (World Model absent, observations absentes,
contexte profils indisponible), candidat NORMAL à 10:19:28 UTC,
NORMAL confirmé cinq secondes après. Fenêtre de 300 s : 600/600
décisions NORMAL, batterie 12,7 V, VDD_IN Jetson 6,8–6,9 W,
TJ 55,3–56,0 °C, MINIMAL seul. Aucune intention exécutable ni
Action Executor. Writer fermé, 32/32 écritures, 31 mesures VDD_IN
valides, aucune perte, moyenne d'échantillons 6,84 W. Aucun courant
batterie/SOC/puissance totale/autonomie inventé. Qualification
nominale réelle PASS. Les alertes critiques/faibles et contradictions
restent qualifiées par simulation, pas une décharge ou surchauffe.
La charge réelle n'a pas encore été qualifiée.
