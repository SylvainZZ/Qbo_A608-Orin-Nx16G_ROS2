# Audit Home Assistant — B1 : verrouillage de la chaîne de commande

Date : 28 décembre 2026  
Référence : main `ed543d1427399caaa66dcdd4d531c5183cab3c40`  
Branche : `feat/home-assistant-reliability`

## Objectif et périmètre

Première étape de qualification hors ligne, suite à l'audit statique A.
Les anomalies A01 (confirmation contournable), A02 (exécution directe non
validée), A03 (bridge sans contrôle) et A04 (annonce prématurée) justifient
un interverrouillage **strict et transitoire en lecture seule**. A04 sera
qualifiée complètement en B5 : aucune affirmation de réussite d'une
commande réelle n'est possible en B1.

Les packages indépendants AIML V2, Listen, TTS, SBE, Bringup et interface
web ne sont pas modifiés. Aucun accès aux données de l'habitation, au
jeton, au réseau HA ou aux actionneurs n'est nécessaire.

## Contrats B1

- Bridge : `/ha_bridge/call_service` reste disponible mais renvoie
  systématiquement `success=false`, un résultat vide et le code
  `READ_ONLY` dans `error_message`. Il ne programme aucune coroutine
  d'écriture. Aucune option ROS/launch ne permet de lever ce verrou.
- Executor : seul client ROS `get_entity_state`, aucun client d'écriture.
  Les lectures réelles restent possibles lorsque le bridge est démarré
  ultérieurement en phase C. Le dry-run de lecture ou commande ne contacte
  aucun service HA.
- Home Intent : classification/action cohérentes, classe d'équipement
  connue et capacité explicite, identifiant d'entité unique et concret,
  domaine compatible, paramètres uniques et non ambigus. Les capteurs
  read_only peuvent être lus mais jamais commandés. Les limites générales
  0–100 sont contrôlées ; unités dans le champ ROS, paramètres non
  reconnus, valeurs non finies, manquantes ou surnuméraires sont refusés.
  Les capacités HA réelles, unités, options, limites propres aux équipements,
  négation, synonymes et cas linguistiques restent à qualifier en B3/B4.
- `/resolve` recalcule à partir du texte source, sans faire confiance aux
  slots fournis. `/execute` recalcule, exige un identifiant de requête et
  compare l'enveloppe utile (type, action, cible, paramètres, statut, risque,
  confirmation). Une intention ambiguë, rejetée, annulée ou nécessitant
  confirmation ne peut pas déclencher l'executor. Un risque inconnu
  nécessite confirmation. Les commandes réelles sont refusées même à risque
  faible. Le flag de confirmation envoyé par un client n'est pas une
  autorisation.
- Aucun protocole de confirmation exécutable ni d'autorisation par identité
  ROS n'est introduit ici. Le request_id est un identifiant de corrélation,
  pas un secret ni un jeton de sécurité ; la reconstruction depuis le texte
  ne constitue pas une authentification. L'interverrouillage repose sur le
  refus absolu des écritures, pas sur un contrôle d'identité supposé.
- `IntentResult` ajoute les constantes `STATUS_NOT_EXECUTED=5` et
  `STATUS_SIMULATED=6` sans renuméroter les autres. Une simulation
  réussie a `success=true` mais n'a jamais d'affected_entities ; une
  intention résolue non exécutée n'est pas une action réussie.
  `ParseHomeCommand.Response.success` et `ResolveHomeIntent.Response.success`
  conservent le sens de traitement de l'appel lorsqu'une analyse seule
  est demandée ; en cas d'exécution demandée, success suit le résultat.
- Le mode `runner_tests --live` est désactivé avant l'initialisation ROS.
  Le runner de parsing privé reste utilisable localement ; une suite vide
  ou une assertion absente ne vaut pas PASS.

## Qualification sans ROS actif

Depuis `~/qbo_ws/src`, après compilation des packages puis source du
workspace, exécuter sans démarrer HA, Home Intent, Whisper ou SBE :

```bash
python3 -B qbo_home_intent/scripts/probe_b1.py
```

Le probe importe les véritables interfaces installées ; il n'initialise
pas ROS, ne crée aucun node réel, ne lance aucun socket et ne lit aucune
configuration privée. Les composants sont construits avec des fichiers
fictifs temporaires et des clients simulés. Le mode `--stub-ros` est
réservé à la qualification Python sur un hôte dépourvu de ROS :
il ne valide pas les classes ROS générées ni le middleware.

Critères PASS : toutes les assertions passent, aucune écriture ni
lecture réelle, les deux protections de commande refusent toutes les
tentatives, les confirmations ne sont jamais consommées comme une
autorisation, une lecture valide atteint seulement un double simulé,
une simulation n'atteint aucun client HA, et les données de test sont
fictives. Un échec entraîne un code de retour non nul.

Tests de non-régression des chemins privés :

```bash
PYTHONPATH=qbo_home_intent python3 -B -m unittest discover -s qbo_home_intent/test -v
python3 -B -m unittest discover -s qbo_home_assistant/test -v
```

### Résultat de préparation

- Probe B1 : 28/28 PASS avec doubles ROS sur l'environnement d'audit
  (Python, pas ROS 2).
- Tests existants Home Intent : 11/11 PASS hors ROS.
- Validation opérateur sur Qbo : commit `0c611ae`, compilation ciblée
  sans erreur ; probe B1 avec interfaces ROS installées 28/28 PASS
  (0,435 s), tests de lancement privé 5/5 PASS (0,008 s).
  B1 validée. Pas de connexion HA revendiquée.

## Points reportés et conditions de sortie

- B2 : états WebSocket, timeouts, authentification, reconnexion, cleanup
  des futures et absence de réémission.
- B3/B4 : qualification complète de la compréhension, des limites, des
  règles et des mesures ; tests des doublons et de la négation.
- B5 : exécution contre serveur fictif, vérification des retours d'état,
  absence de replay et mécanisme d'autorisation sûr (identité/provenance
  et confirmation non contournable). Une autorisation par liste au bridge
  seule ne suffit pas à authentifier un appel ROS. Ne pas lever le verrou
  B1 pour des tests réels ni se fier au request_id.
- B6 : diagnostics, exposition des secrets et données privées pendant
  l'exécution, tests de non-régression et documentation.
- Phase D : ouverture d'un seul éclairage seulement après validation
  explicite de l'opérateur. Aucun équipement sensible.

Ne pas publier le résultat des scénarios privés, les inventaires, les
identifiants d'entité réels, la configuration ou le jeton. L'historique
Git n'est pas réécrit. Ne pas fusionner main avant la validation.
