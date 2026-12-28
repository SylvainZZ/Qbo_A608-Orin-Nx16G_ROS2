# Audit Home Assistant — B2 : transport et reconnexion

Date : 28 décembre 2026  
Référence : `feat/home-assistant-reliability`, B1 `0c611ae`

B1 a été validée par l'opérateur sur Qbo : compilation ciblée sans erreur,
28/28 probe avec interfaces ROS installées, 5/5 lancement privé.
Conserver les protections B1. Aucun démarrage HA réel, mode vocal,
contrôleur matériel, SBE ou changement de configuration privée en B2.

## Architecture opérationnelle

| Composant | Contrat B2 |
|---|---|
| `ha_websocket.py` | Transport unique et authentifié par session ; une boucle de réception ; ID monotones par session ; délais ; limite des futures et des frames ; erreurs stables ; refus d'écriture. |
| `ha_client.py` | Session unique, authentification, lectures et souscription explicites ; aucun rejeu ; `connect()` retourne true sur réussite, lève `HAError` à l'échec. |
| `ha_session.py` | Superviseur propriétaire de la session ; synchronisation initiale et périodique ; reconnexion ; garde READY ; ordre des événements. |
| `ha_runtime.py` | Thread asyncio avec attente ROS bornée, annulation des futures et arrêt contrôlé. |
| `ha_bridge_node.py` | Adaptation ROS 2 des lectures, événements et statuts ; interverrouillage d'écriture inchangé. |

Pas de changement aux types ROS, launch ou fichiers privés.
Les protections B1 restent actives à Home Intent, Home Executor, bridge ;
le transport et son client refusent eux-mêmes les écritures et le
multiplexeur limite les types de requêtes à la lecture/souscription.
Ce refus n'est pas une authentification des appelants ROS.

## Délais et limites

Paramètres internes fixes pour cette qualification ; aucun changement
de configuration privée demandé :

| Opération | Valeur |
|---|---:|
| Ouverture WebSocket | 5 s |
| Authentification (échange complet) | 5 s |
| Requête (envoi + réponse) | 8 s |
| Attente du service ROS | 12 s |
| Attente HomeExecutor existante | 15 s |
| Ping WebSocket / attente pong | 15 s / 10 s |
| Fermeture WebSocket | 2 s |
| Arrêt du thread | 8 s |
| Requêtes en vol maximum | 64 |
| Frame entrante maximum | 16 MiB |
| Événements en attente de synchro | 4096 |

`reconnect_delay_s` conserve sa valeur privée (5 s par défaut).
Le délai double après les échecs de session consécutifs jusqu'à 60 s,
ou au moins la base si elle dépasse 60 s ; retour à la base après READY.
Le ping/pong est assuré par websockets, pas par des demandes HA répétées.
`all_states_period_s` ≤ 0 désactive le snapshot périodique, sinon il est
lancé séquentiellement sans annuler le reader. Aucune répétition automatique
des lectures ou des actions en cas de timeout, coupure ou reconnexion.

Une URL ws/wss et un token non vide sont requis au démarrage. Les erreurs
sont des codes stables, jamais le contenu brut des trames, l'URL ou le token.
Les valeurs de connexion ne sont plus publiées ni journalisées par le
bridge ; le logger filaire est désactivé même en DEBUG. Les vérifications
TLS normales de websockets sont conservées pour wss. Le jeton reste un
paramètre ROS historique, exposition à traiter séparément en B6.

## État de connexion

`/ha_bridge/connection` conserve son type `HaConnectionStatus`. Le booléen
`connected` signifie désormais "opérationnel", vrai seulement en READY.
`ha_url` est vide ; `message` contient l'état et un éventuel code stable.

| État | Condition |
|---|---|
| DISCONNECTED | Pas de session opérationnelle ; arrêt ou coupure. |
| CONNECTING | Ouverture transport. |
| AUTHENTICATING | Authentification en cours. |
| SYNCHRONIZING | Souscription et/ou récupération des états. |
| READY | Souscription acceptée et snapshot publié, transport actif. |
| DEGRADED | Session authentifiée mais synchronisation non qualifiée ; reprise sur une nouvelle session. |
| AUTH_ERROR | HA a explicitement refusé le jeton : pas de nouvelle tentative avant correction et redémarrage. |

Une erreur d'ouverture ou un timeout d'authentification est temporaire ;
un refus explicite n'est jamais réessayé automatiquement. Les lectures
sont refusées en dehors de READY. Une lecture interrompue est en échec
et ne traverse pas un changement de session.

## Synchronisation

La souscription est confirmée avant de demander le snapshot ; les
événements sont tamponnés jusqu'à sa réception. Les dates HA
`last_updated` et, pour une suppression, `time_fired` sont utilisées
pour fusionner les mises à jour. Un chevauchement contradictoire à date
égale ou un horodatage non interprétable invalide la synchronisation.
Les événements tardifs antérieurs/égaux au dernier horodatage de
l'entité sont ignorés en READY ; les suppressions reçues en READY
produisent le marqueur ROS local `removed`.

Un refus de souscription, snapshot malformé, dépassement du tampon ou
perte de connexion ne conduit pas à READY. Un snapshot vide valide
reste possible, distinct d'une réponse HA négative.
Ce mécanisme ne constitue pas encore le cache métier : les lectures
d'une entité continuent à demander get_states, l'interface ROS date
les réceptions côté Qbo et les suppressions pendant une coupure ne
sont pas encore exposées par comparaison d'inventaires. B4 qualifiera
fraîcheur, états inconnus/indisponibles, mesure et politique de lecture.

## Qualification

Après compilation de `qbo_home_assistant` et sourcing de l'overlay,
depuis `~/qbo_ws/src` :

```bash
python3 -B qbo_home_assistant/scripts/probe_b2.py --ros
```

Le probe ouvre des serveurs WebSocket **exclusivement sur 127.0.0.1 et
sur ports éphémères**, avec token et objets fictifs, sans accès HA réel.
Le mode `--ros` ajoute quatre tests d'adaptation avec les véritables
classes ROS générées, sans initialisation ROS ni création de nœud réel.
Sans cette option, les 31 tests de transport/supervision ne nécessitent
pas ROS. Le code cible Python 3.10+ et les API modernes/legacy de
websockets ; la version réellement installée sur Jetson est affichée
au début du probe. Ne pas mettre à jour les dépendances avant de
constater un éventuel problème de compatibilité.

Critères PASS : 35/35 avec l'option ROS ; aucune commande, aucun accès
HA réel, statuts exacts, délais et annulations, libération des futures,
rejet des trames et refus HA, corrélation des IDs, synchronisation,
backoff et arrêt, absence de rejeu, absence de secrets dans les sorties.

### Résultats de préparation

- 31/31 transport/supervision avec websockets 16.0 (Python 3.12).
- 31/31 avec les implémentations legacy client/serveur de websockets
  16.0 (mêmes cas, pas une validation d'une autre version installée).
- B1 : 28/28 en non-régression avec doubles ROS.
- Les quatre contrôles avec vraies classes ROS et la version Jetson du
  transport restent à qualifier sur Qbo. Aucun HA réel testé.

## Validation sur Qbo

Opérateur : compilation sans erreur, probe avec classes ROS installées
35/35 en 2,079 s au commit `63129d3`. B2 validée.

## Suites

B3 : fiabilisation du référentiel, parsing, ambiguïtés et valeurs.
B4 : mesures, états et formulations, source HA et fraîcheur.
B5 : exécution contre HA fictif et vérification de résultat ;
ne pas lever les interverrouillages réels avant validation de D.
B6 : diagnostics périodiques, confidentialité du jeton à l'exécution,
tests de non-régression et intégration web.
