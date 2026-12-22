# QBoard2 — Phase 2C.2 : couplage parole et animation numérique
22 décembre 2026 — feat/qboard2-audit. Phase 2C.1 validée sur Qbo.
Firmware V3 RC1, Listen, SBE et environnements Python inchangés.

## Contrat et limites

Animation désactivée par défaut, activable au lancement par
mouth_animation_enabled:=true. Préparation sur le WAV final
après conversion et normalisation. Coût mesuré en 2C.1 : environ
25 ms pour 5,5 s de voix. Aucune modification du signal audio.
Le worker TTS traite toujours les demandes séquentiellement.
Le thread d'animation démarre après création du processus paplay/aplay,
avec horloge monotone et offsets PCM absolus. Décalage configurable
de 0 à 150 ms (positif = bouche retardée). Départ du processus
ne signifie pas départ acoustique; pas de synchronisation phonétique.
25 Hz par défaut, envoi au plus d'une trame courante, omission des
trames dépassées après un ACK lent, pas de rattrapage en rafale.
Fin à EOF de la timeline ou sortie du processus, selon le premier.
La fermeture explicite restaure le masque manuel firmware (éteint
si le masque manuel était initialement nul), pas une extinction forcée.
Le niveau 0 en session est une forme de bouche fermée, non un masque nul.

Nouveau service qbo_msgs/srv/MouthAnimationFrame :
/qbo_arduqbo/mouth_ctrl/animation_frame (V3 uniquement).
BEGIN=0, LEVEL=1, END=2, session_id et stamp_ns uint64, level 0..4.
Même Jetson, même boot : Python monotonic_ns / C++ steady_clock sur Linux,
pas de temps ROS ni d'horloge réseau. Ce contrat n'est ni une
authentification ni un protocole réparti. Ne pas l'utiliser depuis
un autre ordinateur. Le service BEGIN est explicite et acquitté,
la session n'est jamais réarmée sur erreur. LEVEL doit porter
l'identifiant actif et un stamp strictement croissant; BEGIN/LEVEL
plus vieux que 100 ms ou futurs rejetés. END ne ferme que sa propre
session; watermark des identifiants empêche BEGIN tardif après END.
Les nouveaux rejets de session sont comptés séparément. Le service
historique d'arrêt reste un arrêt d'urgence; son armement et le
flux UInt8 de banc ne peuvent alimenter une session protégée.
Le timeout de lease 250 ms et le watchdog matériel 300 ms restent.
Après redémarrage du contrôleur hôte le watermark est réinitialisé :
les cas de redémarrage, stress et perte transport seront validés en 2C.3.

Chaque ACK est attendu dans le thread visuel (75 ms maximum de
polling du future, aucun spin concurrent, client dans un groupe dédié).
Pas de récupération automatique ni de répétition des frames ou du BEGIN.
Timeout/NACK => arrêt du flux et END best-effort, y compris si BEGIN
a peut-être été pris en compte sans ACK. En cas d'échec END, watchdog.
La trame est estampillée à l'émission, vérifiée sous verrou à réception.
Le délai ROS/serial peut faire sauter des fenêtres; à mesurer sur Qbo.
Le thread est joint à la fin (appels ROS locaux supposés non bloquants
hors attente du future, qui est bornée). Le chemin audio ne dépend
pas de la disponibilité de la carte. TTS actif true avant lecture,
false dès fin de lecture, avant attente de l'ACK final visuel.
Un défaut d'animation est WARN, un échec audio reste ERROR.
Les métriques indiquent les ACKs de niveau (pas des mesures optiques),
les frames sautées en cas de retard, pas toutes les frames non émises
après interruption, et le dernier état/erreur/analyse.
Nouvelles références de service nécessitent reconstruction qbo_msgs,
qbo_arduqbo et qbo_driver. Aucun changement de schéma historique.
Empreintes et lignes témoins TTS des référentiels diagnostiques AIML
actualisées sans changer les règles, réponses ou environnement.

## Validation

Tests hôte : test_head_coordinator C++ natif avec faux driver et horloge,
test de sessions concurrentes/anciennes, BEGIN tardif après END,
lease expirée, timestamp invalide, arrêt d'urgence; régression 2B.
Tests Python : cadence, suppression des trames dépassées, NACK,
timeout ACK, nettoyage après annulation, absence du service, hook
de démarrage du sous-processus et pipeline WAV final.
ROS2 Humble et matériel indisponibles sur l'hôte. Validation Qbo
requise avant activation par défaut. Exécuter les 8 tests CTest
fonctionnels et les tests TTS; puis, avec le profil head V3 controls
bench (base désactivée), activer la bouche au lancement du TTS.
Partir d'une bouche manuelle éteinte. Trois phrases, observation
visuelle et diagnostics pendant/après. Arrêter le nœud tête et
parler de nouveau : success=True si audio lu, WARN animation
indisponible. Relancer la tête, vérifier une nouvelle phrase.
Ne pas simuler de perte USB à chaud dans cette phase; 2C.3 sera
consacrée aux interruptions et défaillances en cours de session.

Résultats locaux : 62 tests TTS découverts, 55 réussis, 7 ignorés
(ROS 2 indisponible). Test natif du coordinateur réussi.
Les témoins exacts des lignes de code TTS et leurs SHA256 ont été
vérifiés après déplacement; aucune formulation diagnostique modifiée.

## Validation matérielle — 22 décembre 2026

Sylvain confirme 8/8 tests C++ et 62/62 tests Python sur Jetson.
Quatre paroles réelles : 91, 139, 145 et 145 trames acquittées
(520 au total), aucune trame sautée ; analyse WAV de 18,75 à 32,05 ms.
Sessions distinctes, état final Finished, aucune erreur d'animation
ni expiration watchdog observée en fonctionnement normal. Après arrêt
du contrôleur tête, le TTS continue et signale l'indisponibilité visuelle
séparément de l'audio. QBoard2 V3 RC1 conservée.
Retour visuel : animation liée au contenu de la phrase, mais un peu
rapide et en avance sur la sortie acoustique. Deux vidéos de contrôle
avec/sans capot confirment les formes variables ; le capot bleu filtre
les LED blanches et modifie l'apparence des couleurs du nez. Les deux
rangées extrêmes sont physiquement plus rapprochées que les centrales.
Aucune modification de la matrice ni des couleurs dans cette phase.
Le retard perçu (environ 200 ms selon l'observation utilisateur) n'est
pas une mesure instrumentale de la latence. Ajustement en 2C.3.
