# D6.2 — boot autonome des profils de dialogue

Candidat à qualifier sur Qbo (29 décembre 2026). D6.1 validé (12/12).

## Admission et décision

Préserver D4/D5 : claim durable par Linux boot, une tentative par profil,
démarrage par SBE et exécution par Bringup Manager, STOP/START/RESTART
manuel annule tous les armements pendants. Nouveau drop-in opt-in
30-dialogue-profiles.conf. Sans opt-in ou en cas de restart même boot,
les deux profils supplémentaires ne sont pas armés ; les dépendances
techniques et les commandes web manuelles restent inchangées.

Séquence : MINIMAL -> VOICE_OUTPUT -> VOICE_INPUT -> CONVERSATION_ENGINE.
Les deux nouvelles admissions expirent 300 s et 420 s après le boot
claim, respectivement ; aucun retry. Le manager vérifie le préfixe exact
des profils tracés et RUNNING juste avant consommation, les diagnostics
qualifiés et la présence du nœud/service/publisher attendu. La qualification
de prérequis fonctionnels est une observation d'exécution, pas un deuxième
moteur comportemental. Le manager reçoit uniquement les trois statuts
diagnostic utiles via un cache borné ; pas d'écoute de /listen. Le World
Model reçoit ces observations via le diagnostic du manager déjà existant.

Readiness de bootstrap : deux échantillons distincts, âge réception et
source inférieur à 4 s, niveaux OK, identités exactes, graphes qualifiés.
TTS : backend disponible, PicoTTS, inactif et file vide ; Whisper :
route vérifiée, flux actif, transcription non journalisée et TTS ne
l'inhibe pas ; AIML : V2, Ready, State READY, DialogueTurn v1. Ces
conditions constituent la disponibilité pour ce boot/test nominal
au repos (un TTS occupé n'est pas nécessairement en panne).
Les diagnostics du manager publient functional_ready/reason distincts
de RUNNING. Les champs sont consommés dans la décision SBE sans rendre
l'énergie dépendante de l'audio ou d'AIML. Pas de changement web de
présentation ; la page actuelle affiche les états de processus.

Le SBE n'autorise VOICE_INPUT/CONVERSATION_ENGINE que si sa décision
fraîche est confirmée NORMAL, CHARGING ou EXTERNAL_POWER sans données
absentes, contradictions, warnings ni critiques. Aucun seuil matériel
changé. Une chute transitoire après le démarrage reste possible et
les alertes D5 indépendantes continuent de fonctionner ; aucune
réduction/arrêt de profil automatique introduite. NAVIGATION/VISION
non admises, aucun HA, mouvement ou dialogue vocal automatique.

## Tests locaux

176 tests isolés PASS (5 readiness, 19 observations, 10 world state,
30 décision, 14 comportement, 5 annonces, 7 attentes runtime,
9 wiring avec faux ROS, 17 historique, 8 probe A3, 10 boot claim,
6 bootstrap gate, 8 supervision processus et 28 méthodes manager
avec enveloppes ROS simulées). Syntaxe Python vérifiée ; tests ROS
et vrais profils restent à réaliser sur Qbo. Le check runtime
--expect-dialogue exige désormais les capacités qualifiées en plus
des quatre profils présents.

## Qualification réelle

Qbo sur support, roues dégagées, alimentation de recharge conservée
pour ce premier boot. Arrêter les services avant compilation des deux
packages qbo_bringup et qbo_social, installer le drop-in, daemon-reload,
reboot. Ne jamais effacer les boot claims.

Après démarrage, sans toucher aux boutons web :
```bash
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --wait-ready 300
python3 ~/qbo_ws/src/qbo_social/qbo_social/dialogue_contract_check.py --wait-ready 180
journalctl -b -u qbo_bringup.service --no-pager | grep -E 'boot admission|bootstrap authorization consumed|Profile (MINIMAL|VOICE_OUTPUT|VOICE_INPUT|CONVERSATION_ENGINE) launch'
```
Attendre AIML fonctionnel, vérifier exactement une consommation par
profil depuis le boot. En cas d'échec, consulter diagnostics et logs,
ne pas réarmer automatiquement. L'arrêt manuel depuis le web reste
prioritaire ; test de STOP manuel du dernier profil puis absence de
redémarrage, ensuite START manuel si souhaité. Dialogue session et
mémoire à 90 jours sont la phase suivante après qualification.

## Résultat réel — 29 décembre 2026

PASS confirmé par l'opérateur. Boot (heure locale Europe/Paris) :
MINIMAL 15:52:46, VOICE_OUTPUT 15:52:48, VOICE_INPUT 15:53:05,
CONVERSATION_ENGINE 15:53:12 (consommations d'armements, exactement
une par profil ; launch RUNNING une seconde plus tard dans chaque cas).
Test runtime à 14:53:49 UTC : 121 décisions et 121 comportements CHARGING,
4 profils fonctionnellement prêts sur au moins 95 % des décisions,
aucune annonce imprévue ni intention générique, historique quotidien
sans perte. Session af35ae768087482fbfc02c16e8adb0db : 18 échantillons,
15 Jetson valides, 7,2–14,2 W, moyenne arithmétique 9,26 W sur plusieurs
jeux de profils (démarrage inclus, ni consommation totale ni régime
stationnaire des quatre profils). D6.1 à 14:55:04 UTC : 12/12 cas
synthétiques, diagnostics AIML/Whisper et route qualifiés. Pas encore
de validation acoustique ni de mémoire d'échange à ce stade.
