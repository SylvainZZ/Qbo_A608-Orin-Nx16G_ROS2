# Qbo – SBE énergétique : commandes terminal

Référence d'exploitation D5 (D4 historique). Les essais physiques sont réservés à un
opérateur présent, Qbo immobile, roues dégagées/inhibition. NAVIGATION
et recharge automatique restent désactivées. Exécuter les commandes
dans un terminal du robot. Les commandes de lecture ne modifient pas
l'état des services ni des profils.

## 1. Environnement

```bash
cd ~/qbo_ws
source /opt/ros/humble/setup.bash
source ~/qbo_usb_cam_ws/install/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
```

## 2. Services et graphe (lecture)

```bash
systemctl is-active qbo_social_energy qbo_bringup qbo_interface
systemctl is-enabled qbo_social_energy qbo_bringup qbo_interface
ros2 node list
ros2 service list
ros2 topic list
journalctl -b -u qbo_social_energy.service -n 100 --no-pager
journalctl -b -u qbo_bringup.service -n 100 --no-pager
journalctl -b -u qbo_interface.service -n 50 --no-pager
journalctl -b -u qbo_bringup.service --no-pager | grep -E 'MINIMAL boot admission|MINIMAL bootstrap authorization consumed|Profile MINIMAL'
```

ARMED_THIS_BOOT = autorisation automatique de départ ; origin=BOOT =
consommation par demande SBE. LAUNCH_CONFIRMED = lancement confirmé,
pas preuve d'état matériel. ALREADY_CLAIMED_THIS_BOOT après redémarrage
manager = non-relance préservée.

## 3. Énergie réelle et décision (lecture)

```bash
ros2 topic echo /qbo_social/energy_state --once
ros2 topic echo /qbo_social/energy_decision --once
ros2 topic echo /qbo_social/energy_behavior --once
ros2 topic echo /diagnostics
ros2 topic echo /qbo_social/energy_proposal
ros2 topic echo /qbo_social/bootstrap_result
ros2 topic echo /qbo_social/energy_announcement_intent
ros2 topic echo /qbo_social/energy_announcement_result
```

Ctrl+C arrête uniquement l'observateur. Les topics de proposition, bootstrap et annonce
n'émettent que lors d'une intention/transition : l'attente de messages
n'est pas nécessairement un défaut. NORMAL = fonctionnement batterie,
CHARGING = charge déclarée, EXTERNAL_POWER = charge complète déclarée,
LOW_BATTERY = demande de recharge selon contexte, CRITICAL = attention
immédiate, ENERGY_SAVING = recommandation, INSUFFICIENT_INFORMATION =
données indisponibles ou incohérentes. Aucun SOC/durée/courant de
batterie non mesuré ne doit être interprété comme zéro.

## 4. Contrôles installés (lecture sauf armement explicite)

```bash
ros2 run qbo_social energy_runtime_check --help
ros2 run qbo_social energy_runtime_check --seconds 60
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-minimal
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-charging
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --wait-ready 210
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --wait-ready 300
```

--expect-minimal = batterie NORMAL ; --expect-charging = CHARGING
déclaré ; --expect-operating = NORMAL, CHARGING ou EXTERNAL_POWER.
Sans --expect-voice, les attentes nominales exigent MINIMAL seul. Avec --expect-voice, elles exigent exactement MINIMAL et VOICE_OUTPUT. Un FAIL si le
mode physique attendu diffère est un échec du scénario, pas forcément
un défaut de décision SBE. --wait-ready ne crée aucun profil.

## 5. Mémoire persistante (lecture)

```bash
cd ~/qbo_ws/src/qbo_social
python3 -B scripts/energy_history_report.py --limit 10
python3 -B scripts/energy_history_report.py --db ~/.local/share/qbo/energy/energy.sqlite3 --limit 10
```

Base quotidienne : `~/.local/share/qbo/energy/energy.sqlite3`.
Qualification : audit_b3.sqlite3, audit_c1.sqlite3, distinctes.
Les moyennes d'échantillons Jetson ne sont pas pondérées dans le
temps ni représentatives de la puissance totale du robot.

## 6. Commandes de profil

Privilégier l'interface web authentifiée pour les mutations.
STATUS est passif :

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STATUS', target_nodes: []}"
```

Opérateur présent uniquement, en respectant les conditions de sûreté :
ces deux commandes sont des mutations techniques directes ROS ;
elles ne passent pas par la confirmation web. Ne pas lancer un
profil déjà actif ; vérifier STATUS et diagnostics, ne pas contourner
une incertitude ni une dépendance active.

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'START', target_nodes: []}"
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'STOP', target_nodes: []}"
```

Un armement opérateur explicite D3 (MINIMAL absent, manager IDLE,
roues dégagées) :

```bash
ros2 run qbo_social energy_runtime_check --arm-minimal --seconds 60 --expect-operating
```

Ce contrôle peut autoriser un démarrage réel ; ne pas le lancer pour
un simple diagnostic ni après un FAIL sans avoir compris sa cause.
Pour annuler une éventuelle autorisation encore pendante (ne stoppe
pas un profil lancé) :

```bash
ros2 service call /qbo_bringup/manage_profile qbo_msgs/srv/ManageProfile "{profile_name: 'MINIMAL', action: 'DISARM_MINIMAL_BOOTSTRAP', target_nodes: []}"
```

## 7. Cycle de vie des services (mutation)

```bash
sudo systemctl stop qbo_social_energy.service
sudo systemctl start qbo_social_energy.service
sudo systemctl restart qbo_social_energy.service
```

Le SBE et ses observations ne seront plus disponibles pendant l'arrêt.
Le Bringup conserve ses profils. Le redémarrage du SBE ne réarme pas
le boot. Redémarrer Bringup arrête les profils qu'il supervise : ne
faire qu'après retour IDLE et décision opérateur. L'interface reste
indépendante.

```bash
sudo systemctl restart qbo_interface.service
```

## 8. Démarrage automatique au boot

Installation et qualification décrites dans
[audit_sbe_energy_phase_d4.md](audit_sbe_energy_phase_d4.md).
Lecture de la configuration :

```bash
systemctl cat qbo_bringup.service
cat /proc/sys/kernel/random/boot_id
ls -l ~/.local/state/qbo_bringup/boot_claims/
```

Ne pas supprimer les claims. Pour suspendre le bootstrap automatique
au prochain boot, désarmer d'abord toute autorisation pendante
(commande section 6), puis supprimer uniquement le drop-in D4 :

```bash
sudo rm -f /etc/systemd/system/qbo_bringup.service.d/10-minimal-bootstrap.conf
sudo systemctl daemon-reload
```

Le manager restera opérationnel, et le web pourra toujours démarrer
MINIMAL manuellement. La suppression du drop-in n'altère pas à elle
seule l'environnement du manager déjà en cours ; ne pas le redémarrer
si des profils sont actifs. Réinstallation du drop-in et nouveau boot
seulement avec décision explicite de l'opérateur.

## 9. Mise à jour du code

Vérifier branche/commit avant compilation. Ne pas utiliser
--symlink-install sur cette installation (erreur --editable).
La compilation de packages installés utilisés par des services doit
se faire avec les composants concernés arrêtés, selon l'audit en cours.

```bash
cd ~/qbo_ws/src
git status --short --branch
git log -1 --oneline
git pull --ff-only --no-recurse-submodules
cd ~/qbo_ws
colcon build --packages-select qbo_bringup qbo_social
source install/setup.bash
```

## 10. D5 — annonces vocales

Voir [audit_sbe_energy_phase_d5.md](audit_sbe_energy_phase_d5.md).
Après activation du drop-in D5 et nouveau boot, VOICE_OUTPUT démarre
après MINIMAL. Aucun autre profil automatique. L'arrêt manuel voix
n'est pas annulé par le SBE ; arrêter VOICE_OUTPUT avant MINIMAL.

Lecture :

```bash
ros2 param get /qbo_tts_pico block_on_call
ros2 topic echo /qbo_social/energy_announcement_result
journalctl -b -u qbo_social_energy.service --no-pager | grep -E 'Energy announcement|Bootstrap'
```

Essai audible explicite, Qbo immobile, MINIMAL et VOICE_OUTPUT actifs,
mode nominal confirmé. Ce n'est pas un test de décharge réelle :

```bash
ros2 param set /qbo_social_behavior_engine energy_announcement_test_enabled true
ros2 run qbo_social energy_announcement_check
ros2 param set /qbo_social_behavior_engine energy_announcement_test_enabled false
```

Toujours remettre le paramètre à false, même après FAIL. La phrase
est fixe et annonce clairement un essai. TTS_CONFIRMED est le retour
de Pico, pas une preuve d'audibilité ; l'opérateur confirme l'écoute.
Aucune commande réelle de charge, navigation ou arrêt électrique.
Pour suspendre le bootstrap voix au prochain boot, retirer uniquement
`/etc/systemd/system/qbo_bringup.service.d/20-energy-voice-output.conf`,
faire `sudo systemctl daemon-reload` et conserver D4 si souhaité.
Un STOP manuel de VOICE_OUTPUT depuis le web laisse le SBE et les
diagnostics actifs ; l'alerte vocale devient indisponible jusqu'à
réactivation manuelle.

## 11. D6.1 — qualification de l'interface dialogue

Le nouveau service `/aiml/dialogue_turn` (qbo_msgs/srv/DialogueTurn)
est linguistique seulement. L'ancien GenerateText est conservé.
Ne pas invoquer le service sur des paroles privées dans un terminal
journalisé. Aucun échange autonome SBE n'est encore activé.

Après compilation de qbo_msgs, qbo_driver et qbo_social et redémarrage
maîtrisé de Qbo, démarrer manuellement VOICE_INPUT puis CONVERSATION_ENGINE
depuis le web (MINIMAL et VOICE_OUTPUT doivent déjà fonctionner).
L'écoute transcrit toujours vers /listen lorsque le micro est actif ;
le paramètre de démarrage log_transcripts=false empêche le log normal
du texte. Aucun nouvel abonné vocal ni mémoire de texte n'est créé par D6.1.

```bash
ros2 run qbo_social dialogue_contract_check --wait-ready 300
ros2 run qbo_social energy_runtime_check --seconds 120 --expect-operating --expect-voice --expect-dialogue --wait-ready 300
```

Le premier test utilise des phrases synthétiques transmises au vrai
service AIML V2. Il ne fait parler ni bouger Qbo. Le second contrôle la
chaîne énergétique installée avec les quatre profils et l'historique.
En cas de FAIL, ne pas forcer une relance ni poursuivre avant analyse.
Arrêt manuel possible par le web. Le démarrage autonome des deux
nouveaux profils et l'activation d'échanges réels seront qualifiés
séparément après ce contrôle.

### D6.1 — relancer le probe corrigé sans redémarrage

Après mise à jour Git, sur les services déjà installés et actifs :

```bash
cd ~/qbo_ws
source install/setup.bash
python3 src/qbo_social/qbo_social/dialogue_contract_check.py --wait-ready 90
```

Le probe exécute les 12 cas AIML synthétiques dès que le service est
qualifié, indépendamment de Whisper. Le contrôle final exige les
deux profils disponibles, y compris les diagnostics de route et
de confidentialité. Les conditions manquantes sont imprimées.
Ctrl+C donne FAIL/code 130, jamais PASS. Le lancement direct du
probe source n'installe aucune modification dans le SBE actif.

### D6.1 — vérification préalable des sources AIML V2

Avant une compilation après modification d'un fichier source audité
par AIML, exécuter depuis le dépôt :

```bash
cd ~/qbo_ws/src
python3 qbo_driver/test/test_aiml_source_provenance.py
```

Le test vérifie les empreintes, témoins et la banque sémantique sans
modèle ni ROS. Un échec est un blocage à analyser, pas une invitation
à désactiver le contrôle d'intégrité.

Diagnostic du moteur réel lorsque le profil launch est RUNNING mais
le service AIML absent :

```bash
journalctl -b -u qbo_bringup.service --no-pager | grep -E 'AIML V2 unavailable|AIML V2 ready|Source changed:|Source witness mismatch' | tail -n 15
```

## 12. D6.2 — admission autonome des profils de dialogue

Après compilation de qbo_bringup et qbo_social, conserver les drop-ins
D4/D5 et ajouter uniquement :

```bash
sudo install -m 0644 ~/qbo_ws/src/qbo_bringup/systemd/qbo_bringup.service.d/30-dialogue-profiles.conf /etc/systemd/system/qbo_bringup.service.d/30-dialogue-profiles.conf
sudo systemctl daemon-reload
sudo reboot
```

Qualification sans commandes de profil, Qbo immobile :
```bash
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --wait-ready 300
python3 ~/qbo_ws/src/qbo_social/qbo_social/dialogue_contract_check.py --wait-ready 180
journalctl -b -u qbo_bringup.service --no-pager | grep -E 'boot admission|bootstrap authorization consumed|Profile (MINIMAL|VOICE_OUTPUT|VOICE_INPUT|CONVERSATION_ENGINE) launch'
```
Les quatre admissions sont one-shot, le test vérifie les capacités en
plus des processus. Si l'énergie n'est pas cohérente, l'écoute ou
l'AIML attendent la readiness jusqu'à expiration ; aucun retry.
Pour désactiver au prochain boot, retirer seulement le drop-in D6 puis
daemon-reload (ne pas effacer de boot claim). STOP manuel annule les
admissions en cours et conserve le contrôle web. Ne pas redémarrer
le manager avec des profils actifs pour tenter de réarmer.

## 13. D6.3 — échanges SBE / AIML

Mettre à jour et compiler uniquement qbo_social, sans symlink-install,
en gardant qbo_bringup et qbo_interface actifs ainsi que leurs profils.
Arrêt/redémarrage uniquement de qbo_social_energy.service.

```bash
cd ~/qbo_ws/src
git status --short --branch
git pull --ff-only
cd ~/qbo_ws
sudo systemctl stop qbo_social_energy.service
rm -rf build/qbo_social install/qbo_social
source /opt/ros/humble/setup.bash
colcon build --packages-select qbo_social
source install/setup.bash
sudo systemctl start qbo_social_energy.service
systemctl is-active qbo_social_energy qbo_bringup qbo_interface
```

Si le dépôt est sur la branche feat/sbe-energy-reliability et sans
modification locale incompatible. La suppression est limitée aux deux
répertoires générés du package, pas aux sources ni à la base SQLite.
Ne pas effacer de boot claim, débrancher le chargeur ni relancer Bringup.

Contrôle passif en silence :
```bash
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --expect-dialogue-session --wait-ready 180
```

Contrôle vocal groupé, explicitement autorisé :
```bash
ros2 param set /qbo_social_behavior_engine dialogue_test_enabled true
ros2 run qbo_social dialogue_session_check --wait-ready 180
ros2 param set /qbo_social_behavior_engine dialogue_test_enabled false
```
Suivre les instructions du probe, ne pas parler durant la vérification
d'expiration. Confirmer l'audibilité réelle. Désactiver le test même
après interruption. Lecture d'état sans contenu parlé :
```bash
ros2 topic echo /qbo_social/dialogue_state
```
Ctrl+C pour quitter. Ne pas faire d'echo de /listen ni des canaux
transportant le texte si l'objectif est seulement de diagnostiquer
l'état. Un état confirmé TTS ne confirme pas une charge ou une action.

## 14. D6.4 — mémoire privée des échanges

Même mise à jour ciblée que D6.3 : sur feat/sbe-energy-reliability,
git pull --ff-only ; arrêter qbo_social_energy seul, supprimer
build/qbo_social et install/qbo_social, compiler sans symlink-install,
source install/setup.bash, puis démarrer le service. Les quatre profils
et le robot restent gérés par Bringup, pas de réarmement.

```bash
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --expect-dialogue-session --expect-dialogue-memory --wait-ready 180

ros2 param set /qbo_social_behavior_engine dialogue_test_enabled true
ros2 run qbo_social dialogue_session_check --expect-memory --wait-ready 180
ros2 param set /qbo_social_behavior_engine dialogue_test_enabled false

ros2 run qbo_social dialogue_history_report --limit 10
```

Le checker-vocal ne lit pas le texte stocké, contrôle seulement les
événements et leur corrélation. Pour lire un échange précis localement :

```bash
ros2 run qbo_social dialogue_history_report --exchange IDENTIFIANT_ECHANGE --show-text
```

Ne pas transmettre le texte privé ni la base au dépôt. L'option sans
--show-text n'affiche pas de paroles. Pour vérifier la persistance
après redémarrage du SBE seul (une fois le test terminé) :

```bash
sudo systemctl restart qbo_social_energy.service
systemctl is-active qbo_social_energy qbo_bringup qbo_interface
ros2 run qbo_social dialogue_history_report --limit 10
```

Comparer les identifiants d'échange et le run CLOSED précédent. Les
profils demeurent actifs et aucune question n'est rejouée. Pour
diagnostiquer l'état de mémoire, topic echo /qbo_social/dialogue_state
(en JSON metadata seulement). Si FAILED, consulter permissions et
codes d'erreur, ne pas effacer de base. 90 jours, aucun audio.

### D6.4bis — lecture du dialogue et amélioration ciblée

Les changements concernent qbo_driver et qbo_social. Sur robot
stationnaire sous surveillance, de préférence alimenté par son
chargeur, arrêter le SBE et le Bringup pour ne pas modifier
l'installation pendant l'utilisation des packages. Compiler sans
symlink, redémarrer Qbo après compilation réussie pour réarmer
les admissions de boot déjà validées. L'interface reste indépendante.
Ne pas supprimer les bases ni les fichiers privés.

```bash
cd ~/qbo_ws
sudo systemctl stop qbo_social_energy.service qbo_bringup.service
colcon build --packages-select qbo_driver qbo_social
# Après succès seulement :
sudo reboot
```

Après démarrage :

```bash
cd ~/qbo_ws
source install/setup.bash
systemctl is-active qbo_social_energy qbo_bringup qbo_interface
ros2 run qbo_social dialogue_contract_check --wait-ready 180
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --expect-dialogue-session --expect-dialogue-memory --wait-ready 180
ros2 run qbo_social dialogue_history_report --limit 10
```

Lecture locale d'un identifiant réel fourni par le rapport :
`ros2 run qbo_social dialogue_history_report --exchange ID_REEL --show-text`.
Le rapport distingue confiance ASR, texte reconnu, entrée AIML,
intent/raison et demande TTS. Les anciennes lignes restent lisibles.

### D6.5 — suivi des demandes de recharge

Ne compiler que qbo_social, avec Qbo immobilisé et de préférence
alimenté par son chargeur. Bringup et interface restent actifs.

```bash
cd ~/qbo_ws
sudo systemctl stop qbo_social_energy.service
colcon build --packages-select qbo_social
# Après succès seulement :
source install/setup.bash
sudo systemctl start qbo_social_energy.service
```

Rejeu local isolé (aucune publication ROS) :

```bash
cd ~/qbo_ws/src
PYTHONPATH=qbo_social python3 -m unittest discover -s qbo_social/test -p test_recharge_followup.py -v
```

Contrôle installé au calme (ne pas parler pendant la fenêtre) :

```bash
ros2 run qbo_social energy_runtime_check --seconds 60 --expect-operating --expect-voice --expect-dialogue --expect-dialogue-session --expect-dialogue-memory --expect-recharge-followup --wait-ready 180
```

Observation passive du suivi, sans paroles privées :

```bash
ros2 topic echo /qbo_social/dialogue_state --once
ros2 run qbo_social dialogue_history_report --limit 10
```

Les délais de rappel sont en mémoire vive ; les épisodes et échanges
restent sur disque. Un résultat nominal n'est pas une validation
réelle batterie faible. Ne pas décharger intentionnellement Qbo.

### D6.5 — qualification groupée réelle (lecture seule)

Démarrer sur chargeur, Qbo immobilisé et surveillé. Aucun rebuild ni
restart pour ce probe exécuté directement depuis les sources.

```bash
cd ~/qbo_ws
source install/setup.bash
python3 ~/qbo_ws/src/qbo_social/scripts/probe_recharge_d6_5.py --seconds 900
```

Attendre l'invitation avant de passer sur batterie. Si une alerte
faible survient naturellement, répondre « Dans cinq minutes » à
l'invitation, puis remettre le chargeur dès que possible ; ne pas
attendre cinq minutes. Interrompre en cas d'anomalie. Le probe
s'arrête sur criticité, données incohérentes, perte de supervision ou
timeout. INCOMPLETE si observation interrompue ou seuil non rencontré.
Le délai complet et l'alerte critique restent des tests simulés.

Pour tester une minute ou cinq minutes, choisir respectivement
`--expect-delay-s 60` ou `--expect-delay-s 300`. Après un essai, attendre
au moins 120 s sur chargeur avant le suivant ; ne pas contourner le
ledger. Ne pas attendre la fin du délai réel sur batterie.

### D6.5 — avertissement logiciel provoqué (autorisée explicitement)

Le seuil WARN de battery_ctrl devient dynamique entre sa valeur
de démarrage et sa borne logicielle ; seuil ERROR fixe. Déployer
qbo_arduqbo et, après modification du manifeste de provenance,
qbo_driver ; voir la correction de provenance AIML D6.5. Le correctif
suivant de cohérence des délais ne nécessite que qbo_social.
Les sources du probe sont lancées directement. Qbo immobilisé
et normalement sur chargeur. Après compilation réussie, redémarrer
pour retrouver les admissions des quatre profils.

```bash
cd ~/qbo_ws
sudo systemctl stop qbo_social_energy.service qbo_bringup.service
colcon build --packages-select qbo_arduqbo qbo_driver
ctest --test-dir build/qbo_arduqbo -R test_battery_warning_policy --output-on-failure
# Après succès seulement :
sudo reboot
```

Après démarrage et disponibilité réelle des quatre profils :

```bash
ros2 param get /qbo_arduqbo/battery_ctrl warn_battery_level
ros2 param get /qbo_arduqbo/battery_ctrl error_battery_level

cd ~/qbo_ws
source install/setup.bash
umask 077
set -o pipefail
mkdir -p ~/.local/share/qbo/energy/qualification
python3 ~/qbo_ws/src/qbo_social/scripts/probe_recharge_d6_5.py --raise-warning --seconds 180 --expect-delay-s 300 \
  | tee ~/.local/share/qbo/energy/qualification/recharge_warning_$(date +%Y%m%d_%H%M%S).log
```

Le probe attend charge déclarée, puis demande de passer sur batterie
NORMAL. Il relève uniquement WARN au-dessus de la tension mesurée
dans la borne logicielle, observe un vrai diagnostic WARN, demande/
réponse/rebranchement et restaure le seuil de démarrage ; vérifie
l'effet dans le diagnostic et le paramètre critique inchangé.
Ne pas effectuer d'autre écriture paramètre simultanée. Le relèvement
n'est jamais enregistré dans YAML. Sur interruption brutale ou
restauration non confirmée, vérifier et restaurer le seuil initial
(12,2 V pour la configuration actuelle) :

```bash
ros2 param set /qbo_arduqbo/battery_ctrl warn_battery_level 12.2
ros2 param get /qbo_arduqbo/battery_ctrl warn_battery_level
ros2 param get /qbo_arduqbo/battery_ctrl error_battery_level
```

Vérifier Warning Threshold Requested V et Warning Threshold V égaux à
la baseline, Override=False dans Battery Status. Ne pas modifier ERROR.
Le log local identifie le caractère provoqué, les seuils et les IDs de
l'échange ; ne pas le publier sur Git ni classer cet épisode comme
une batterie faible naturelle. Aucun délai complet/état critique
n'est provoqué.

### Clôture de l'audit SBE (30 décembre 2026)

Sur chargeur, robot immobilisé, quatre profils disponibles. Après
livraison documentaire + tests de clôture seulement, sans rebuild :

```bash
cd ~/qbo_ws/src
git pull --ff-only
source ~/qbo_ws/install/setup.bash
bash qbo_social/scripts/audit_sbe_final_check.sh
```

Ce contrôle groupé est lecture seule sur le robot (les tests source
utilisent des fixtures temporaires et le checker AIML des textes
synthétiques). Ne pas parler à Qbo durant la fenêtre calme. Aucun
nouvel override WARN ni test vocal réel ; les deux essais D6.5 ont
déjà été qualifiés. Première cause d'échec explicite, aucun retry
automatique. Consulter [le bilan](audit_sbe_energy_bilan.md).
