# Audit OrinA608Diag — V0.2.0 (20/12/2026)

Statut : **validation fonctionnelle sur Qbo acquise**, avec les réserves ci-dessous.
Base : main f1af21c. Environnement : Jetson Orin NX 16 Go,
A608, Ubuntu 22.04 / JetPack 6.1 / ROS 2 Humble.

## Référence physique
- Au repos, sans nœud applicatif : 1 643 / 15 656 Mo (tegrastats),
  puissance VDD_IN moyenne 6,56 W, GPU 0 %, SWAP 0.
- Avec le contrôleur : VDD_IN 6,6–7,1 W, CPU environ 52 °C,
  GPU environ 49 °C. Lecture jtop : PWM 25,1 %, 1 760 tr/min,
  profil quiet, boucle fermée. Valeurs de courant/tension internes,
  pas la batterie ni la consommation complète du robot.
- Diagnostic updater à 1 s et force_update à 2 s : deux publications
  espacées d'environ 104 ms toutes les deux secondes, fréquence moyenne 1,5 Hz.

## Corrections
- ORIN-01 : paramètres utilisés déclarés et YAML cohérent. Suppression
  des paramètres de ventilation en pourcentage minimal (PWM bas n'est pas
  un défaut) et des anciens timeouts jamais utilisés.
- ORIN-02 : PWM et retour RPM distincts. Alerte lors d'une commande
  non nulle avec tachymètre à zéro pendant 5 s; absence de tachymètre
  = WARN; PWM nul et RPM nul = arrêt commandé, sans défaut.
- ORIN-03 : un worker lit jtop sur cadence de son API, publie un instantané
  en mémoire, avec date de réception monotone; les callbacks ROS ne
  bloquent pas sur jtop. Si connexion fermée/exception, WARN immédiat,
  tentative de reconnexion toutes les 2 s après échec. Données de plus
  de 3 s : WARN; à 10 s : ERROR. Les mesures jtop périmées ne sont pas
  republiées comme valides. Une donnée absente n'est jamais zéro.
- ORIN-04 : seul diagnostic_updater.period (1 s) pilote la publication.
  Le callback Power actualise l'instantané commun pour les autres tâches.
- ORIN-05 : choix de l'IPv4 locale (route par défaut préférée, sinon
  interface active). Aucun appel externe, ni test Internet. Ne garantit
  pas l'accès à HA ou aux autres machines.
- Mesures CPU non bloquantes, moyennes glissantes 60 s visibles;
  statistiques stockage (partition /, seuils 85/95 %), SWAP, uptime,
  mode de puissance et âge jtop. Températures SOC/TJ informatives ;
  seuils CPU/GPU et puissance existants préservés.
- Conservation du hardware ID orin-nx-16g, des 4 noms de tâches et
  de toutes les clés existantes (unités inchangées). Ajout de A608 Storage
  et A608 System. Aucun changement de SBE, AIML, TTS ou firmware.

Seuils proposés (surveillance, non régulation) : ventilation 5 s,
fraîcheur jtop 3/10 s, stockage 85/95 %. Ce sont des valeurs initiales
à valider, pas des limites constructeur. La configuration de seuils
est lue au démarrage (redémarrer après modification YAML).
Le programme ne modifie ni profil de ventilation ni mode énergétique.
Dépendances : ROS Humble, python3-psutil, jetson-stats/jtop installé
sur la Jetson (service jtop actif), déjà présents sur Qbo.

## Essais
Depuis qbo_ws/src/qbo_driver :
```bash
python3 -m unittest discover -s test -p 'test_orin*.py' -v
```
Tests portables : nombres invalides, seuils, tachymètre, fenêtres,
fraîcheur/reconnexion, compatibilité des callbacks, données absentes.
Les tests de callbacks utilisent des objets simulés ROS/jtop/psutil.
Ils ne remplacent pas un essai du vrai executor Humble ni du service jtop.

Sur Qbo, arrêter le précédent node, rebuild qbo_driver, sourcer
install/setup.bash, puis :
```bash
ros2 launch qbo_driver orin_diagnostics.launch.py
```
Autre terminal :
```bash
ros2 param dump /OrinA608Diag_node
timeout 8s ros2 topic echo /diagnostics --once
timeout 12s ros2 topic hz /diagnostics
```
Attendus après démarrage : 6 groupes, 1 Hz, valeurs cohérentes avec
jtop, FAN RPM réel, aucune alerte persistante au repos. Ctrl+C propre.
Ne pas simuler de panne en débranchant le ventilateur ni arrêter le
service jtop sur le robot juste pour les tests unitaires.

## Correctif de validation Humble (20/12/2026)

- Colcon 0.19.0 / setuptools 80.9.0 : options historiques
  `--editable` et `--uninstall` non reconnues. Sur Qbo, installation
  isolée de setuptools 79.0.1 dans
  `~/.local/qbo-build/setuptools79`, utilisée uniquement pour compiler
  via `PYTHONPATH`. Après les tentatives avec/sans liens symboliques,
  déplacement des seuls répertoires build/qbo_driver et install/qbo_driver
  en sauvegarde, puis compilation réussie. Python système conservé à 80.9.0.
- Premier lancement réel : le setter ROS Humble de DiagnosticStatus.level
  attend un octet sous forme de bytes, pas un entier. Conversion à la
  frontière ROS dans _summary, tout en conservant des niveaux numériques
  pour les calculs internes.
- Le double de test refuse maintenant les entiers comme Humble. Ajout
  d'un test conditionnel utilisant les vrais DiagnosticStatusWrapper et
  la sérialisation de DiagnosticArray (OK/WARN/ERROR) si ROS est installé.
  Les entrées jtop restent simulées. L'intégration au lancement doit
  être revalidée sur Qbo.

- Le premier essai du nouveau test sur Qbo a déclenché une assertion C
  lors de la sérialisation directe d'une sous-classe DiagnosticStatusWrapper.
  Le test utilise désormais directement Updater.publish de Humble, qui
  copie les champs dans un message DiagnosticStatus concret. Le transport
  simulé sérialise le véritable tableau. Correction du test uniquement ;
  le contrôleur est inchangé.

## Premier relevé fonctionnel sur Qbo (20/12/2026)

- 16/16 tests réussis, y compris le vrai message ROS 2 Humble.
- Six groupes publiés ; cadence 1,000 Hz, dispersion 0,13–0,15 ms.
  Jtop Fresh, âge 0,88 s, puissance 7,6 W (moyenne 7,1 W),
  CPU 52,6 °C, GPU 49,2 °C, RAM 12,5 %, GPU 0 %, SWAP 0 %,
  stockage 4,6 % utilisé, interface Wi-Fi active.
- Réserve : Fan/RAM/CPU WARN, PWM 25 %, RPM et profil indisponibles.
  L'API jtop Fan hérite de GenericInterface et expose items() sans
  hériter de dict. L'adaptateur rejetait donc le retour réel. Corrigé
  en normalisant les objets à interface items(). Test de régression
  du worker utilisant un objet similaire au Fan de jtop.
- Revalidation du tachymètre réel requise avant clôture. Aucune
  modification de la régulation du ventilateur.

## Clôture de la validation fonctionnelle (20/12/2026)

Révision testée : 32dd374 (adaptateur Fan). L'utilisateur confirme :
- 17/17 tests réussis sous l'environnement Qbo, en 0,180 s, dont
  sérialisation des messages avec le vrai diagnostic_updater Humble.
- PWM 25 %, tachymètre 1 769 tr/min, profil quiet, contrôle close_loop,
  état Fan running. La réserve de télémétrie du ventilateur est levée.
- Contrôleur en fonctionnement simultané avec Pico TTS ; aucun
  dysfonctionnement signalé pendant l'essai nominal.

Bilan : correctifs fonctionnels validés, intégration dans main.
Réserves : pannes réelles jtop/ventilateur non provoquées, tenue longue
durée et charge maximale non qualifiées, seuils de supervision à
réévaluer au besoin sous charge. Aucun essai de sécurité thermique
ni de régulation n'est revendiqué. La supervision est en lecture seule.
