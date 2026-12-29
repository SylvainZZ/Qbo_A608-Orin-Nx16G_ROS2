# Avertissement batterie dynamique — qualification SBE D6.5

Le contrôleur lisait warn_battery_level et error_battery_level au
démarrage, sans callback de validation : un get/set ROS à chaud ne
garantissait donc pas que le diagnostic utilisait la nouvelle valeur.

## Modification ciblée

warn_battery_level est maintenant lu dans le magasin de paramètres
ROS lors de chaque diagnostic. Le callback on-set ne modifie aucun
état avant commit ; il valide uniquement les demandes. Un double fini
dans [valeur de démarrage, max(valeur de démarrage, nominal + 1 V)]
est accepté. Cette borne est une limite logicielle d'essai, pas une
tension admissible de batterie ou de chargeur. Aucune valeur de
configuration de démarrage n'est changée. Avec la configuration
actuelle : baseline 12,20 V, limite logicielle 14,20 V, erreur 11,50 V.
La demande de baisse sous la baseline et toute demande de modification
à chaud de error_battery_level sont refusées.

Le relèvement est effectif seulement si charge_mode=4 et External
Power=False ; le seuil de démarrage s'applique sur alimentation
extérieure déclarée, y compris FULL, et lorsque le mode est inconnu
ou contradictoire. Cela préserve les diagnostics de charge et évite
un faux conflit FULL/LOW créé par l'essai. Une véritable tension faible
ou critique reste traitée avec les seuils de démarrage. L'erreur
Power PC Off et la priorité critique restent inchangées. Aucun
accès supplémentaire à QBoard3, firmware, seuil matériel, filtre ou
valeur mesurée modifiés.

Le diagnostic Battery Status publie Warning Threshold V (effectif),
Warning Threshold Requested V, Warning Threshold Baseline V,
Warning Threshold Limit V, Critical Threshold V, Warning Threshold
Valid et Warning Threshold Override. Repli visible sur la valeur de
démarrage si lecture invalide. Aucun changement de configuration
YAML, de corpus AIML ou de politique du SBE.

22 vérifications de la politique pure C++ PASS avec g++ -std=c++14.
ROS 2 et cartes physiques non disponibles dans l'environnement
de développement : compilation du package qbo_arduqbo et
vérification paramètre/diagnostic sur Qbo restent nécessaires.

## Qualification

Installer qbo_arduqbo sans symlink, sur robot immobilisé et chargeur,
avec arrêt maîtrisé SBE/Bringup avant compilation et reboot après
succès pour retrouver les profils autonomes. Voir COMMANDES_TERMINAL
dans qbo_social. Le nouveau probe --raise-warning effectue un
relèvement explicite et borné sur batterie NORMAL, vérifie le
diagnostic et le SBE, puis restaure avec lecture de paramètre
et diagnostic, y compris en cas de Ctrl+C ordinaire. Ne jamais
modifier le seuil critique ni persister le relèvement. Si processus
tué brutalement, DDS/service indisponible ou restauration non
confirmée, remettre la valeur de démarrage par commande ROS et
vérifier le diagnostic, ou redémarrer après remise sur chargeur.
Ne jamais lancer plusieurs qualifications ou modifier le paramètre
en parallèle de ce probe.

L'essai utilise tension et drapeaux réellement mesurés, mais
avertissement logiciel provoqué. Le rapport identifie l'épisode
et l'échange ; garder la trace locale pour ne pas assimiler cette
classification à un état faible naturel. Les bases existantes et
l'historique restent inchangés ; aucune transposition d'un délai
utilisateur en seuil matériel.
