# qbo_interface — Interface homme-machine Qbo

**Statut : package réservé, sans node ni serveur web actif.**

Pendant la phase 2B de l'audit bringup, l'ancienne interface de supervision liée à SMACH et son orchestrateur ont été retirés. Leur historique reste disponible dans Git (référence initiale 39f56a4). Le package ament_python, son marqueur de ressource et ses tests sont conservés pour une future interface indépendante.

Le dashboard actuellement utilisé reste inchangé dans [qbo_social/qbo_social/app_qbo.py](../qbo_social/qbo_social/app_qbo.py), avec ses ressources statiques. Il n'est pas encore migré ni démarré par systemd.

## Orientation de la future interface

- Supervision des diagnostics et des capacités techniques.
- Demandes de profils via le service existant /qbo_bringup/manage_profile.
- Fonctionnement en maintenance indépendamment du SBE.
- Distinction claire entre commandes techniques et demandes comportementales.
- Accès réseau et commandes sécurisés avant mise en service permanente.

La future interface ne doit pas créer un deuxième gestionnaire de processus. Les détails et le protocole de qualification seront définis dans la phase 4 de l'audit.

Voir [AUDIT.md](../qbo_bringup/AUDIT.md) pour les décisions, mesures terrain et étapes de validation.
