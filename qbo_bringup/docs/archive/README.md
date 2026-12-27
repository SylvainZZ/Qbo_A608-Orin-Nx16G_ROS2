# Archives documentaires — 26 décembre 2026

Ces fichiers conservent **intégralement** les anciennes procédures du commit testé f5f05a6 avant consolidation. Ils ne sont plus les instructions d'exploitation. Ils peuvent contenir des exemples obsolètes (FULL, SMACH, anciennes commandes d'installation ou d'activation systemd, orchestration SBE ancienne). Ne pas les appliquer sur Qbo. Les liens internes historiques peuvent pointer vers l'ancienne disposition ; le dépôt permet de retrouver l'état d'origine au commit de référence.

| Archive | Fichier historique |
|---|---|
| [README-legacy.md](README-legacy.md) | README.md |
| [systemd-readme-legacy.md](systemd-readme-legacy.md) | Readme.md |
| [INSTALLATION_CHECKLIST-legacy.md](INSTALLATION_CHECKLIST-legacy.md) | INSTALLATION_CHECKLIST.md |
| [INTEGRATION_GUIDE-legacy.md](INTEGRATION_GUIDE-legacy.md) | INTEGRATION_GUIDE.md |
| [Systemd_setup-legacy.md](Systemd_setup-legacy.md) | Systemd_setup.md |

Documentation opérationnelle : [README.md](../../README.md), [AUDIT.md](../../AUDIT.md), [Systemd_setup.md](../../Systemd_setup.md). Les documents matériels FR/EN et RealSense D435 restent conservés à la racine du package avec leur contexte historique.

## Outils historiques archivés — 27 décembre 2026

- [qbo_profile.sh.txt](legacy-tools/qbo_profile.sh.txt) : ancien CLI, références à FULL et profils historiques.
- [test_bringup_manager.py.txt](legacy-tools/test_bringup_manager.py.txt) : ancien scénario actif START/STOP/RESTART.

Les deux fichiers conservent le contenu historique à l'identique, en tant
que texte d'archive hors du package Python. Ne pas les utiliser comme
tests de la version actuelle. Les chemins cités dans les anciens rapports
correspondent à l'état d'origine. Les tests de politique du manager et les
probes qualifiés dans `test/` et `scripts/` sont conservés ; suivre le
[README opérationnel](../../README.md).
