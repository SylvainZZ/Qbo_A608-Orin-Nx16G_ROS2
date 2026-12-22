# QBoard2 — Phase 2C.3 : réglage visuel et interruptions
22 décembre 2026 — feat/qboard2-audit. Firmware V3 RC1 inchangé.

## Réglage initial à valider sur Qbo

| Paramètre TTS | 2C.2 | 2C.3 |
|---|---:|---:|
| mouth_animation_offset_ms | 0 | 200 |
| mouth_animation_attack_ms | 60 | 80 |
| mouth_animation_release_ms | 120 | 180 |

Animation toujours opt-in. Le retard configurable (0 à 500 ms)
décale l'animation relativement au lancement du processus audio,
jamais le son. Pas de mesure du buffer PulseAudio ou de synchronisation
phonétique. En fin de lecture, la bouche ferme la session immédiatement,
même si des fenêtres décalées restent à émettre. Fenêtres 40 ms,
hystérésis 2 dB et motifs firmware inchangés. Le lissage est asymétrique
pour conserver les syllabes et calmer les fermetures. Les couleurs du
nez sont un sujet d'optique distinct (filtre du capot, non corrigé ici).

## Sessions et interruptions

L'identifiant monotone BEGIN doit être postérieur à la création du
coordinateur et récent (100 ms maximum, même si stamp renouvelé).
Un redémarrage du nœud ne permet donc pas de rejouer un ancien BEGIN.
Une réponse d'armement ambiguë conserve le propriétaire pour autoriser
END, sans lease autorisant LEVEL. Défaut transport ou perte de lease
interdit toute reprise de l'ancienne session. Aucun réarmement implicite.
END avec ACK confirme la commande, pas l'état optique ; sinon
le watchdog firmware (300 ms depuis la dernière trame valide) protège
l'animation armée. L'arrêt normal restaure le masque manuel.
Le watchdog ne protège pas un masque manuel statique.

Le thread visuel observe directement l'arrêt TTS, l'annulation et
le délai de requête ; les attentes sont interruptibles. END utilise
son propre jeton, l'audio n'en dépend pas. La publication /tts_active
repasse false avant la jointure du thread. La jointure présuppose
les appels locaux ROS non bloquants hors attente du future, bornée
à 75 ms. L'échec audio n'est pas masqué par l'état visuel.
Nouveaux diagnostics : réglages, nombre attendu, nombre restant
hors frames sautées (non émis ou sans ACK), résultat END
(Not needed, ACK, Unconfirmed). ACK et skips mis à jour en cours
de lecture ; état Interrupted si requête annulée ou lecture interrompue.
Pas d'auto-reconnexion du port série implémentée ici ; vérifier
redémarrage du nœud tête et reprise à la phrase suivante.

## Recette Jetson

1. Recompiler qbo_arduqbo et qbo_driver; qbo_msgs inchangé.
   Exécuter les 8 CTest fonctionnels et test_tts*.py (66 tests).
2. Profil qboards_head_v3_controls_bench.yaml, base désactivée,
   masque manuel nul; TTS avec mouth_animation_enabled:=true.
   Trois phrases courtes/longues, deux appels consécutifs,
   vérifier rythme, départ et fin visuels. Comparer 200 ms puis
   100 ou 300 ms si nécessaire, sans changer l'audio.
3. Pendant une longue phrase, Ctrl+C sur le nœud tête uniquement :
   audio continue, aucune reprise de session, WARN visuel si
   erreur détectée; relancer tête après phrase, vérifier une
   nouvelle phrase. Ne pas débrancher les câbles USB.
4. Ctrl+C sur TTS pendant une phrase : vérifier fin de l'animation
   (END si possible, watchdog sinon) et absence de réarmement.
   Relancer TTS, nouvelle phrase et contrôle diagnostics.
5. Contrôler que nez/masque manuel, tests de LED et refus de
   trames appartenant à une autre session ne régressent pas,
   sans faire les tests LED pendant la parole.
   Vérifier /tts_active et diagnostics. Ne pas activer par défaut
   avant validation matérielle.

Résultats hôte : test natif coordinateur réussi (restart, BEGIN
ré-estampillé, ACK ambigu, perte transport) ; 66 tests TTS découverts,
59 réussis et 7 ignorés faute de ROS 2. Validation physique à réaliser.
Les empreintes et témoins exacts du code TTS dans le référentiel
AIML sont actualisés sans modification des règles ou de l'environnement.
SBE, Listen, AIML, firmware et paramètres de lecture audio inchangés.

## Clôture sur Qbo — 22 décembre 2026

Commit testé c6f6c66 : compilation et 8/8 CTest fonctionnels, 66/66
tests Python TTS confirmés par Sylvain sur la cible (les 7 tests ROS
ignorés sur l'hôte sont inclus dans ce total cible).

Essai A : session 14597936497931, 160 fenêtres prévues, 156 ACK,
0 sauts dus au retard, 4 non émises ou non acquittées en fin de lecture.
La progression intermédiaire est 13, 38, 63, 88, 113, 138 ACK.
L'écart terminal de 4 fenêtres est cohérent avec la fermeture à fin
audio et le décalage 200 ms ; pas de preuve de perte transport.
END ACK, Finished, pas d'erreur, session 0, armed false, watchdog false,
0 rejet de session. Visuellement très satisfaisant (retour Sylvain).
Retenir 200/80/180 ms ; aucune nouvelle modification de l'enveloppe.

Essai B : session 14621843919387, 203 fenêtres prévues, 46 ACK,
0 saut, 157 restantes. Lors de l'arrêt volontaire du nœud tête :
Failed, animation service unavailable; END: animation service
unavailable, END Unconfirmed, diagnostic Mouth animation degraded
(audio independent). Le retour matériel n'est alors plus disponible :
on ne déduit pas le watchdog d'un diagnostic absent. Sylvain confirme
l'absence de problème lors de l'interruption de la parole.
Le fichier ne contient ni réponse du service TTS ni traces après
redémarrage ; pas de latence instrumentée ni de preuve de retour
au repos par watchdog pour cet essai précis.

Essai C : interruption et validation fonctionnelle des trois essais
rapportées par Sylvain ; pas de trace spécifique du redémarrage TTS
dans le fichier transmis. Ne pas inventer un ACK END ou une durée
de watchdog pour cet essai. Les essais du watchdog sur banc direct
et ROS (phases 1 et 2B) restent la référence instrumentée.

Aucun échec de test bloquant. Clôture acceptée par Sylvain.
Le profil complémentaire qbo_tts_pico_head_v3.yaml active uniquement
l'animation sur installation V3. Les paramètres génériques restent
opt-in ; aucun bringup ni SBE modifié. Voir le bilan consolidé
qbo_arduqbo/docs/audit_qboard2_final.md.
