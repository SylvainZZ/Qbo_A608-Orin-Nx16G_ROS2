#!/usr/bin/env bash
# Final SBE qualification. Source tests use temporary fixtures (no real
# launch/actuation); installed checks are passive or synthetic AIML text.
set -euo pipefail
export PYTHONDONTWRITEBYTECODE=1
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root"

fail() {
    printf '\n===== RESULT =====\nFAIL\nFirst cause: %s\n' "$1" >&2
    exit 1
}
trap 'fail "Interrupted by operator"' INT TERM
step() {
    local title="$1"
    shift
    printf '\n===== %s =====\n' "$title"
    if "$@"; then printf '%s: PASS\n' "$title"; else fail "$title"; fi
}
suite() {
    local pkg="$1"
    shift
    (cd "$root" && PYTHONPATH="$root/$pkg:$root/$pkg/test${PYTHONPATH:+:$PYTHONPATH}" python3 -m unittest "$@" -q)
}
# Only these tests are pure/mocked source checks. Do not execute legacy
# live test_diag.py, the monitor-only test tools or lint-only ament tests.
bringup_suite() {
    suite qbo_bringup test_boot_claim test_manager_lock test_minimal_bootstrap \
        test_profile_process test_profile_readiness test_manager_process_policy test_dependency_supervision
}
driver_suite() {
    suite qbo_driver test_aiml_source_provenance test_dialogue_turn test_aiml_contract \
        test_aiml_operational test_aiml_runtime_v2 test_listen_contract
}
social_suite() {
    local files=() f
    for f in "$root"/qbo_social/test/test_*.py; do
        case "$(basename "$f")" in
            test_copyright.py|test_flake8.py|test_pep257.py) continue ;;
        esac
        f="$(basename "$f" .py)"
        files+=("$f")
    done
    suite qbo_social "${files[@]}"
}
param_equals() {
    local value
    value="$(timeout 20s ros2 param get "$1" "$2")" || return 1
    printf '%s %s: %s\n' "$1" "$2" "$value"
    [[ "$value" == "$3" ]]
}
services_active() {
    local service
    for service in qbo_social_energy.service qbo_bringup.service qbo_interface.service; do
        printf '%s: ' "$service"
        systemctl is-active "$service" || return 1
    done
}
tracked_clean() {
    git diff --quiet --ignore-submodules=all &&
        git diff --cached --quiet --ignore-submodules=all
}

printf '===== QBO SBE — FINAL REGRESSION / REAL ROS + SOURCE TESTS =====\n'
printf 'UTC: %s\n' "$(date -u +%FT%TZ)"
printf 'Robot on charger, immobilized; no speech during quiet window.\n'
printf 'No profile/electrical command, threshold change, reboot or transcript subscription.\n'
git log -1 --oneline
step 'No tracked local source changes (submodules excluded)' tracked_clean
untracked="$(git ls-files --others --exclude-standard | wc -l)"
printf 'Untracked nonignored paths: %s (inspect locally; never add them automatically)\n' "$untracked"
step 'Three services active' services_active
step 'SBE source replay' social_suite
step 'Bringup source process/fixture tests' bringup_suite
step 'Driver provenance, typed contract and ASR fixtures' driver_suite
step 'Web profile interlock fixture tests' suite qbo_interface test_sbe_interlock
step 'Real AIML service / synthetic text' ros2 run qbo_social dialogue_contract_check --wait-ready 180

step 'Runtime quiet window (60 s)' ros2 run qbo_social energy_runtime_check \
    --seconds 60 --expect-operating --expect-voice --expect-dialogue \
    --expect-dialogue-session --expect-dialogue-memory --expect-recharge-followup --wait-ready 180
step 'WARNING startup threshold restored' param_equals /qbo_arduqbo/battery_ctrl warn_battery_level 'Double value is: 12.2'
step 'Critical threshold unchanged' param_equals /qbo_arduqbo/battery_ctrl error_battery_level 'Double value is: 11.5'
step 'Energy announcement test disabled' param_equals /qbo_social_behavior_engine energy_announcement_test_enabled 'Boolean value is: False'
step 'Dialogue test disabled' param_equals /qbo_social_behavior_engine dialogue_test_enabled 'Boolean value is: False'
step 'Transcript logging disabled' param_equals /qbo_listen log_transcripts 'Boolean value is: False'
step 'Blocking TTS playback contract' param_equals /qbo_tts_pico block_on_call 'Boolean value is: True'
step 'Three services still active' services_active
printf '\n===== RESULT =====\nPASS\n'
printf 'No natural low-battery, actual reminder expiry, physical inhibition or charge current inferred.\n'
