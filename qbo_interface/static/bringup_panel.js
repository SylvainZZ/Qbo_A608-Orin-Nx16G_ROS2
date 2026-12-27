/* Presentation of the passive Bringup view; transport and ROS unchanged. */

function isBringupDiagnostic(entry) {
    if (entry.hardware_id === 'qbo_bringup_manager' && entry.name === 'qbo_bringup/manager') return true;
    const match = /^qbo_bringup\/profile\/([A-Z][A-Z0-9_]*)$/.exec(entry.name);
    return !!match && entry.hardware_id === match[1].toLowerCase();
}

const bringupLabels = {
    MISSING: ['Non reçu', 'missing'],
    STALE: ['Périmé', 'stale'],
    INVALID: ['Indéterminé', 'invalid'],
    IDLE: ['IDLE', 'ok'],
    ACTIVE: ['ACTIF', 'ok'],
    TRANSITION: ['TRANSITION', 'warn'],
    ERROR: ['ERROR', 'error'],
    UNKNOWN: ['Inconnu', 'missing'],
    NOT_TRACKED: ['Non suivi', 'missing'],
    DISABLED: ['DISABLED', 'missing'],
    STOPPED: ['STOPPED', 'missing'],
    STARTING: ['STARTING', 'warn'],
    STOPPING: ['STOPPING', 'warn'],
    RUNNING: ['RUNNING', 'ok'],
    OFFLINE: ['Déconnecté', 'stale'],
};

function bringupLabel(state) {
    return Object.hasOwn(bringupLabels, state) ? bringupLabels[state] : bringupLabels.UNKNOWN;
}

function updateBringupPanel(view, diagnostics) {
    const panel = document.getElementById('bringupPanel');
    panel.classList.remove('diag-offline');
    const status = document.getElementById('bringupState');
    const [label, cls] = bringupLabel(view?.state ?? 'MISSING');
    status.className = 'diag-pill diag-' + cls;
    status.textContent = label;
    const native = view?.native_state ? ' · Diagnostic : ' + view.native_state : '';
    const age = Number.isFinite(view?.age_s) ? ' · Âge : ' + view.age_s.toFixed(1) + ' s' : '';
    document.getElementById('bringupNotice').textContent =
        (view?.reason ?? 'Aucun diagnostic du manager reçu.') + native + age;
    document.getElementById('bringupCount').textContent =
        Number.isInteger(view?.running_count) && Number.isInteger(view?.available_count)
            ? view.running_count + ' / ' + view.available_count : '--';

    const rows = Array.isArray(view?.profiles) ? view.profiles : [];
    const markup = rows.map(row => {
        const [text, color] = bringupLabel(row.state);
        return `<div class="bringup-row">
            <div class="bringup-row-heading"><strong>${escapeHtml(row.name)}</strong>
            <span class="diag-pill diag-${color}">${text}</span></div>
            ${row.reason ? `<p class="diag-meta">${escapeHtml(row.reason)}</p>` : ''}
        </div>`;
    }).join('');
    replaceDiagnosticMarkup(document.getElementById('bringupRows'), markup ||
        '<p class="diag-meta">Inventaire des profils non reçu.</p>');

    const entries = Array.isArray(diagnostics?.entries) ? diagnostics.entries.filter(isBringupDiagnostic) : [];
    replaceDiagnosticMarkup(document.getElementById('bringupRaw'), entries.length
        ? diagnosticDetails({entries, missing: []})
        : '<p class="diag-meta">Aucun diagnostic natif Bringup reçu.</p>');
}

function markBringupOffline(message) {
    document.getElementById('bringupPanel').classList.add('diag-offline');
    const status = document.getElementById('bringupState');
    status.textContent = 'Non actualisé';
    status.className = 'diag-pill diag-stale';
    document.getElementById('bringupNotice').textContent =
        message + ' Les éventuels détails natifs ci-dessous sont historiques.';
    document.getElementById('bringupCount').textContent = '--';
    replaceDiagnosticMarkup(document.getElementById('bringupRows'), '');
    document.getElementById('sbeStatus').textContent = 'Non actualisé';
    updateProfileService(null);
}

// STATUS is a separate, explicit read-only consultation. Its last result
// is never used to overwrite live diagnostic rows, counts or timestamps.
let discoveredService = null;
let localStatusPending = false;
const statusProfileNames = new Set([
    'MINIMAL', 'VISION', 'VOICE_INPUT', 'VOICE_OUTPUT', 'CONVERSATION_ENGINE'
]);

function syncStatusButton() {
    document.getElementById('statusQueryButton').disabled = localStatusPending ||
        discoveredService?.available !== true || discoveredService?.busy === true;
}

function updateProfileService(service) {
    discoveredService = service ?? null;
    const badge = document.getElementById('profileServiceState');
    if (service?.available === true) {
        badge.textContent = service.busy ? 'Découvert · Occupé' : 'Découvert';
        badge.className = 'diag-pill diag-' + (service.busy ? 'warn' : 'ok');
    } else {
        badge.textContent = service?.available === false ? 'Non découvert' : 'Inconnu';
        badge.className = 'diag-pill diag-missing';
    }
    syncStatusButton();
}

async function requestProfileStatus() {
    const profile = document.getElementById('statusProfile').value;
    if (!statusProfileNames.has(profile) || localStatusPending ||
        discoveredService?.available !== true || discoveredService?.busy === true) return;
    localStatusPending = true;
    syncStatusButton();
    const result = document.getElementById('statusQueryResult');
    result.textContent = 'Consultation de ' + profile + '…';
    const abort = new AbortController();
    const timer = setTimeout(() => abort.abort(), 6000);
    try {
        const response = await fetch('/api/profiles/status', {
            method: 'POST',
            headers: {'Content-Type': 'application/json'},
            body: JSON.stringify({profile}),
            signal: abort.signal,
            cache: 'no-store'
        });
        const data = await response.json();
        if (data.profile !== profile || data.action !== 'STATUS') throw Error('Réponse inattendue');
        const time = new Date().toLocaleTimeString('fr-FR');
        let text = time + ' — ' + profile + ' : ';
        if (response.ok && data.outcome === 'response') {
            const names = ['STOPPED', 'STARTING', 'RUNNING', 'STOPPING', 'ERROR'];
            const state = Number.isInteger(data.profile_state) && names[data.profile_state]
                ? names[data.profile_state] : 'Inconnu';
            text += (data.success === true ? 'Réponse reçue' : 'Refus du manager') +
                ' — ' + state + ' (code ' + data.profile_state + ')\n' + data.message;
            text += '\nactive_nodes (profils suivis) : ' +
                (Array.isArray(data.active_nodes) && data.active_nodes.length ? data.active_nodes.join(', ') : '—');
            text += '\nfailed_nodes : ' +
                (Array.isArray(data.failed_nodes) && data.failed_nodes.length ? data.failed_nodes.join(', ') : '—');
        } else {
            text += 'Consultation non aboutie (HTTP ' + response.status + ') — ' + data.message;
        }
        result.textContent = text;
    } catch (error) {
        result.textContent = profile + ' : consultation indisponible ou délai dépassé. Aucun réessai automatique.';
    } finally {
        clearTimeout(timer);
        localStatusPending = false;
        syncStatusButton();
    }
}
