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
}
