/* Native ROS diagnostics: presentation only, no service or publisher. */

// Presentation catalogue, not a profile inventory or a list of active nodes.
// Known task names come from the producers; retain the complete native name
// and hardware_id for every received entry (including unknown producers).
const diagnosticCatalogue = [
    {id: 'electronics', title: 'ÉLECTRONIQUE & CONTRÔLEURS', controllers: [
        ['System', 'System / Arduqbo', ['Arduqbo Status']],
        ['Qboard_1', 'Qboard_1', ['Base Status', 'Sensors Status']],
        ['Qboard_3', 'Qboard_3', ['Battery Status']],
        ['Qboard_4', 'Qboard_4', ['IMU Status']],
        ['Qboard_5', 'Qboard_5', ['Nose Status', 'Mouth Status']],
        ['LCD', 'LCD', ['LCD Status']],
    ]},
    {id: 'head', title: 'PAN & TILT', controllers: [
        ['qbo_dynamixel', 'qbo_dynamixel', ['head_pan_joint', 'head_tilt_joint']],
    ]},
    {id: 'jetson', title: 'JETSON ORIN NX', controllers: [
        ['orin-nx-16g', 'orin-nx-16g', [
            'A608 Power', 'A608 Temp', 'A608 Fan/RAM/CPU', 'A608 Network',
            'A608 Storage', 'A608 System',
        ]],
    ]},
    {id: 'vision', title: 'VISION', controllers: [
        ['qbo_vision', 'face_tracker', ['face_tracker']],
        ['face_recognition', 'face_recognition', ['Face Recognition Status']],
    ]},
    {id: 'audio', title: 'AUDIO & CONVERSATION', controllers: [
        ['2886:001a', 'qbo_respeaker', ['qbo_respeaker: USB']],
        ['qbo_listen', 'qbo_listen', ['qbo_listen']],
        ['PicoTTS', 'PicoTTS', ['TTS Status']],
        ['AIML', 'AIML', [['AIML Status', 'AIML V2 Status']]],
    ]},
];

const diagnosticStateLabels = [
    ['ERROR', 'ERROR', 'error'],
    ['WARN', 'WARN', 'warn'],
    ['STALE', 'STALE', 'stale'],
    ['INVALID', 'INVALIDE', 'invalid'],
    ['OK', 'OK', 'ok'],
    ['MISSING', 'Non reçu', 'missing'],
];

function diagnosticTaskMatches(name, task) {
    return name === task || name.endsWith(': ' + task);
}

// diagnostic_updater publishes "Node starting up" before the regular task
// status. Archive only expired, empty-ID, OK startup notices with no values,
// corroborated by exactly one newer named hardware identity. Never merge
// cache entries or classify ordinary missing-ID diagnostics as startup notices.
function historicalStartupEntries(entries) {
    const byName = new Map();
    for (const entry of entries) {
        if (!entry.hardware_id || !entry.name) continue;
        if (!byName.has(entry.name)) byName.set(entry.name, []);
        byName.get(entry.name).push(entry);
    }
    return new Set(entries.filter(entry => {
        if (entry.hardware_id !== '' || !entry.name || entry.expired !== true ||
            entry.state !== 'STALE' || entry.level !== 0 ||
            entry.message !== 'Node starting up' ||
            !Array.isArray(entry.values) || entry.values.length !== 0) return false;
        const matches = byName.get(entry.name) || [];
        return matches.length === 1 && Number.isFinite(entry.age_s) &&
            Number.isFinite(matches[0].age_s) && matches[0].age_s < entry.age_s;
    }));
}

function buildDiagnosticGroups(entries) {
    const groups = diagnosticCatalogue.map(family => ({
        id: family.id,
        title: family.title,
        controllers: family.controllers.map(([id, title, expected]) => ({
            id, title, expected, entries: [], missing: [],
        })),
    }));
    const rowsById = new Map(groups.flatMap(family => family.controllers.map(row => [row.id, row])));
    const other = {id: 'other', title: 'AUTRES DIAGNOSTICS', controllers: []};
    const unknownById = new Map();
    const archived = historicalStartupEntries(entries);
    for (const entry of entries) {
        if (archived.has(entry)) continue;
        // Listen's hardware_id is its configured PulseAudio source pattern.
        // Match its exact native task name, not a guessed audio device ID.
        const row = entry.name === 'qbo_listen'
            ? rowsById.get('qbo_listen')
            : (entry.hardware_id === 'qbo_listen' ? undefined : rowsById.get(entry.hardware_id));
        if (row) {
            row.entries.push(entry);
            continue;
        }
        let unknown = unknownById.get(entry.hardware_id);
        if (!unknown) {
            unknown = {
                id: 'other:' + entry.hardware_id,
                title: entry.hardware_id || 'Sans hardware_id',
                expected: [], entries: [], missing: [],
            };
            unknownById.set(entry.hardware_id, unknown);
            other.controllers.push(unknown);
        }
        unknown.entries.push(entry);
    }
    if (other.controllers.length) groups.push(other);
    if (archived.size) {
        groups.push({
            id: 'startup-history', title: 'ANNONCES DE DÉMARRAGE (HISTORIQUE)',
            controllers: [{
                id: 'startup-notices', title: 'Sans hardware_id — annonces initiales',
                expected: [], entries: [...archived], missing: [], historical: true,
            }],
        });
    }

    for (const family of groups) {
        for (const row of family.controllers) {
            row.missing = row.expected.flatMap(expected => {
                const alternatives = Array.isArray(expected) ? expected : [expected];
                return row.entries.some(entry =>
                    alternatives.some(task => diagnosticTaskMatches(entry.name, task)))
                    ? [] : [alternatives.join(' / ')];
            });
        }
    }
    return groups;
}

function diagnosticState(entry) {
    return diagnosticStateLabels.some(([state]) => state === entry.state && state !== 'MISSING')
        ? entry.state : 'INVALID';
}

function diagnosticBadges(rows) {
    // All observed levels stay visible. Do not recalculate a health score,
    // modify a producer level or infer that a profile/controller is stopped.
    const counts = new Map();
    let historical = 0;
    for (const row of rows) {
        if (row.historical) {
            historical += row.entries.length;
            continue;
        }
        for (const entry of row.entries) {
            const state = diagnosticState(entry);
            counts.set(state, (counts.get(state) || 0) + 1);
        }
        counts.set('MISSING', (counts.get('MISSING') || 0) + row.missing.length);
    }
    return diagnosticStateLabels.flatMap(([state, label, cls]) => {
        const count = counts.get(state);
        if (!count) return [];
        return [`<span class="diag-pill diag-${cls}">${label}${count > 1 ? ' ×' + count : ''}</span>`];
    }).join('') + (historical
        ? `<span class="diag-pill diag-missing">Historique ×${historical}</span>` : '');
}

function diagnosticDetails(row) {
    const received = row.entries.map(entry => {
        const state = diagnosticState(entry);
        const [, label, cls] = diagnosticStateLabels.find(([name]) => name === state);
        const native = {
            0: 'OK', 1: 'WARN', 2: 'ERROR', 3: 'STALE',
        }[entry.level] ?? (entry.level == null ? 'Invalide' : String(entry.level));
        const freshness = entry.expired ? 'Périmé localement' :
            state === 'STALE' ? 'STALE émis par le producteur' : 'Reçu récemment';
        const age = Number.isFinite(entry.age_s) ? entry.age_s.toFixed(1) + ' s' : '--';
        const values = entry.values.map(pair => `<tr>
            <th scope="row">${escapeHtml(pair.key)}</th>
            <td>${escapeHtml(pair.value)}</td></tr>`).join('');
        return `<section class="diag-task">
            <div class="diag-task-heading">
                <strong>${escapeHtml(entry.name || 'Sans nom')}</strong>
                <span class="diag-pill diag-${cls}">${label}</span>
            </div>
            <div class="diag-meta">Hardware ID : ${escapeHtml(entry.hardware_id || 'Non renseigné')}</div>
            <div class="diag-meta">Niveau natif : ${escapeHtml(native)} · Âge : ${age} · ${freshness}</div>
            <p class="diag-message">${escapeHtml(entry.message || 'Sans message')}</p>
            ${values ? `<table class="diag-values" aria-label="Valeurs du diagnostic"><tbody>${values}</tbody></table>` :
                '<p class="diag-meta">Aucune valeur publiée.</p>'}
        </section>`;
    });
    const missing = row.missing.map(name => `<section class="diag-task diag-unreceived">
        <div class="diag-task-heading">
            <strong>${escapeHtml(name)}</strong>
            <span class="diag-pill diag-missing">Non reçu</span>
        </div>
    </section>`);
    const note = row.historical
        ? '<p class="diag-meta">Annonces initiales périmées, avec diagnostic identifié plus récent. Données natives conservées ci-dessous.</p>'
        : '';
    return note + [...received, ...missing].join('');
}

const diagnosticViews = new Map();

function makeDiagnosticDisclosure(title, cls, open) {
    const details = document.createElement('details');
    details.className = cls;
    details.open = open;
    const summary = document.createElement('summary');
    const heading = document.createElement('span');
    heading.className = 'diag-title';
    heading.textContent = title;
    const badges = document.createElement('span');
    badges.className = 'diag-badges';
    summary.append(heading, badges);
    const body = document.createElement('div');
    body.className = 'diag-body';
    details.append(summary, body);
    return {details, badges, body};
}

function replaceDiagnosticMarkup(element, markup) {
    // Update only changed content. Never recreate the details/summary nodes:
    // keep the user's expansion and keyboard focus across 1 Hz snapshots.
    if (element.diagnosticMarkup !== markup) {
        element.innerHTML = markup;
        element.diagnosticMarkup = markup;
    }
}

function updateDiagnosticPanels(diagnostics) {
    const root = document.getElementById('diagnosticPanels');
    const notice = document.getElementById('diagnosticNotice');
    const entries = Array.isArray(diagnostics?.entries) ? diagnostics.entries : [];
    // The dedicated Bringup panel presents its raw entries, including history.
    // Unknown or noncanonical identities remain visible here.
    const groups = buildDiagnosticGroups(entries.filter(entry => !isBringupDiagnostic(entry)));
    const stale = diagnostics?.stale_after_s;
    const evictions = diagnostics?.evictions;
    notice.textContent = Number.isFinite(stale)
        ? 'Péremption : ' + stale + ' s — niveaux des diagnostics observés.'
        : 'En attente des diagnostics.';
    if (Number.isFinite(evictions) && evictions > 0) {
        notice.textContent += ' ⚠ Cache : ' + evictions + ' éviction(s).';
    }
    root.classList.remove('diag-offline');

    for (const family of groups) {
        if (!diagnosticViews.has(family.id)) {
            const view = makeDiagnosticDisclosure(family.title, 'diag-family', false);
            view.rows = new Map();
            view.details.dataset.family = family.id;
            root.append(view.details);
            diagnosticViews.set(family.id, view);
        }
        const familyView = diagnosticViews.get(family.id);
        replaceDiagnosticMarkup(familyView.badges, diagnosticBadges(family.controllers));
        for (const row of family.controllers) {
            if (!familyView.rows.has(row.id)) {
                const view = makeDiagnosticDisclosure(row.title, 'diag-controller', false);
                view.details.dataset.controller = row.id;
                view.details.addEventListener('toggle', () => {
                    if (view.details.open && view.row) {
                        replaceDiagnosticMarkup(view.body, diagnosticDetails(view.row));
                    }
                });
                familyView.body.append(view.details);
                familyView.rows.set(row.id, view);
            }
            const view = familyView.rows.get(row.id);
            view.row = row;
            replaceDiagnosticMarkup(view.badges, diagnosticBadges([row]));
            if (view.details.open) replaceDiagnosticMarkup(view.body, diagnosticDetails(row));
        }
        const ids = new Set(family.controllers.map(row => row.id));
        for (const [id, view] of familyView.rows) {
            if (!ids.has(id)) {
                view.details.remove();
                familyView.rows.delete(id);
            }
        }
    }
    const ids = new Set(groups.map(family => family.id));
    for (const [id, view] of diagnosticViews) {
        if (!ids.has(id)) {
            view.details.remove();
            diagnosticViews.delete(id);
        }
    }
}

function markDiagnosticsOffline(message) {
    document.getElementById('diagnosticNotice').textContent = message;
    document.getElementById('diagnosticPanels').classList.add('diag-offline');
}
