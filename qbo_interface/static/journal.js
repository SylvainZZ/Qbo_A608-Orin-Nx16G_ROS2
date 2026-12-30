/* Qbo journal: read-only, no local storage and no automatic private text. */
(() => {
    'use strict';
    const get = id => document.getElementById(id);
    const box = get('logContainer'), filter = get('journalFilter'), exchange = get('journalExchange');
    const refresh = get('journalRefresh'), reveal = get('journalReveal'), copy = get('journalCopy');
    const clear = get('journalClear'), notice = get('journalNotice');
    if (!box || !filter || !exchange) return;
    const lan = window.location.protocol === 'https:';
    const selected = new Set();
    let live = [], recent = [], detail = [], showText = false, online = false;
    let busy = false, generation = 0, lastRead = 0, truncated = false;
    let historyState = lan ? 'Mémoire : en attente.' : 'Mémoire privée : connexion HTTPS requise.';
    const labels = {
        kind: 'type échange', state: 'état', mode: 'mode', candidate: 'candidat', reason: 'raison',
        recommendation: 'recommandation', decision_context: 'contexte décision', confidence: 'confiance ASR', reply_class: 'classe AIML',
        result: 'résultat', intent_id: 'intention AIML', aiml_reason: 'raison AIML',
        applied: 'résultat admis', requested_delay_s: 'délai demandé (s)',
        followup_scheduled_delay_s: 'délai planifié (s)', followup_requested_delay_s: 'délai suivi demandé (s)',
        followup_remaining_s: 'reste observé (s)', followup_state: 'suivi', followup_reason: 'raison suivi',
        battery_voltage_v: 'batterie (V)', jetson_vdd_in_w: 'Jetson VDD_IN (W)',
        jetson_tj_c: 'TJ (°C)', source: 'source énergie', reason_codes: 'causes',
        episode_id: 'épisode', reply_exchange_id: 'réponse corrélée'
    };
    const field = (tag, text, cls) => {
        const node = document.createElement(tag);
        node.textContent = text;
        if (cls) node.className = cls;
        return node;
    };
    const date = event => {
        if (!event.time) return 'Date non qualifiée';
        const d = new Date(event.time);
        return Number.isFinite(d.getTime()) ? d.toLocaleString('fr-FR') : 'Date non qualifiée';
    };
    function metadata(event) {
        return Object.entries(event.details || {}).filter(([key, value]) => key in labels && value !== null)
            .map(([key, value]) => labels[key] + ' : ' + (Array.isArray(value) ? value.join(', ') : String(value))).join(' · ');
    }
    function visible() {
        // Per-exchange insertion order is authoritative if UTC changed.
        const items = exchange.value ? detail : [...live, ...recent].sort((a, b) =>
            (a.time || '9999').localeCompare(b.time || '9999'));
        return items.filter(e => filter.value === 'ALL' || e.category === filter.value ||
            (filter.value === 'SBE' && ['DECISION','DECISION_UNAVAILABLE'].includes(e.event)));
    }
    function controls(items = visible()) {
        reveal.disabled = !online || !lan || busy || !exchange.value || !detail.some(e => e.has_text);
        reveal.textContent = showText ? 'Masquer le texte' : 'Afficher le texte';
        refresh.disabled = !online || !lan || busy;
        copy.disabled = !online || !items.length || (selected.size > 0 && !items.some(e => selected.has(e.id)));
        clear.disabled = !selected.size;
        notice.textContent = (online ? historyState : 'Hors connexion — derniers événements techniques, texte retiré.') +
            (truncated ? ' · Fenêtre limitée aux événements les plus récents.' : '') +
            ' · ' + items.length + ' événement(s) · ' + selected.size + ' sélectionné(s)' +
            (showText ? ' · Texte privé affiché pour cet échange.' : ' · Texte masqué.');
    }
    function render() {
        const items = visible();
        const atBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 35;
        const previous = box.scrollTop;
        box.replaceChildren();
        for (const event of items) {
            const row = document.createElement('div'); row.className = 'journal-row';
            const check = document.createElement('input'); check.type = 'checkbox';
            check.checked = selected.has(event.id); check.setAttribute('aria-label', 'Sélectionner ' + event.event);
            check.addEventListener('change', () => {
                if (check.checked) selected.add(event.id); else selected.delete(event.id);
                controls();
            });
            const body = document.createElement('div'), head = document.createElement('div');
            head.className = 'journal-title';
            head.append(field('span', date(event), 'journal-time'), field('span', event.category, 'journal-tag'),
                field('strong', event.event, event.details?.result && ['FAILED','INDETERMINATE','REFUSED','INVALID_RESULT'].includes(event.details.result)
                    || event.details?.state === 'ERROR' ? 'journal-error' : ''),
                field('span', event.source, 'journal-time'));
            body.append(head);
            if (event.exchange_id) {
                const button = field('button', 'Échange ' + event.exchange_id.slice(0, 8), 'journal-tag');
                button.type = 'button';
                button.addEventListener('click', () => choose(event.exchange_id));
                body.append(button);
            }
            for (const [label, linked] of [['Épisode', event.details?.episode_id], ['Réponse liée', event.details?.reply_exchange_id]]) {
                if (linked && linked !== event.exchange_id) {
                    const button = field('button', label + ' ' + linked.slice(0, 8), 'journal-tag');
                    button.type = 'button';
                    button.addEventListener('click', () => choose(linked));
                    body.append(button);
                }
            }
            const description = metadata(event);
            if (description) body.append(field('div', description, 'journal-detail'));
            if (event.has_text) {
                body.append(field('div', showText && typeof event.text === 'string' ?
                    (event.event === 'AIML_INTENT' ? 'Entrée AIML (pas une parole) : ' :
                     event.event === 'SPEECH_INTENT' ? 'Texte demandé au TTS : ' : 'Reconnu : ') + event.text :
                    'Texte privé masqué', 'journal-private'));
            }
            row.append(check, body); box.append(row);
        }
        if (!items.length) box.append(field('div', 'Aucun événement correspondant.', 'status-dim'));
        box.scrollTop = atBottom ? box.scrollHeight : previous;
        controls(items);
    }
    function updateExchanges() {
        const current = exchange.value;
        const known = new Map();
        for (const item of recent) if (item.exchange_id) known.set(item.exchange_id, item.details?.kind || '');
        if (current && !known.has(current)) known.set(current, '');
        exchange.replaceChildren();
        const first = field('option', 'Événements récents'); first.value = ''; exchange.append(first);
        for (const [id, kind] of [...known].reverse()) {
            const option = field('option', id.slice(0, 8) + ' · ' + kind); option.value = id; exchange.append(option);
        }
        exchange.value = current;
    }
    function stripText() {
        showText = false;
        detail = detail.map(({text, ...other}) => other);
    }
    async function read(wantText = false) {
        if (!online || !lan || busy) return;
        const id = exchange.value;
        const version = ++generation;
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), 4000);
        busy = true; controls();
        try {
            const response = await fetch('/api/journal/read', {
                method: 'POST', credentials: 'same-origin', cache: 'no-store', redirect: 'error',
                headers: {'Content-Type': 'application/json'}, signal: controller.signal,
                body: JSON.stringify(id ? {exchange_id: id, show_text: wantText} : {recent: true})
            });
            const data = await response.json();
            if (version !== generation || exchange.value !== id || !online) return;
            if (!response.ok || data.outcome !== 'ok' || !Array.isArray(data.events) ||
                data.exchange_id !== (id || null) || data.text_revealed !== wantText) {
                stripText();
                if ([401, 403, 503].includes(response.status)) {
                    recent = []; detail = []; selected.clear(); updateExchanges();
                }
                historyState = response.status === 503 ? 'Mémoire absente ou indisponible — journal technique actif.' :
                    'Lecture de la mémoire indisponible.';
                return;
            }
            // Never retain unexpected text on a metadata-only response.
            const rows = wantText ? data.events : data.events.map(({text, ...row}) => row);
            if (id) { detail = rows; showText = wantText; }
            else { recent = rows; updateExchanges(); }
            truncated = data.truncated === true;
            const ids = new Set((id ? detail : [...live, ...recent]).map(e => e.id));
            for (const id of selected) if (!ids.has(id)) selected.delete(id);
            historyState = id && !detail.length ? 'Échange absent ou expiré.' : 'Mémoire : lecture seule.';
        } catch (_) {
            if (version === generation) { stripText(); historyState = 'Lecture de la mémoire indisponible.'; }
        } finally {
            clearTimeout(timer);
            busy = false; lastRead = Date.now();
            if (version !== generation && online && exchange.value) read();
            else render();
        }
    }
    function choose(id) {
        generation++; stripText(); selected.clear(); detail = []; truncated = false;
        // A recent event can point to an exchange not in the options after a refresh.
        if (id && !Array.from(exchange.options).some(o => o.value === id)) {
            const option = field('option', id.slice(0, 8)); option.value = id; exchange.append(option);
        }
        exchange.value = id;
        render(); read();
    }
    filter.addEventListener('change', () => { selected.clear(); render(); });
    exchange.addEventListener('change', () => choose(exchange.value));
    refresh.addEventListener('click', () => { stripText(); render(); read(); });
    reveal.addEventListener('click', () => {
        if (showText) { stripText(); render(); }
        else if (exchange.value && !busy) read(true);
    });
    clear.addEventListener('click', () => { selected.clear(); render(); });
    copy.addEventListener('click', async () => {
        const items = visible().filter(e => !selected.size || selected.has(e.id));
        if (!online || !items.length) return;
        const lines = ['Qbo — trace en lecture seule (horodatage UTC si qualifié)'];
        for (const e of items) {
            lines.push([e.time || 'UTC non qualifié', e.category, e.event, e.source,
                e.exchange_id ? 'exchange=' + e.exchange_id : '',
                e.turn_id ? 'turn=' + e.turn_id : '', e.reply_to ? 'reply_to=' + e.reply_to : '',
                metadata(e), showText && typeof e.text === 'string' ? 'Texte (' + e.event + ') : ' + e.text :
                    e.has_text ? '[texte masqué]' : ''].filter(Boolean).join(' | '));
        }
        try {
            await navigator.clipboard.writeText(lines.join('\n'));
            notice.textContent = items.length + ' événement(s) copié(s)' + (showText ? ' (texte privé inclus).' : ' (sans texte privé).');
        } catch (_) { notice.textContent = 'Copie refusée par le navigateur.'; }
    });
    function offline() {
        generation++; online = false; stripText(); recent = []; detail = [];
        selected.clear(); exchange.value = ''; updateExchanges(); render();
    }
    get('maintenanceLock')?.addEventListener('click', offline);
    window.addEventListener('pagehide', offline);
    window.qboJournal = {
        update(rows) {
            const changed = !online || JSON.stringify(live) !== JSON.stringify(rows);
            online = true; live = rows;
            if (changed) render();
            // Metadata only; suspend refresh while inspecting a specific exchange.
            if (lan && !exchange.value && !busy && !document.hidden && Date.now() - lastRead >= 5000) read();
        },
        offline
    };
    render();
})();
