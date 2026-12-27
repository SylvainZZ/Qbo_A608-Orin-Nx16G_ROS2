/* Temporary access lease. No robot command, cookie or persistent storage. */
(() => {
    'use strict';
    const keyInput = document.getElementById('maintenanceKey');
    const unlock = document.getElementById('maintenanceUnlock');
    const lock = document.getElementById('maintenanceLock');
    const badge = document.getElementById('maintenanceBadge');
    const notice = document.getElementById('maintenanceNotice');
    const controls = {START: document.getElementById('profileStart'),
        STOP: document.getElementById('profileStop'), RESTART: document.getElementById('profileRestart'),
        RECONCILE: document.getElementById('profileReconcile')};
    const select = document.getElementById('statusProfile');
    const commandNotice = document.getElementById('commandNotice');
    const commandResult = document.getElementById('commandResult');
    const lan = typeof window !== 'undefined' && window.location.protocol === 'https:';
    let token = null;
    let busy = false;
    let state = null;

    function render(message) {
        const authorized = state?.authorized === true && (lan || token !== null);
        const configured = state?.configured === true;
        badge.textContent = authorized ? 'Autorisé' : !state ? 'Inconnu' :
            !configured ? 'Non configuré' : state.lease_active ? 'Autre session' : 'Verrouillé';
        badge.className = 'diag-pill diag-' + (authorized ? 'ok' : 'missing');
        keyInput.hidden = lan;
        unlock.hidden = lan;
        if (lan) lock.textContent = "Déconnexion";
        keyInput.disabled = busy || !configured || authorized;
        unlock.disabled = busy || !configured || authorized;
        lock.disabled = busy || !authorized;
        notice.textContent = message ?? (authorized ?
            'Autorisation temporaire : ' + state.expires_in_s + ' s restantes.' :
            !state ? 'État non confirmé par le serveur.' :
            !configured ? 'Clé privée absente ou invalide sur Qbo.' :
            state.lease_active ? 'Une autre session est active ; une nouvelle authentification la révoque.' :
            'Aucune autorisation active.');
        if (commandNotice) {
            const control = state?.control || {};
            const marker = control.uncertain;
            const canCommand = !!(state?.commands_enabled && authorized && !busy &&
                control.allowed && !control.busy);
            const selected = (control.profiles || []).find(p => p.name === select.value);
            const known = selected && !['UNKNOWN','DISABLED','STARTING','STOPPING'].includes(selected.state);
            controls.START.disabled = !(canCommand && known && ['NOT_TRACKED','STOPPED'].includes(selected.state));
            controls.STOP.disabled = !(canCommand && known && ['RUNNING','ERROR','STOPPED'].includes(selected.state));
            controls.RESTART.disabled = !(canCommand && known && ['RUNNING','ERROR'].includes(selected.state));
            controls.RECONCILE.hidden = !marker;
            controls.RECONCILE.disabled = !(authorized && !busy && !control.busy &&
                marker?.profile === select.value && control.can_reconcile);
            commandNotice.textContent = marker ? 'Résultat indéterminé : consulter STATUS de ' +
                (marker.profile || 'profil inconnu') + ', vérifier les journaux puis réconcilier.' :
                !authorized ? 'Pilotage verrouillé.' :
                control.busy || busy ? 'Demande en cours…' :
                control.allowed ? 'Pilotage disponible (processus launch, pas des capacités matérielles).' :
                (control.reason || 'Service indisponible.');
        }
    }

    async function request(path, method = 'GET', body = undefined, bearer = null) {
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), path === '/api/profiles/command' ? 30000 : 5000);
        const headers = {};
        if (body !== undefined) headers['Content-Type'] = 'application/json';
        if (bearer !== null) headers.Authorization = 'Bearer ' + bearer;
        try {
            const response = await fetch(path.startsWith('/') ? path : '/api/maintenance/' + path, {
                method, headers, body: body === undefined ? undefined : JSON.stringify(body),
                credentials: lan ? 'same-origin' : 'omit', cache: 'no-store', redirect: 'error', signal: controller.signal
            });
            return {ok: response.ok, status: response.status, data: await response.json()};
        } finally {
            clearTimeout(timer);
        }
    }

    function acceptState(data) {
        if (typeof data.configured !== 'boolean' || typeof data.authorized !== 'boolean' ||
                typeof data.lease_active !== 'boolean' || typeof data.commands_enabled !== 'boolean' ||
                (data.authorized && (!Number.isInteger(data.expires_in_s) || data.expires_in_s <= 0))) {
            throw Error('État maintenance inattendu');
        }
        if (!data.authorized) token = null;
        state = data;
    }

    async function refresh() {
        if (busy) return;
        busy = true;
        try {
            const r = await request('status', 'GET', undefined, token);
            if (lan && r.status === 401) { window.location.assign('/login'); return; }
            if (!r.ok) throw Error('État indisponible');
            acceptState(r.data);
        } catch {
            token = null;
            state = null;
        } finally {
            busy = false;
            render();
        }
    }

    unlock.addEventListener('click', async () => {
        if (busy || unlock.disabled) return;
        const key = keyInput.value;
        keyInput.value = '';
        busy = true;
        render('Authentification…');
        let message;
        try {
            const r = await request('unlock', 'POST', {key});
            if (r.ok && r.data.outcome === 'unlocked' &&
                    typeof r.data.token === 'string' && /^[0-9a-f]{64}$/.test(r.data.token)) {
                token = r.data.token;
                acceptState(r.data);
            } else {
                token = null;
                acceptState(r.data);
                message = r.status === 401 ? 'Clé refusée.' :
                    r.status === 429 ? 'Attendre 2 s avant un nouvel essai.' : 'Autorisation indisponible.';
            }
        } catch {
            token = null;
            state = null;
            message = 'Authentification non confirmée. Aucun réessai automatique.';
        } finally {
            busy = false;
            render(message);
        }
    });

    lock.addEventListener('click', async () => {
        if (busy || lock.disabled || (!lan && token === null)) return;
        busy = true;
        render('Verrouillage…');
        const previous = token;
        token = null;
        let message;
        try {
            const r = await request('lock', 'POST', {}, previous);
            if (!r.ok || r.data.outcome !== 'locked') throw Error('Non confirmé');
            acceptState(r.data);
            if (lan) window.location.assign('/login');
        } catch {
            state = null;
            message = 'Verrouillage local ; révocation serveur non confirmée.';
        } finally {
            busy = false;
            render(message);
        }
    });

    for (const [action, button] of Object.entries(controls)) {
        if (!button) continue;
        button.addEventListener('click', async () => {
            if (busy || button.disabled) return;
            const profile = select.value;
            const question = action === 'RECONCILE' ?
                'Confirmer que STATUS, diagnostics et journaux ont été vérifiés pour ' + profile + ' ?' :
                'Confirmer ' + action + ' du profil ' + profile + ' ?';
            if (!window.confirm(question)) return;
            busy = true;
            render();
            commandResult.textContent = action + ' ' + profile + ' en cours…';
            try {
                const r = await request('/api/profiles/command', 'POST',
                                        {profile, action, confirm: true}, token);
                const d = r.data;
                commandResult.textContent = new Date().toLocaleTimeString('fr-FR') + ' — ' +
                    action + ' ' + profile + ' : ' +
                    (d.outcome === 'response' ? (d.success ? 'Réponse reçue' : 'Refus du manager') :
                     d.outcome === 'reconciled' ? 'Réconcilié' : 'Non confirmé (HTTP ' + r.status + ')') +
                    '\n' + (d.message || 'Réponse indisponible.') +
                    (Number.isInteger(d.profile_state) ? '\nÉtat natif : ' +
                     (['STOPPED','STARTING','RUNNING','STOPPING','ERROR'][d.profile_state] || d.profile_state) : '');
            } catch {
                commandResult.textContent = 'Résultat non confirmé. Consulter STATUS et les diagnostics ; aucun réessai.';
            } finally {
                // Invalidate stale control metadata until server refresh.
                if (state) state.control = null;
                busy = false;
                render();
                await refresh();
            }
        });
    }
    if (select) select.addEventListener('change', () => render());

    // Poll only the read-only authorization metadata, not operations or password.
    refresh();
    setInterval(refresh, 2000);
})();
