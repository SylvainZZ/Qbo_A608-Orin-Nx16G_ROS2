/* Temporary access lease. No robot command, cookie or persistent storage. */
(() => {
    'use strict';
    const keyInput = document.getElementById('maintenanceKey');
    const unlock = document.getElementById('maintenanceUnlock');
    const lock = document.getElementById('maintenanceLock');
    const badge = document.getElementById('maintenanceBadge');
    const notice = document.getElementById('maintenanceNotice');
    let token = null;
    let busy = false;
    let state = null;

    function render(message) {
        const authorized = state?.authorized === true && token !== null;
        const configured = state?.configured === true;
        badge.textContent = authorized ? 'Autorisé' : !state ? 'Inconnu' :
            !configured ? 'Non configuré' : state.lease_active ? 'Autre session' : 'Verrouillé';
        badge.className = 'diag-pill diag-' + (authorized ? 'ok' : 'missing');
        keyInput.disabled = busy || !configured || authorized;
        unlock.disabled = busy || !configured || authorized;
        lock.disabled = busy || !authorized;
        notice.textContent = message ?? (authorized ?
            'Autorisation temporaire : ' + state.expires_in_s + ' s restantes.' :
            !state ? 'État non confirmé par le serveur.' :
            !configured ? 'Clé privée absente ou invalide sur Qbo.' :
            state.lease_active ? 'Une autre session est active ; une nouvelle authentification la révoque.' :
            'Aucune autorisation active.');
    }

    async function request(path, method = 'GET', body = undefined, bearer = null) {
        const controller = new AbortController();
        const timer = setTimeout(() => controller.abort(), 5000);
        const headers = {};
        if (body !== undefined) headers['Content-Type'] = 'application/json';
        if (bearer !== null) headers.Authorization = 'Bearer ' + bearer;
        try {
            const response = await fetch('/api/maintenance/' + path, {
                method, headers, body: body === undefined ? undefined : JSON.stringify(body),
                credentials: 'omit', cache: 'no-store', redirect: 'error', signal: controller.signal
            });
            return {ok: response.ok, status: response.status, data: await response.json()};
        } finally {
            clearTimeout(timer);
        }
    }

    function acceptState(data) {
        if (typeof data.configured !== 'boolean' || typeof data.authorized !== 'boolean' ||
                typeof data.lease_active !== 'boolean' || data.commands_enabled !== false ||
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
        if (busy || lock.disabled || token === null) return;
        busy = true;
        render('Verrouillage…');
        const previous = token;
        token = null;
        let message;
        try {
            const r = await request('lock', 'POST', {}, previous);
            if (!r.ok || r.data.outcome !== 'locked') throw Error('Non confirmé');
            acceptState(r.data);
        } catch {
            state = null;
            message = 'Verrouillage local ; révocation serveur non confirmée.';
        } finally {
            busy = false;
            render(message);
        }
    });

    // Poll only the read-only authorization metadata, not operations or password.
    refresh();
    setInterval(refresh, 2000);
})();
