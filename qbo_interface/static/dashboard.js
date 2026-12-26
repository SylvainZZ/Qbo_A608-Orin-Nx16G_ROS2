/* Qbo Interface - JavaScript */

let ws = null;
let reconnectTimeout = null;
// Escape all untrusted text inserted into legacy HTML templates.
function escapeHtml(value) {
    return String(value ?? '').replace(/[&<>"']/g, ch => ({
        '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
    }[ch]));
}

function displayNumber(value, digits = 1) {
    return Number.isFinite(value) ? value.toFixed(digits) : '--';
}

// ========================================
// GESTION DES ONGLETS
// ========================================

function switchTab(tabName) {
    // Cacher tous les contenus
    const contents = document.querySelectorAll('.tab-content');
    contents.forEach(c => c.classList.remove('active'));

    // Désactiver tous les boutons
    const buttons = document.querySelectorAll('.tab-button');
    buttons.forEach(b => b.classList.remove('active'));

    // Activer l'onglet sélectionné
    document.getElementById(`tab-${tabName}`).classList.add('active');

    // Trouver le bouton qui correspond et l'activer
    buttons.forEach(b => {
        if (b.textContent.includes(tabName === 'dashboard' ? 'Dashboard' : 'Actions')) {
            b.classList.add('active');
        }
    });
}

// ========================================
// WEBSOCKET
// ========================================

function connect() {
    clearTimeout(reconnectTimeout);
    const protocol = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
    ws = new WebSocket(`${protocol}//${window.location.host}/ws`);
    ws.onopen = () => {
        document.getElementById('statusMsg').textContent = 'Connecté — lecture seule';
    };
    ws.onmessage = event => {
        try {
            const data = JSON.parse(event.data);
            if (data.type === 'snapshot') {
                updateDashboard(data);
            } else if (data.type === 'command_result') {
                document.getElementById('statusMsg').textContent = data.message;
            }
        } catch (error) {
            console.error('Snapshot invalide :', error);
        }
    };
    ws.onerror = () => {
        document.getElementById('statusMsg').textContent = 'Erreur connexion';
    };
    ws.onclose = () => {
        document.getElementById('statusMsg').textContent = 'Déconnecté — dernières données affichées';
        reconnectTimeout = setTimeout(connect, 3000);
    };
}

// Even if a disabled button is re-enabled in browser developer tools,
// the migrated frontend never sends a physical or behavioral command.
function sendIntent() {
    document.getElementById('statusMsg').textContent = 'Phase 2A : commandes désactivées';
}
function sendCustomSpeech() { sendIntent(); }
function sendCustomGreet() { sendIntent(); }

// ========================================
// MISE À JOUR DASHBOARD
// ========================================
function updateDashboard(data) {
    // Timestamp
    const date = new Date(data.timestamp);
    document.getElementById('timestampDate').textContent = date.toLocaleDateString('fr-FR');
    document.getElementById('timestampTime').textContent = date.toLocaleTimeString('fr-FR');

    // No false measurements or readiness claims before qualification.
    document.getElementById('mode').textContent =
        data.mode && data.mode !== 'UNKNOWN' ? data.mode : 'Non reçu';
    document.getElementById('profile').textContent = 'Non qualifié';
    document.getElementById('missing').textContent =
        Array.isArray(data.missing_nodes) ?
            (data.missing_nodes.length ? data.missing_nodes.join(', ') : 'Aucun signalé par le SBE') :
            'Non reçu';

    document.getElementById('batteryV').textContent = displayNumber(data.battery.voltage, 2);
    // Voltage is not a state-of-charge percentage (LiFePO4).
    updateBar('batteryBar', 0);
    document.getElementById('runtime').textContent =
        Number.isFinite(data.battery.runtime_min) && data.battery.runtime_min > 0 ?
            `${data.battery.runtime_min.toFixed(0)} min` : '--';
    document.getElementById('charging').textContent = data.battery.charging ?? '--';

    document.getElementById('cpuTemp').textContent = displayNumber(data.thermal.cpu_temp);
    updateBar('cpuBar', Number.isFinite(data.thermal.cpu_temp) ? data.thermal.cpu_temp / 80 : 0);
    document.getElementById('gpuTemp').textContent = displayNumber(data.thermal.gpu_temp);
    updateBar('gpuBar', Number.isFinite(data.thermal.gpu_temp) ? data.thermal.gpu_temp / 80 : 0);
    document.getElementById('ramPct').textContent = displayNumber(data.thermal.ram_pct);
    updateBar('ramBar', Number.isFinite(data.thermal.ram_pct) ? data.thermal.ram_pct / 100 : 0);
    document.getElementById('power').textContent = displayNumber(data.thermal.power_w);

    // Nœuds
    updateNodesTable(data.nodes, data.diagnostics?.entries ?? []);

    // Optional SBE observations, not a proof of SBE availability.
    if (data.world_received) {
        const faceStatus = data.world.face_stable ? 'STABLE' :
            data.world.face_present ? 'DÉTECTÉ' : 'Aucun';
        document.getElementById('face').textContent = faceStatus;
        document.getElementById('person').textContent = data.world.person_name || '--';
        document.getElementById('engagement').textContent = displayNumber(data.world.engagement, 2);
        updateBar('engagementBar', Number.isFinite(data.world.engagement) ? data.world.engagement : 0);
        document.getElementById('tracking').textContent = data.world.tracking_on ? 'ON' : 'OFF';
        document.getElementById('conversation').textContent = data.world.conv_active ? 'OUI' : 'Non';
    } else {
        for (const id of ['face', 'person', 'engagement', 'tracking', 'conversation']) {
            document.getElementById(id).textContent = '--';
        }
    }

    // Intent
    document.getElementById('rawIntent').textContent = data.intent.raw || '---';
    document.getElementById('filteredIntent').textContent = data.intent.filtered || '---';

    document.getElementById('intentStatus').textContent = 'Non qualifié';
    document.getElementById('intentReason').textContent = data.intent.reason || '--';

    // Compteurs
    document.getElementById('eventCount').textContent = data.counters.events;
    document.getElementById('intentCount').textContent = data.counters.intents;
    document.getElementById('blockedCount').textContent = data.counters.blocked;

    // Session
    if (data.social_received) {
        updateSession(data.session, data.timestamp);
    } else {
        document.getElementById('sessionStatus').textContent = 'En attente de données SBE';
    }

    // Position & Carte
    updatePosition(data.face_position, data.world.person_name);

    // Log
    updateLog(data.log);
}

function updateBar(elementId, ratio, isBattery = false) {
    const bar = document.getElementById(elementId);
    const percent = Math.max(0, Math.min(100, ratio * 100));
    bar.style.width = percent + '%';

    let color;
    if (isBattery) {
        color = percent < 20 ? '#ef4444' : percent < 40 ? '#eab308' : '#22c55e';
    } else {
        color = percent >= 85 ? '#ef4444' : percent >= 65 ? '#eab308' : '#22c55e';
    }
    bar.style.background = color;
}

function updateNodesTable(nodes, entries = []) {
    const knownNodes = {
        "System": "qbo_arduqbo principal",
        "Qboard_1": "base + capteurs",
        "Qboard_3": "batterie",
        "Qboard_4": "IMU",
        "Qboard_5": "nez + bouche",
        "LCD": "ecran LCD",
        "qbo_dynamixel": "head_pan / head_tilt",
        "orin-nx-16g": "Orin NX (diag syst.)",
        "qbo_vision": "face_tracker"
    };

    // Summary of received task diagnostics, not a proof of availability.
    const allNodes = new Map(Object.entries(knownNodes));
    for (const hw of Object.keys(nodes)) {
        if (!allNodes.has(hw)) allNodes.set(hw, 'découvert dynamiquement');
    }
    const labels = {
        0: ['OK', 'status-ok'],
        1: ['WARN', 'status-warning'],
        2: ['ERROR', 'status-error'],
        3: ['STALE', 'status-dim'],
        null: ['INVALIDE', 'status-dim']
    };
    let html = '';
    for (const [hw, desc] of allNodes) {
        const [label, cls] = Object.hasOwn(nodes, hw) ?
            (labels[nodes[hw]] || ['INVALIDE', 'status-dim']) :
            ['Non reçu', 'status-dim'];
        const tasks = entries.filter(entry => entry.hardware_id === hw);
        const stale = tasks.filter(entry => entry.state === 'STALE').length;
        const invalid = tasks.filter(entry => entry.state === 'INVALID').length;
        const details = [
            desc,
            stale ? stale + ' périmé(s) / STALE' : '',
            invalid ? invalid + ' invalide(s)' : ''
        ].filter(Boolean).join(' — ');
        html += `<tr>
            <td>${escapeHtml(hw)}</td>
            <td><span class="${cls}">${label}</span></td>
            <td class="status-dim">${escapeHtml(details)}</td>
        </tr>`;
    }
    document.getElementById('nodesTable').innerHTML = html;
}

function updateLog(logEntries) {
    const container = document.getElementById('logContainer');

    if (logEntries.length === 0) {
        container.innerHTML = '<div class="status-dim">Aucun événement</div>';
        return;
    }

    let html = '';
    for (const entry of logEntries) {
        let typeClass = 'log-type-event';
        let content = '';

        if (entry.type === 'event') {
            typeClass = 'log-type-event';
            content = `<span class="${typeClass}">${escapeHtml(entry.event_type)}</span>`;
            if (entry.source) content += ` <span class="status-dim">[${escapeHtml(entry.source)}]</span>`;

            // Afficher les données spécifiques aux événements visuels
            if (entry.data && Object.keys(entry.data).length > 0) {
                const dataStr = Object.entries(entry.data)
                    .filter(([k, v]) => v && k !== 'payload')
                    .map(([k, v]) => `${k}=${v}`)
                    .join(', ');
                if (dataStr) {
                    content += ` <span class="status-dim">(${escapeHtml(dataStr)})</span>`;
                }
            }
        } else if (entry.type === 'intent') {
            typeClass = 'log-type-intent';
            content = `<span class="${typeClass}">INTENT ${escapeHtml(entry.intent_type)}</span>`;
            if (entry.reason) content += ` <span class="status-dim">${escapeHtml(entry.reason)}</span>`;
        } else if (entry.type === 'trace') {
            typeClass = 'log-type-trace';
            const status = entry.suppressed ? '<span class="status-error">[COOLDOWN]</span>' : '<span class="status-ok">[OK]</span>';
            content = `<span class="${typeClass}">TRACE</span> ${escapeHtml(entry.chosen_intent)} ${status}`;

            // Afficher la raison détaillée de la trace
            if (entry.reason) {
                content += `<br><span class="status-dim" style="margin-left: 70px; font-size: 0.85em;">${escapeHtml(entry.reason)}</span>`;
            }
        }

        html += `<div class="log-entry">
            <span class="log-time">${escapeHtml(entry.time)}</span>${content}
        </div>`;
    }

    container.innerHTML = html;
    container.scrollTop = container.scrollHeight;
}

function updateSession(session, currentTimestamp) {
    const now = new Date(currentTimestamp).getTime() / 1000;
    const SESSION_TIMEOUT = 10.0; // Correspondant au behavior_engine

    if (!session.active) {
        // Aucune session active
        document.getElementById('sessionStatus').innerHTML = '<span class="status-dim">● Aucune session</span>';
        document.getElementById('sessionPerson').textContent = '--';
        document.getElementById('sessionDuration').textContent = '--';
        document.getElementById('sessionLastSeen').textContent = '--';
        document.getElementById('sessionTimeout').textContent = '--';
        return;
    }

    // Session active
    const person = session.person_name || '?';
    const duration = session.started_at ? Math.floor(now - session.started_at) : 0;
    const lastSeenAgo = session.last_recognition ? Math.floor(now - session.last_recognition) : null;
    const faceLostAgo = session.face_lost_at ? Math.floor(now - session.face_lost_at) : null;

    // État de la session
    let statusHtml = '';
    if (session.status === 'greeted') {
        statusHtml = '<span class="status-ok">● Active</span>';
    } else if (session.status === 'lost') {
        const timeoutRemaining = SESSION_TIMEOUT - faceLostAgo;
        if (timeoutRemaining > 0) {
            statusHtml = `<span class="status-warning">● Visage perdu (${timeoutRemaining.toFixed(0)}s)</span>`;
        } else {
            statusHtml = '<span class="status-error">● Timeout imminent</span>';
        }
    } else {
        statusHtml = '<span class="status-dim">● Indéfini</span>';
    }

    document.getElementById('sessionStatus').innerHTML = statusHtml;
    document.getElementById('sessionPerson').innerHTML = `<span class="status-ok">${escapeHtml(person)}</span>`;
    document.getElementById('sessionDuration').textContent = `${duration}s`;

    if (lastSeenAgo !== null) {
        document.getElementById('sessionLastSeen').textContent = lastSeenAgo === 0 ? 
            'maintenant' : `il y a ${lastSeenAgo}s`;
    } else {
        document.getElementById('sessionLastSeen').textContent = '--';
    }

    if (session.status === 'lost' && faceLostAgo !== null) {
        const timeoutRemaining = Math.max(0, SESSION_TIMEOUT - faceLostAgo);
        const timeoutClass = timeoutRemaining < 3 ? 'status-error' : 
                           timeoutRemaining < 6 ? 'status-warning' : 'status-ok';
        document.getElementById('sessionTimeout').innerHTML = 
            `<span class="${timeoutClass}">${timeoutRemaining.toFixed(1)}s</span>`;
    } else {
        document.getElementById('sessionTimeout').textContent = '--';
    }
}

function updatePosition(position, personName) {
    // Mise à jour des données textuelles
    if (!position.timestamp || ![position.x, position.y, position.z, position.distance].every(Number.isFinite)) {
        // Pas de visage détecté
        document.getElementById('posXYZ').textContent = '--';
        document.getElementById('posDist').textContent = '--';
        document.getElementById('posAngle').textContent = '--';
        drawMap(null, null);
        return;
    }

    const x = position.x;
    const y = position.y;
    const z = position.z;
    const dist = position.distance;

    // Afficher coordonnées
    document.getElementById('posXYZ').textContent = `(${x.toFixed(2)}, ${y.toFixed(2)}, ${z.toFixed(2)})m`;
    document.getElementById('posDist').textContent = `${dist.toFixed(2)}m`;

    // Calculer angle (atan2 pour orientation)
    const angleDeg = (Math.atan2(y, x) * 180 / Math.PI).toFixed(1);
    document.getElementById('posAngle').textContent = `${angleDeg}°`;

    // Dessiner la carte 2D
    drawMap(position, personName || 'Personne');
}

function drawMap(position, personName) {
    const canvas = document.getElementById('mapCanvas');
    const ctx = canvas.getContext('2d');
    const width = canvas.width;
    const height = canvas.height;

    // Effacer canvas
    ctx.clearRect(0, 0, width, height);
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, width, height);

    const centerX = width / 2;
    const centerY = height / 2;

    // Échelle : adapter selon la distance (min 1m, max 3m visible)
    const maxDist = position ? Math.max(2.0, position.distance + 0.5) : 2.0;
    const scale = (width * 0.4) / maxDist; // pixels par mètre

    // Dessiner grille
    ctx.strokeStyle = '#1e293b';
    ctx.lineWidth = 1;
    for (let i = -3; i <= 3; i++) {
        if (i === 0) continue;
        const offset = i * scale;
        // Lignes verticales
        ctx.beginPath();
        ctx.moveTo(centerX + offset, 0);
        ctx.lineTo(centerX + offset, height);
        ctx.stroke();
        // Lignes horizontales
        ctx.beginPath();
        ctx.moveTo(0, centerY + offset);
        ctx.lineTo(width, centerY + offset);
        ctx.stroke();
    }

    // Axes principaux
    ctx.strokeStyle = '#334155';
    ctx.lineWidth = 2;
    // Axe X (rouge)
    ctx.strokeStyle = '#ef4444';
    ctx.beginPath();
    ctx.moveTo(0, centerY);
    ctx.lineTo(width, centerY);
    ctx.stroke();
    // Axe Y (vert)
    ctx.strokeStyle = '#22c55e';
    ctx.beginPath();
    ctx.moveTo(centerX, 0);
    ctx.lineTo(centerX, height);
    ctx.stroke();

    // Légende des axes
    ctx.fillStyle = '#64748b';
    ctx.font = '10px monospace';
    ctx.fillText('Y →', width - 25, centerY - 5);
    ctx.fillText('X ↑', centerX + 5, 15);

    // Robot au centre (triangle pointant vers le haut = axe X)
    ctx.fillStyle = '#3b82f6';
    ctx.beginPath();
    ctx.moveTo(centerX, centerY - 15);     // Sommet
    ctx.lineTo(centerX - 10, centerY + 10); // Bas gauche
    ctx.lineTo(centerX + 10, centerY + 10); // Bas droit
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = '#60a5fa';
    ctx.lineWidth = 2;
    ctx.stroke();

    // Label robot
    ctx.fillStyle = '#60a5fa';
    ctx.font = 'bold 11px monospace';
    ctx.fillText('Qbo', centerX - 25, centerY + 25);

    // Si position valide, dessiner la personne
    if (position && position.timestamp) {
        const px = centerX + (position.y * scale);  // Y robot = axe horizontal (latéral)
        const py = centerY - (position.x * scale);  // X robot = axe vertical (avant/arrière, inversé canvas)

        // Ligne de distance
        ctx.strokeStyle = '#eab308';
        ctx.lineWidth = 1;
        ctx.setLineDash([5, 5]);
        ctx.beginPath();
        ctx.moveTo(centerX, centerY);
        ctx.lineTo(px, py);
        ctx.stroke();
        ctx.setLineDash([]);

        // Distance au milieu de la ligne
        const midX = (centerX + px) / 2;
        const midY = (centerY + py) / 2;
        ctx.fillStyle = '#eab308';
        ctx.font = '10px monospace';
        ctx.fillText(`${position.distance.toFixed(2)}m`, midX + 5, midY - 5);

        // Cercle pour la personne
        ctx.fillStyle = '#22c55e';
        ctx.beginPath();
        ctx.arc(px, py, 8, 0, 2 * Math.PI);
        ctx.fill();
        ctx.strokeStyle = '#4ade80';
        ctx.lineWidth = 2;
        ctx.stroke();

        // Nom de la personne
        ctx.fillStyle = '#4ade80';
        ctx.font = 'bold 11px monospace';
        const nameWidth = ctx.measureText(personName).width;
        ctx.fillText(personName, px - nameWidth / 2, py - 15);

        // Coordonnées (X, Y selon le robot)
        ctx.fillStyle = '#64748b';
        ctx.font = '9px monospace';
        const coordText = `(${position.x.toFixed(1)}, ${position.y.toFixed(1)})`;
        const coordWidth = ctx.measureText(coordText).width;
        ctx.fillText(coordText, px - coordWidth / 2, py + 20);
    }
}

// Connexion initiale au chargement de la page
window.addEventListener('DOMContentLoaded', () => {
    console.log('DOM chargé, initialisation...');

    // Vérifier que les onglets existent
    const tabDashboard = document.getElementById('tab-dashboard');
    const tabActions = document.getElementById('tab-actions');

    console.log('tab-dashboard:', tabDashboard);
    console.log('tab-actions:', tabActions);

    if (tabDashboard && tabActions) {
        console.log('✓ Onglets trouvés');
        // S'assurer que seul dashboard est actif au départ
        tabDashboard.classList.add('active');
        tabActions.classList.remove('active');
    } else {
        console.error('✗ Onglets manquants !');
    }

    // Connexion WebSocket
    connect();
});