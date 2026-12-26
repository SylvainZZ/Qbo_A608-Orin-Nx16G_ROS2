/* Frontend smoke test with a simulated DOM and WebSocket (Node.js >= 18). */
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const root = path.join(__dirname, '..', 'static');
const html = fs.readFileSync(path.join(root, 'index.html'), 'utf8');
const ids = [...html.matchAll(/\bid="([^"]+)"/g)].map(match => match[1]);
const script = fs.readFileSync(path.join(root, 'dashboard.js'), 'utf8');

function fixture() {
    const canvas = new Proxy({}, {get: (_, key) => key === 'measureText' ?
        () => ({width: 10}) : () => {}});
    const elements = Object.fromEntries(ids.map(id => [id, {
        style: {}, innerHTML: '', textContent: '', width: 300, height: 300,
        getContext: () => canvas
    }]));
    let socket;
    class FakeSocket {
        constructor(url) { this.url = url; socket = this; }
        send() { throw new Error('No command allowed in phase 1'); }
    }
    const context = vm.createContext({
        document: {getElementById: id => elements[id]},
        window: {location: {protocol: 'http:', host: '127.0.0.1:8080'}, addEventListener() {}},
        WebSocket: FakeSocket,
        console: {error: error => { throw error instanceof Error ? error : Error(String(error)); }},
        setTimeout() {}, clearTimeout() {},
    });
    vm.runInContext(script, context);
    return {elements, context, socket: () => socket};
}

const snapshot = {
    type: 'snapshot', read_only: true, timestamp: '2026-12-26T12:00:00',
    mode: 'UNKNOWN', missing_nodes: null, profile: null,
    battery: {voltage: null, runtime_min: null, charging: null},
    thermal: {cpu_temp: null, gpu_temp: null, ram_pct: null, power_w: null},
    nodes: {}, world: {}, world_received: false, social_received: false,
    intent: {}, counters: {events: 0, intents: 0, blocked: 0},
    session: {active: false}, face_position: {timestamp: null}, log: []
};

test('initial snapshot does not invent telemetry or SBE readiness', () => {
    const {elements, context} = fixture();
    context.updateDashboard(snapshot);
    assert.equal(elements.batteryV.textContent, '--');
    assert.equal(elements.cpuTemp.textContent, '--');
    assert.equal(elements.face.textContent, '--');
    assert.equal(elements.mode.textContent, 'Non reçu');
    assert.equal(elements.profile.textContent, 'Non qualifié');
    assert.equal(elements.sessionStatus.textContent, 'En attente de données SBE');
});

test('native WARN and untrusted text remain distinct and escaped', () => {
    const {elements, context} = fixture();
    context.updateDashboard({...snapshot,
        nodes: {'Qboard_3': 1, '<img src=x>': 2},
        log: [{type: 'event', time: 'now', event_type: '<script>test</script>'}]
    });
    assert.match(elements.nodesTable.innerHTML, /WARN/);
    assert.match(elements.nodesTable.innerHTML, /&lt;img/);
    assert.doesNotMatch(elements.nodesTable.innerHTML, /<img/);
    assert.match(elements.logContainer.innerHTML, /&lt;script&gt;/);
    assert.doesNotMatch(elements.logContainer.innerHTML, /<script>/);
});

test('typed command rejection is not rendered as a snapshot', () => {
    const f = fixture();
    f.context.connect();
    assert.equal(f.socket().url, 'ws://127.0.0.1:8080/ws');
    f.socket().onmessage({data: JSON.stringify(snapshot)});
    f.socket().onmessage({data: JSON.stringify({
        type: 'command_result', status: 'error', message: 'refused'
    })});
    assert.equal(f.elements.statusMsg.textContent, 'refused');
    f.context.sendIntent('SYNTHETIC_PROBE');
    assert.match(f.elements.statusMsg.textContent, /désactivées/);
});

test('summary retains fresh severity and indicates stale and invalid tasks', () => {
    const {elements, context} = fixture();
    context.updateDashboard({...snapshot,
        nodes: {'Qboard_1': 2, 'orin-nx-16g': null},
        diagnostics: {entries: [
            {hardware_id: 'Qboard_1', state: 'ERROR'},
            {hardware_id: 'Qboard_1', state: 'STALE'},
            {hardware_id: 'orin-nx-16g', state: 'INVALID'}
        ]}
    });
    assert.match(elements.nodesTable.innerHTML, /ERROR/);
    assert.match(elements.nodesTable.innerHTML, /1 périmé\(s\)/);
    assert.match(elements.nodesTable.innerHTML, /INVALIDE/);
    assert.match(elements.nodesTable.innerHTML, /1 invalide\(s\)/);
});
