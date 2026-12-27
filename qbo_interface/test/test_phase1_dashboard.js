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
const diagnosticScript = fs.readFileSync(path.join(root, 'diagnostic_panels.js'), 'utf8');
const bringupScript = fs.readFileSync(path.join(root, 'bringup_panel.js'), 'utf8');

class FakeElement {
    constructor() {
        this.style = {};
        this.dataset = {};
        this.innerHTML = '';
        this.textContent = '';
        this.width = 300;
        this.height = 300;
        this.open = false;
        this.children = [];
        this.classList = {add() {}, remove() {}};
    }
    append(...children) {
        for (const child of children) child.parent = this;
        this.children.push(...children);
    }
    remove() {
        if (this.parent) this.parent.children = this.parent.children.filter(c => c !== this);
    }
    addEventListener(name, callback) { this[name] = callback; }
}
function markup(element) {
    return element.innerHTML + element.children.map(markup).join('');
}


function fixture() {
    const canvas = new Proxy({}, {get: (_, key) => key === 'measureText' ?
        () => ({width: 10}) : () => {}});
    const elements = Object.fromEntries(ids.map(id => [id, new FakeElement()]));
    elements.mapCanvas.getContext = () => canvas;
    let socket;
    class FakeSocket {
        constructor(url) { this.url = url; socket = this; }
        send() { throw new Error('No command allowed in phase 1'); }
    }
    const context = vm.createContext({
        document: {getElementById: id => elements[id], createElement: () => new FakeElement()},
        window: {location: {protocol: 'http:', host: '127.0.0.1:8080'}, addEventListener() {}},
        WebSocket: FakeSocket,
        console: {error: error => { throw error instanceof Error ? error : Error(String(error)); }},
        setTimeout() {}, clearTimeout() {}, AbortController,
    });
    vm.runInContext(diagnosticScript, context);
    vm.runInContext(bringupScript, context);
    vm.runInContext(script, context);
    return {elements, context, socket: () => socket};
}

const snapshot = {
    type: 'snapshot', read_only: true, timestamp: '2026-12-26T12:00:00',
    mode: 'UNKNOWN', missing_nodes: null, profile: null,
    battery: {voltage: null, runtime_min: null, charging: null},
    thermal: {cpu_temp: null, gpu_temp: null, ram_pct: null, power_w: null},
    nodes: {}, diagnostics: {entries: [], stale_after_s: 10, evictions: 0}, world: {}, world_received: false, social_received: false,
    intent: {}, counters: {events: 0, intents: 0, blocked: 0},
    session: {active: false}, face_position: {timestamp: null}, log: []
};

test('initial snapshot does not invent telemetry or SBE readiness', () => {
    const {elements, context} = fixture();
    context.updateDashboard(snapshot);
    assert.equal(elements.batteryV.textContent, '--');
    assert.equal(elements.cpuTemp.textContent, '--');
    assert.equal(elements.externalPower.textContent, '--');
    assert.equal(elements.powerPC.textContent, '--');
    assert.equal(elements.powerQboard.textContent, '--');
    assert.equal(elements.face.textContent, '--');
    assert.equal(elements.mode.textContent, 'Non reçu');
    assert.equal(elements.bringupState.textContent, 'Non reçu');
    assert.equal(elements.bringupCount.textContent, '--');
    assert.equal(elements.sbeStatus.textContent, 'Non reçu');
    assert.doesNotMatch(html, /id="profile"/);
    assert.equal(elements.sessionStatus.textContent, 'En attente de données SBE');
});

function diagnostic(hw, name, state, extra = {}) {
    return {
        hardware_id: hw, name, state,
        level: {OK: 0, WARN: 1, ERROR: 2, STALE: 3}[state] ?? null,
        message: state, age_s: 1, expired: false, values: [], ...extra
    };
}

test('native WARN and untrusted text remain distinct and escaped', () => {
    const {elements, context} = fixture();
    const entries = [
        diagnostic('Qboard_3', 'Battery Status', 'WARN', {
            message: '<img src=x>', values: [{key:'<script>', value: '<svg onload=x>'}]
        })
    ];
    context.updateDashboard({...snapshot,
        nodes: {Qboard_3: 1}, diagnostics: {entries, stale_after_s: 10},
        log: [{type: 'event', time: 'now', event_type: '<script>test</script>'}]
    });
    assert.match(markup(elements.diagnosticPanels), /WARN/);
    const groups = context.buildDiagnosticGroups(entries);
    const detail = context.diagnosticDetails(groups[0].controllers.find(row => row.id === 'Qboard_3'));
    assert.match(detail, /&lt;img/);
    assert.doesNotMatch(detail, /<img|<svg|<script>/);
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

test('summary retains fresh severity, stale and invalid tasks', () => {
    const {elements, context} = fixture();
    context.updateDashboard({...snapshot,
        nodes: {'Qboard_1': 2, 'orin-nx-16g': null},
        diagnostics: {entries: [
            diagnostic('Qboard_1', 'Base Status', 'ERROR'),
            diagnostic('Qboard_1', 'Sensors Status', 'STALE', {expired:true, level:1}),
            diagnostic('orin-nx-16g', 'A608 Temp', 'INVALID')
        ]}
    });
    const text = markup(elements.diagnosticPanels);
    assert.match(text, /ERROR/);
    assert.match(text, /STALE/);
    assert.match(text, /INVALIDE/);
    assert.match(text, /Non reçu/);
});

test('native names and dynamic audio hardware ids survive grouping', () => {
    const {context} = fixture();
    const entries = [
        diagnostic('Qboard_1', 'qbo_arduqbo: Base Status', 'OK'),
        diagnostic('alsa_input.usb-long-source', 'qbo_listen', 'WARN'),
        diagnostic('AIML', 'qbo_aiml: AIML V2 Status', 'OK'),
        diagnostic('', 'Unknown task', 'ERROR'),
        diagnostic('future_device', 'Future task', 'OK')
    ];
    const groups = context.buildDiagnosticGroups(entries);
    const row = id => groups.flatMap(group => group.controllers).find(row => row.id === id);
    assert.equal(row('Qboard_1').entries[0].name, entries[0].name);
    assert.deepEqual(Array.from(row('Qboard_1').missing), ['Sensors Status']);
    assert.equal(row('qbo_listen').entries[0].hardware_id, entries[1].hardware_id);
    assert.equal(row('qbo_listen').missing.length, 0);
    assert.equal(row('AIML').missing.length, 0);
    assert.equal(row('other:').entries[0].name, 'Unknown task');
    assert.equal(row('other:future_device').entries[0].name, 'Future task');
    assert.equal(groups.at(-1).id, 'other');
});

test('opens disclosures once and preserves their identity across updates', () => {
    const {elements, context} = fixture();
    const entries = [diagnostic('Qboard_1', 'Base Status', 'OK')];
    context.updateDashboard({...snapshot, diagnostics:{entries, stale_after_s:10}});
    const family = elements.diagnosticPanels.children[0];
    assert.equal(family.open, false);
    const controller = family.children[1].children.find(el => el.dataset.controller === 'Qboard_1');
    assert.equal(controller.open, false);
    controller.open = true;
    controller.toggle();
    assert.match(controller.children[1].innerHTML, /Base Status/);
    family.open = false;
    entries[0].state = 'ERROR';
    context.updateDashboard({...snapshot, diagnostics:{entries, stale_after_s:10}});
    assert.equal(elements.diagnosticPanels.children[0], family);
    assert.equal(family.open, false);
    assert.equal(controller.open, true);
    assert.match(controller.children[1].innerHTML, /ERROR/);
});

test('native stale and local expiration remain distinguishable', () => {
    const {context} = fixture();
    const row = {missing: [], entries:[
        diagnostic('Qboard_1', 'Base Status', 'STALE', {expired:true, level:2, age_s:11}),
        diagnostic('Qboard_1', 'Sensors Status', 'STALE', {expired:false, level:3})
    ]};
    const detail = context.diagnosticDetails(row);
    assert.match(detail, /Niveau natif : ERROR/);
    assert.match(detail, /Périmé localement/);
    assert.match(detail, /STALE émis par le producteur/);
});

test('battery flags and CPU load are rendered without fabricated values', () => {
    const {elements, context} = fixture();
    context.updateDashboard({...snapshot,
        battery: {...snapshot.battery, external_power:false, power_pc:true, power_qboard:null},
        thermal: {...snapshot.thermal, cpu_pct:12.5}
    });
    assert.equal(elements.externalPower.textContent, 'False');
    assert.equal(elements.powerPC.textContent, 'True');
    assert.equal(elements.powerQboard.textContent, '--');
    assert.equal(elements.cpuPct.textContent, '12.5');
});

test('disconnect marks diagnostics historical and reconnect refresh preserves disclosure', () => {
    const f = fixture();
    f.context.connect();
    const data = {...snapshot, diagnostics:{entries:[diagnostic('Qboard_1','Base Status','OK')], stale_after_s:10}};
    f.socket().onmessage({data:JSON.stringify(data)});
    const family = f.elements.diagnosticPanels.children[0];
    const row = family.children[1].children.find(el => el.dataset.controller === 'Qboard_1');
    row.open = true;
    f.socket().onclose();
    assert.match(f.elements.diagnosticNotice.textContent, /Déconnecté/);
    f.context.connect();
    f.socket().onopen();
    assert.match(f.elements.diagnosticNotice.textContent, /En attente/);
    f.socket().onmessage({data:JSON.stringify(data)});
    assert.match(f.elements.diagnosticNotice.textContent, /Péremption/);
    assert.equal(f.elements.diagnosticPanels.children[0], family);
    assert.equal(row.open, true);
});

test('only corroborated expired startup notices are separated from live diagnostics', () => {
    const {elements, context} = fixture();
    const old = diagnostic('', 'base_ctrl: Base Status', 'STALE', {
        level:0, message:'Node starting up', expired:true, age_s:50
    });
    const identified = diagnostic('Qboard_1', old.name, 'ERROR');
    const entries = [old, identified];
    const groups = context.buildDiagnosticGroups(entries);
    const history = groups.find(g => g.id === 'startup-history');
    assert.equal(history.controllers[0].entries[0], old);
    assert.equal(groups.flatMap(g => g.controllers.flatMap(r => r.entries)).length, 2);
    assert.match(context.diagnosticBadges(history.controllers), /Historique ×1/);
    assert.doesNotMatch(context.diagnosticBadges(history.controllers), /STALE/);
    const detail = context.diagnosticDetails(history.controllers[0]);
    assert.match(detail, /STALE/);
    assert.match(detail, /Niveau natif : OK/);
    assert.match(detail, /Node starting up/);
    assert.match(detail, /Périmé localement/);
    assert.match(context.diagnosticBadges(groups[0].controllers), /ERROR/);
    assert.equal(groups.some(g => g.id === 'other'), false);
    context.updateDashboard({...snapshot, diagnostics:{entries, stale_after_s:10}});
    const disclosure = elements.diagnosticPanels.children.find(el => el.dataset.family === 'startup-history');
    assert.equal(disclosure.open, false);
    assert.equal(entries.length, 2);
    // When MINIMAL stops, the identified diagnostic becomes STALE; the
    // startup notice should not add another active alarm.
    const expired = {...identified, expired:true, state:'STALE', age_s:20};
    const afterStop = context.buildDiagnosticGroups([old, expired]);
    assert.match(context.diagnosticBadges(afterStop[0].controllers), /STALE/);
    assert.equal(afterStop.find(g => g.id === 'startup-history').controllers[0].entries[0], old);
});

test('missing IDs, ambiguous or non-startup records are never silently archived', () => {
    const {context} = fixture();
    const old = diagnostic('', 'base_ctrl: Base Status', 'STALE', {
        level:0, message:'Node starting up', expired:true, age_s:50
    });
    const identified = diagnostic('Qboard_1', old.name, 'OK');
    const cases = [
        [old],
        [old, identified, {...identified, hardware_id:'another_board'}],
        [old, {...identified, age_s:51}],
        [old, {...identified, name:'other: Base Status'}],
        [{...old, message:'Actual observation'}, identified],
        [{...old, level:2}, identified],
        [{...old, level:1}, identified],
        [{...old, level:3}, identified],
        [{...old, level:null}, identified],
        [{...old, values:[{key:'test', value:'1'}]}, identified],
        [{...old, expired:false, state:'OK', age_s:0.2}, identified],
    ];
    for (const entries of cases) {
        const groups = context.buildDiagnosticGroups(entries);
        assert.equal(groups.some(g => g.id === 'startup-history'), false);
        assert.equal(groups.find(g => g.id === 'other').controllers[0].entries[0], entries[0]);
    }
});

test('Bringup rendering and separation from SBE and other diagnostics', () => {
    const {elements, context} = fixture();
    const entries = [
        diagnostic('qbo_bringup_manager','qbo_bringup/manager','OK'),
        diagnostic('minimal','qbo_bringup/profile/MINIMAL','OK'),
        diagnostic('wrong','qbo_bringup/profile/MINIMAL','ERROR'),
        diagnostic('Qboard_1','Base Status','ERROR')
    ];
    const view = {state:'ACTIVE', native_state:'OK', reason:'<img src=x>', age_s:0.5,
        running_count:1, available_count:5, profiles:[
            {name:'MINIMAL',state:'RUNNING'}, {name:'VISION',state:'NOT_TRACKED'},
            {name:'NAVIGATION',state:'DISABLED'}, {name:'<script>',state:'UNKNOWN',reason:'<img>'}
        ]};
    context.updateDashboard({...snapshot, bringup:view, diagnostics:{entries, stale_after_s:10}});
    assert.equal(elements.bringupState.textContent, 'ACTIF');
    assert.equal(elements.bringupNotice.textContent, '<img src=x> · Diagnostic : OK · Âge : 0.5 s');
    assert.equal(elements.bringupCount.textContent, '1 / 5');
    assert.match(elements.bringupRows.innerHTML, /RUNNING/);
    assert.match(elements.bringupRows.innerHTML, /DISABLED/);
    assert.doesNotMatch(elements.bringupRows.innerHTML, /<script>|<img>/);
    assert.match(elements.bringupRaw.innerHTML, /qbo_bringup\/profile\/MINIMAL/);
    const other = elements.diagnosticPanels.children.find(el => el.dataset.family === 'other');
    assert.equal(other.children[1].children.length, 1);
    assert.equal(other.children[1].children[0].dataset.controller, 'other:wrong');
    assert.match(markup(elements.diagnosticPanels), /ERROR/);
    assert.equal(elements.sbeStatus.textContent, 'Non reçu');
    assert.match(html, /<details[^>]*id="sbePanel"[^>]*>/);
    assert.doesNotMatch(html, /<details[^>]*id="sbePanel"[^>]*\bopen\b/);
    assert.doesNotMatch(html, /sendIntent\('START_PROFILE'/);
});

test('Bringup expired view and reconnect never show old RUNNING as current', () => {
    const f = fixture();
    f.context.connect();
    const view = {state:'ACTIVE',native_state:'OK',reason:'running',running_count:1,
        available_count:5,profiles:[{name:'MINIMAL',state:'RUNNING'}]};
    f.socket().onmessage({data:JSON.stringify({...snapshot,bringup:view})});
    assert.match(f.elements.bringupRows.innerHTML, /RUNNING/);
    f.socket().onclose();
    assert.equal(f.elements.bringupState.textContent, 'Non actualisé');
    assert.equal(f.elements.bringupCount.textContent, '--');
    assert.doesNotMatch(f.elements.bringupRows.innerHTML, /RUNNING/);
    f.context.connect();
    f.socket().onopen();
    f.socket().onmessage({data:JSON.stringify({...snapshot,bringup:{...view,state:'STALE',
        running_count:null,available_count:null,profiles:[{name:'MINIMAL',state:'UNKNOWN'}]}})});
    assert.equal(f.elements.bringupState.textContent, 'Périmé');
    assert.doesNotMatch(f.elements.bringupRows.innerHTML,/RUNNING/);
    f.socket().onmessage({data:JSON.stringify({...snapshot,bringup:{...view,state:'IDLE',
        running_count:0,profiles:[{name:'MINIMAL',state:'NOT_TRACKED'}]}})});
    assert.equal(f.elements.bringupState.textContent, 'IDLE');
    assert.match(f.elements.bringupRows.innerHTML, /Non suivi/);
});

test('service discovery is distinct from diagnostics and no automatic query', () => {
    const f = fixture();
    f.context.fetch = () => { throw Error('automatic request forbidden'); };
    f.context.updateDashboard({...snapshot, manage_profile_service:{available:true,busy:false}});
    assert.equal(f.elements.bringupState.textContent,'Non reçu');
    assert.equal(f.elements.profileServiceState.textContent,'Découvert');
    assert.equal(f.elements.statusQueryButton.disabled,false);
    f.context.updateDashboard({...snapshot,manage_profile_service:{available:false,busy:false}});
    assert.equal(f.elements.profileServiceState.textContent,'Non découvert');
    assert.equal(f.elements.statusQueryButton.disabled,true);
    f.context.updateDashboard({...snapshot,manage_profile_service:{available:true,busy:true}});
    assert.equal(f.elements.statusQueryButton.disabled,true);
    f.context.markBringupOffline('offline');
    assert.equal(f.elements.profileServiceState.textContent,'Inconnu');
    assert.equal(f.elements.statusQueryButton.disabled,true);
});

test('one explicit STATUS POST returns historical native response, never drives live view', async () => {
    const f = fixture();
    let calls = [];
    let release;
    f.context.fetch = (url, opts) => {
        calls.push({url,opts});
        return new Promise(resolve => { release = resolve; });
    };
    f.elements.statusProfile.value = 'MINIMAL';
    f.context.updateDashboard({...snapshot,manage_profile_service:{available:true,busy:false}});
    const requested = f.context.requestProfileStatus();
    assert.equal(f.elements.statusQueryButton.disabled,true);
    await f.context.requestProfileStatus();
    assert.equal(calls.length,1);
    assert.equal(calls[0].url,'/api/profiles/status');
    assert.equal(calls[0].opts.method,'POST');
    assert.deepEqual(JSON.parse(calls[0].opts.body),{profile:'MINIMAL'});
    release({ok:true,status:200,json:async()=>({profile:'MINIMAL',action:'STATUS',
        outcome:'response',success:true,profile_state:2,message:'<script>native</script>',
        active_nodes:['MINIMAL'],failed_nodes:[]})});
    await requested;
    assert.match(f.elements.statusQueryResult.textContent,/RUNNING/);
    assert.match(f.elements.statusQueryResult.textContent,/<script>native<\/script>/);
    assert.equal(f.elements.statusQueryResult.innerHTML,'');
    assert.equal(f.elements.bringupState.textContent,'Non reçu');
    assert.equal(f.elements.bringupCount.textContent,'--');
    assert.equal(f.elements.statusQueryButton.disabled,false);
    f.elements.statusProfile.value = 'NAVIGATION';
    await f.context.requestProfileStatus();
    assert.equal(calls.length,1);
});

test('STATUS timeout or refusal is explicit and never retries', async () => {
    const f = fixture();
    let calls=0;
    f.elements.statusProfile.value='VISION';
    f.context.updateProfileService({available:true,busy:false});
    f.context.fetch = async () => { calls++; return {ok:false,status:504,json:async()=>({
        profile:'VISION',action:'STATUS',outcome:'timeout',message:'Délai dépassé.'
    })}; };
    await f.context.requestProfileStatus();
    assert.equal(calls,1);
    assert.match(f.elements.statusQueryResult.textContent,/504/);
    f.context.fetch = async () => { calls++; throw Error('network'); };
    await f.context.requestProfileStatus();
    assert.equal(calls,2);
    assert.match(f.elements.statusQueryResult.textContent,/Aucun réessai/);
    f.context.markBringupOffline('offline');
    await f.context.requestProfileStatus();
    assert.equal(calls,2);
});
