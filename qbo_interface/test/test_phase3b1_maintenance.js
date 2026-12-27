/* Browser authorization with a simulated DOM and HTTP responses. */
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');

const source = fs.readFileSync(path.join(__dirname, '../static/maintenance.js'), 'utf8');
const TOKEN = 'a'.repeat(64);
const KEY = 'b'.repeat(64);
const locked = {configured: true, lease_active: false, authorized: false,
    expires_in_s: null, commands_enabled: false};
const active = {...locked, lease_active: true, authorized: true, expires_in_s: 300};

function fixture(initial = locked) {
    const elements = Object.fromEntries(['maintenanceKey', 'maintenanceUnlock', 'maintenanceLock',
        'maintenanceBadge', 'maintenanceNotice', 'profileStart', 'profileStop', 'profileRestart',
        'profileReconcile', 'statusProfile', 'commandNotice', 'commandResult'].map(id => [id, {
        disabled: true, value: '', textContent: '',
        addEventListener(name, fn) { this[name] = fn; }
    }]));
    elements.statusProfile.value = 'MINIMAL';
    const queue = [{status: 200, data: initial}];
    const calls = [];
    let poll;
    const context = vm.createContext({
        document: {getElementById: id => elements[id]},
        window: {location:{protocol:'http:'}, confirm: () => true},
        fetch: async (url, opts) => {
            calls.push({url, opts});
            const r = queue.shift();
            if (!r) throw Error('Unexpected request');
            if (r.error) throw Error('Network failed');
            return {ok: r.status === 200, status: r.status, json: async () => r.data};
        },
        AbortController, setTimeout, clearTimeout,
        setInterval: fn => { poll = fn; },
    });
    vm.runInContext(source, context);
    return {elements, queue, calls, poll: () => poll()};
}
const next = () => new Promise(resolve => setImmediate(resolve));

test('locked by default, unconfigured disables input', async () => {
    const f = fixture({...locked, configured: false});
    await next();
    assert.equal(f.elements.maintenanceBadge.textContent, 'Non configuré');
    assert.equal(f.elements.maintenanceUnlock.disabled, true);
    assert.equal(f.elements.maintenanceLock.disabled, true);
    assert.equal(f.calls.length, 1);
});

test('one explicit unlock, bearer only in subsequent request, explicit lock', async () => {
    const f = fixture();
    await next();
    assert.equal(f.elements.maintenanceBadge.textContent, 'Verrouillé');
    f.elements.maintenanceKey.value = KEY;
    f.queue.push({status: 200, data: {...active, outcome: 'unlocked', token: TOKEN}});
    await f.elements.maintenanceUnlock.click();
    assert.equal(f.elements.maintenanceKey.value, '');
    assert.equal(f.elements.maintenanceBadge.textContent, 'Autorisé');
    assert.equal(f.elements.maintenanceLock.disabled, false);
    assert.equal(f.calls[1].url, '/api/maintenance/unlock');
    assert.equal(JSON.parse(f.calls[1].opts.body).key, KEY);
    assert.equal(f.calls[1].opts.credentials, 'omit');
    assert.equal(f.calls[1].opts.cache, 'no-store');
    assert.equal(f.calls[1].opts.redirect, 'error');
    f.queue.push({status: 200, data: active});
    await f.poll();
    assert.equal(f.calls[2].opts.headers.Authorization, 'Bearer ' + TOKEN);
    f.queue.push({status: 200, data: {...locked, outcome: 'locked'}});
    await f.elements.maintenanceLock.click();
    assert.equal(f.elements.maintenanceBadge.textContent, 'Verrouillé');
    assert.equal(f.calls[3].url, '/api/maintenance/lock');
    assert.equal(f.calls[3].opts.headers.Authorization, 'Bearer ' + TOKEN);
    assert.equal(f.elements.maintenanceLock.disabled, true);
    f.queue.push({status: 200, data: locked});
    await f.poll();
    assert.equal(f.calls[4].opts.headers.Authorization, undefined);
});

test('refused key not retried and token not persisted', async () => {
    const f = fixture();
    await next();
    f.elements.maintenanceKey.value = KEY;
    f.queue.push({status: 401, data: {...locked, outcome: 'invalid_key'}});
    await f.elements.maintenanceUnlock.click();
    assert.equal(f.elements.maintenanceNotice.textContent, 'Clé refusée.');
    assert.equal(f.elements.maintenanceKey.value, '');
    assert.equal(f.calls.length, 2);
    assert.equal(f.elements.maintenanceLock.disabled, true);
});

test('expiry and network failure clear bearer and never reauthenticate', async () => {
    const f = fixture();
    await next();
    f.elements.maintenanceKey.value = KEY;
    f.queue.push({status: 200, data: {...active, outcome: 'unlocked', token: TOKEN}});
    await f.elements.maintenanceUnlock.click();
    f.queue.push({status: 200, data: locked});
    await f.poll();
    assert.equal(f.elements.maintenanceBadge.textContent, 'Verrouillé');
    f.elements.maintenanceKey.value = KEY;
    f.queue.push({status: 200, data: {...active, outcome: 'unlocked', token: TOKEN}});
    await f.elements.maintenanceUnlock.click();
    f.queue.push({error:true});
    await f.poll();
    assert.equal(f.elements.maintenanceBadge.textContent, 'Inconnu');
    f.queue.push({status: 200, data: {...locked, lease_active: true}});
    await f.poll();
    assert.equal(f.calls.at(-1).opts.headers.Authorization, undefined);
    assert.equal(f.elements.maintenanceBadge.textContent, 'Autre session');
});

test('commands require a valid lease and concrete profile, then send only one explicit POST', async () => {
    const f = fixture();
    await next();
    assert.equal(f.elements.profileStart.disabled, true);
    f.elements.maintenanceKey.value = KEY;
    f.queue.push({status:200,data:{...active, outcome:'unlocked',token:TOKEN,commands_enabled:true}});
    await f.elements.maintenanceUnlock.click();
    const ready = {...active,commands_enabled:true,control:{allowed:true,busy:false,
        profiles:[{name:'MINIMAL',state:'NOT_TRACKED'}]}};
    f.queue.push({status:200,data:ready});
    await f.poll();
    assert.equal(f.elements.profileStart.disabled,false);
    assert.equal(f.elements.profileStop.disabled,true);
    f.queue.push({status:200,data:{outcome:'response',success:true,profile_state:2,message:'running'}});
    f.queue.push({status:200,data:{...ready,control:{...ready.control,profiles:[{name:'MINIMAL',state:'RUNNING'}]}}});
    await f.elements.profileStart.click();
    const commands=f.calls.filter(c=>c.url==='/api/profiles/command');
    assert.equal(commands.length,1);
    assert.deepEqual(JSON.parse(commands[0].opts.body),{profile:'MINIMAL',action:'START',confirm:true});
    assert.equal(f.elements.profileStop.disabled,false);
    assert.equal(f.elements.profileStart.disabled,true);
});
