/* Journal UI: simulated DOM, explicit user gestures, clipboard and HTTPS fetch. */
const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('fs');
const path = require('path');
const vm = require('vm');

const source = fs.readFileSync(path.join(__dirname, '../static/journal.js'), 'utf8');
const ids = ['logContainer','journalFilter','journalExchange','journalRefresh','journalReveal',
    'journalCopy','journalClear','journalNotice','maintenanceLock'];
const A = 'a'.repeat(32), B = 'b'.repeat(32), secret = '<img src=x onerror=alert(1)>';
const row = (id, exchange, category, extra = {}) => ({id, exchange_id:exchange, category, source:'Mémoire SBE',
    event:category === 'LISTEN' ? 'HUMAN_RECOGNIZED' : 'AIML_RESULT', time:'2026-12-30T06:24:00.000Z',
    details:{kind:'USER_QUERY', requested_delay_s:60}, has_text: category === 'LISTEN', ...extra});
const rows = [row('db:1', A, 'LISTEN'), row('db:2', A, 'AIML'), row('db:3', B, 'LISTEN')];

class Element {
    constructor(tag) {
        this.tag = tag; this.children = []; this.textContent = ''; this.value = ''; this.disabled = false;
        this.scrollTop = 0; this.scrollHeight = 0; this.clientHeight = 0;
    }
    get options() { return this.children; }
    append(...nodes) { this.children.push(...nodes); }
    replaceChildren(...nodes) { this.children = nodes; }
    setAttribute() {}
    addEventListener(name, action) { this[name] = action; }
    set innerHTML(_) { throw Error('Must never insert private HTML'); }
}
const contents = e => [e.textContent, ...e.children.map(contents)].join(' ');
const flush = () => new Promise(resolve => setImmediate(resolve));
function fixture(protocol = 'https:') {
    const elements = Object.fromEntries(ids.map(id => [id, new Element(id)]));
    elements.journalFilter.value = 'ALL';
    const requests = [], clipboard = [], pending = [];
    const window = {location:{protocol}, addEventListener() {}};
    const context = vm.createContext({window, document:{getElementById:id=>elements[id],
        createElement:tag=>new Element(tag), hidden:false}, AbortController,
        setTimeout() {}, clearTimeout() {}, navigator:{clipboard:{writeText:async text=>clipboard.push(text)}},
        fetch: async (url, opts) => {
            assert.equal(url,'/api/journal/read');
            const body = JSON.parse(opts.body);
            requests.push({body, opts});
            return await new Promise(resolve => pending.push((data, status=200) =>
                resolve({ok:status===200,status,json:async()=>data})));
        }
    });
    vm.runInContext(source,context);
    return {elements, requests, clipboard, pending, journal:window.qboJournal,
        answer(data, status) { pending.shift()(data,status); }};
}
const response = (events, exchange_id=null, text_revealed=false) =>
    ({outcome:'ok',events,exchange_id,text_revealed,truncated:false});

test('metadata default, filters, selected-row copy does not reveal text', async () => {
    const f = fixture();
    f.journal.update([]);
    assert.deepEqual(f.requests[0].body,{recent:true});
    f.answer(response(rows.map(e=>({...e,text:secret}))));
    await flush();
    assert.doesNotMatch(contents(f.elements.logContainer), /onerror/);
    f.elements.journalFilter.value = 'AIML'; f.elements.journalFilter.change();
    assert.equal(f.elements.logContainer.children.length,1);
    await f.elements.journalCopy.click();
    assert.match(f.clipboard[0], /AIML_RESULT/);
    assert.doesNotMatch(f.clipboard[0], /HUMAN_RECOGNIZED|onerror/);
    f.elements.journalFilter.value = 'ALL'; f.elements.journalFilter.change();
    const check = f.elements.logContainer.children[0].children[0];
    check.checked = true; check.change();
    await f.elements.journalCopy.click();
    assert.equal(f.clipboard[1].split('\n').length,2);
    assert.equal(f.requests.length,1);
});

test('one explicit reveal request, safe textContent, copy, hide and switch exchange', async () => {
    const f = fixture(); f.journal.update([]); f.answer(response(rows)); await flush();
    f.elements.journalExchange.value = A; f.elements.journalExchange.change();
    assert.deepEqual(f.requests[1].body,{exchange_id:A,show_text:false});
    f.answer(response(rows.slice(0,2),A)); await flush();
    assert.equal(f.elements.journalReveal.disabled,false);
    f.elements.journalReveal.click();
    assert.deepEqual(f.requests[2].body,{exchange_id:A,show_text:true});
    f.answer(response([{...rows[0],text:secret},rows[1]],A,true)); await flush();
    assert.match(contents(f.elements.logContainer), /onerror/);
    await f.elements.journalCopy.click(); assert.match(f.clipboard[0], /onerror/);
    f.elements.journalReveal.click();
    assert.doesNotMatch(contents(f.elements.logContainer), /onerror/);
    await f.elements.journalCopy.click(); assert.doesNotMatch(f.clipboard[1], /onerror/);
    f.elements.journalExchange.value = B; f.elements.journalExchange.change();
    assert.deepEqual(f.requests[3].body,{exchange_id:B,show_text:false});
    f.answer(response([rows[2]],B)); await flush();
    assert.doesNotMatch(contents(f.elements.logContainer), /onerror/);
});

test('disconnect during text request discards delayed response', async () => {
    const f = fixture(); f.journal.update([]); f.answer(response(rows)); await flush();
    f.elements.journalExchange.value=A; f.elements.journalExchange.change();
    f.answer(response(rows.slice(0,2),A)); await flush();
    f.elements.journalReveal.click();
    f.journal.offline();
    f.answer(response([{...rows[0],text:secret}],A,true)); await flush();
    assert.doesNotMatch(contents(f.elements.logContainer), /onerror/);
    assert.equal(f.elements.journalCopy.disabled,true);
});

test('switch before reveal response discards old text; new exchange metadata only', async () => {
    const f = fixture(); f.journal.update([]); f.answer(response(rows)); await flush();
    f.elements.journalExchange.value=A; f.elements.journalExchange.change();
    f.answer(response(rows.slice(0,2),A)); await flush();
    f.elements.journalReveal.click();
    f.elements.journalExchange.value=B; f.elements.journalExchange.change();
    f.answer(response([{...rows[0],text:secret}],A,true)); await flush();
    assert.deepEqual(f.requests[3].body,{exchange_id:B,show_text:false});
    f.answer(response([rows[2]],B)); await flush();
    assert.doesNotMatch(contents(f.elements.logContainer), /onerror/);
});

test('standalone HTTP never queries private memory and native events remain usable', async () => {
    const f = fixture('http:');
    f.journal.update([{id:'live:1',category:'ENERGY',source:'QBoard3',event:'DIAGNOSTIC',
        time: null, details:{state:'ERROR'}, exchange_id:null, has_text:false}]);
    assert.equal(f.requests.length,0);
    assert.match(contents(f.elements.logContainer), /Date non qualifiée/);
    await f.elements.journalCopy.click();
    assert.match(f.clipboard[0], /ERROR/);
    assert.equal(f.elements.journalReveal.disabled,true);
});
