// websocket.js: the REAL server merge of stateUpdate messages, loaded with a fake 'ws' module and its state.json in a
// temporary folder (the module writes state.json next to itself).
const assert = require('node:assert/strict');
const fs = require('node:fs'), os = require('node:os'), path = require('node:path'), vm = require('node:vm');
const { EventEmitter } = require('node:events');

function loadServer(saved) {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'wsstate-'));
    if (saved !== undefined) fs.writeFileSync(path.join(dir, 'state.json'), saved);
    class Server extends EventEmitter { constructor() { super(); this.clients = new Set(); } }
    const fakeWs = { Server, OPEN: 1 };
    const mod = { exports: {} };
    const src = fs.readFileSync(path.join(__dirname, '..', 'src', 'js', 'websocket.js'), 'utf8');
    const req = n => n === 'ws' ? fakeWs : require(n);
    const timers = [];
    vm.runInThisContext(`(function (require, module, exports, __dirname, setInterval) {${src}\n})`)(
        req, mod, mod.exports, dir, (f, ms) => { timers.push([f, ms]); return 0; });
    const srv = mod.exports;
    const page = () => {
        const c = new EventEmitter();
        c.readyState = 1; c.got = []; c.send = m => c.got.push(JSON.parse(m)); c.ping = () => {};
        srv.wss.clients.add(c); srv.wss.emit('connection', c);
        c.say = data => c.emit('message', JSON.stringify({ type: 'stateUpdate', data }));
        c.last = () => c.got[c.got.length - 1].data;
        return c;
    };
    return { srv, page };
}

// Review round 7, item 1: the server owns navSeq. A page that lags behind (lower or equal own copy) still moves the
// counter forward, so the kiosk's Home (homeCancelled: navSeq > the value at its start) sees the target as a cancel.
async function testNavSeqServerOwned() {
    const { srv, page } = loadServer();
    const kiosk = page(), phone = page();
    kiosk.say({ navMode: 'going', navSeq: 1 });
    kiosk.say({ navMode: 'going', navSeq: 2 });
    kiosk.say({ navMode: 'going', navSeq: 3 });
    const atHome = kiosk.last().navSeq;   // the kiosk's Home starts here
    assert.equal(atHome, 3);
    phone.say({ navMode: 'interrupt', navSeq: 2 });   // lagging page: lower
    assert.ok(kiosk.last().navSeq > atHome, `lower value still counts (${kiosk.last().navSeq} > ${atHome})`);
    const after = kiosk.last().navSeq;
    phone.say({ navMode: 'going', navTarget: 'Mostra1', navSeq: after });   // equal
    assert.ok(kiosk.last().navSeq > after, `equal value still counts (${kiosk.last().navSeq} > ${after})`);
    assert.equal(srv.getPageState().navSeq, kiosk.last().navSeq, 'broadcast is the stored value');
    // An update without navSeq does not move it.
    const n = srv.getPageState().navSeq;
    phone.say({ isRunning: false });
    assert.equal(srv.getPageState().navSeq, n);
}

// Review round 8: a state.json without navSeq (none, a parse failure, the tracked copy) still gives every broadcast a
// navSeq key, so a kiosk tab drops its old higher value (main.js: Object.assign takes it even if lower) and a Home
// started after the server restart sees a phone's Interrompi as a cancel.
async function testNavSeqAfterRestart() {
    for (const saved of [undefined, '{ broken', JSON.stringify({ isPowered: true, pipelineState: 3 })]) {
        const { page } = loadServer(saved);
        const kioskState = { navSeq: 7 };   // the tab's value from before the restart
        const kiosk = page(), phone = page();
        Object.assign(kioskState, kiosk.got[0].data);
        assert.equal(kioskState.navSeq, 0, `saved=${saved}: the first state carries navSeq 0`);
        const token = kioskState.navSeq;   // a Home starts
        phone.say({ navMode: 'interrupt', navSeq: 1 });
        Object.assign(kioskState, kiosk.last());
        assert.ok(kioskState.navSeq > token, `saved=${saved}: the phone's Interrompi cancels (${kioskState.navSeq} > ${token})`);
    }
}

(async () => {
    for (const t of [testNavSeqServerOwned, testNavSeqAfterRestart]) await t();
    console.log('websocket state tests passed');
})().catch(e => { console.error(e); process.exit(1); });
