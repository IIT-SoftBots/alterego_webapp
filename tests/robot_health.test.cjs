// robot-health.js (2026-12-02): reboot and master checks that keep the saved state true. Node 10 compatible module.
const assert = require('node:assert/strict');
const http = require('node:http');
const net = require('node:net');
const path = require('node:path');
const { setupRobotHealth, probeMaster } = require(path.join(__dirname, '..', 'src', 'robot-health.js'));

const LOCAL_BOOT = require('node:fs').readFileSync('/proc/sys/kernel/random/boot_id', 'utf8').trim();

function freePort() {
    return new Promise(r => { const s = net.createServer().listen(0, '127.0.0.1', () => { const p = s.address().port; s.close(() => r(p)); }); });
}

async function testProbe() {
    // probeMaster always uses 11311; check the three outcomes through a server on 11311 when it is free.
    const busy = await new Promise(r => { const s = net.createServer().once('error', () => r(true)).listen(11311, '127.0.0.1', () => s.close(() => r(false))); });
    if (busy) { console.log('11311 busy here: probe test skipped'); return; }
    assert.equal(await probeMaster('127.0.0.1', 1000), false, 'nothing on 11311 = refused = false');
    const srv = http.createServer((req, res) => { req.resume(); res.end('<methodResponse/>'); }).listen(11311, '127.0.0.1');
    await new Promise(r => srv.once('listening', r));
    assert.equal(await probeMaster('127.0.0.1', 1000), true, 'answer = true');
    srv.close();
    assert.equal(await probeMaster('10.255.255.1', 300), null, 'timeout = unknown');
}

// Fake deps; master answers through probeMaster on 127.0.0.1 (refused when nothing listens on 11311).
function fakeDeps(state, base) {
    const d = { routes: {}, resets: [], logs: [], state,
        app: { get(p, h) { d.routes[p] = h; } },
        getBaseIp: () => '127.0.0.1',
        runOnBase: async cmd => { if (!base.up) throw new Error('down'); return cmd.includes('boot_id') ? base.bootId + '\n' : ''; },
        getState: () => d.state,
        resetToInit: (reason, popup) => { d.resets.push({ reason, popup }); d.state = { ...d.state, pipelineState: 0, isPowered: false }; },
        setBootIds: ids => { d.state = { ...d.state, bootIds: ids }; },
        log: e => d.logs.push(e) };
    return d;
}

async function testReboot() {
    // First run after the deploy: no ids saved -> stored, no reset.
    let base = { up: true, bootId: 'B1' };
    let d = fakeDeps({ pipelineState: 4, isPowered: true }, base);
    let h = setupRobotHealth(d); await h.ready;
    assert.equal(d.resets.length, 0, 'no saved ids: no reset');
    assert.deepEqual(d.state.bootIds, { vision: LOCAL_BOOT, base: 'B1' });

    // Vision rebooted (saved id differs from this boot): reset even while the base is still down.
    base = { up: false };
    d = fakeDeps({ pipelineState: 4, isPowered: true, bootIds: { vision: 'OLD', base: 'B1' } }, base);
    h = setupRobotHealth(d); await h.ready;
    assert.equal(d.resets.length, 1); assert.equal(d.resets[0].reason, 'reboot_vision');
    assert.equal(d.state.pipelineState, 0);
    assert.deepEqual(d.state.bootIds, { vision: LOCAL_BOOT, base: 'B1' }, 'base id kept until the base answers');

    // Base rebooted alone while working: reset; already INIT: no second reset.
    base = { up: true, bootId: 'B2' };
    d = fakeDeps({ pipelineState: 3, isPowered: true, bootIds: { vision: LOCAL_BOOT, base: 'B1' } }, base);
    h = setupRobotHealth(d); await h.ready;
    assert.deepEqual(d.resets.map(r => r.reason), ['reboot_base']);
    await h.check();
    assert.equal(d.resets.length, 1, 'same boot: no more resets');

    // Same boots, INIT: nothing.
    d = fakeDeps({ pipelineState: 0, isPowered: false, bootIds: { vision: LOCAL_BOOT, base: 'B2' } }, base);
    h = setupRobotHealth(d); await h.ready;
    assert.equal(d.resets.length, 0);
}

async function testMasterDown() {
    const busy = await new Promise(r => { const s = net.createServer().once('error', () => r(true)).listen(11311, '127.0.0.1', () => s.close(() => r(false))); });
    if (busy) { console.log('11311 busy here: master-down test skipped'); return; }
    const base = { up: true, bootId: 'B' };
    // PAUSED, master refused: reset only at the 5th check in a row (Spegni keeps PAUSED for 18 s with no master).
    let d = fakeDeps({ pipelineState: 4, isPowered: true, bootIds: { vision: LOCAL_BOOT, base: 'B' } }, base);
    let h = setupRobotHealth(d); await h.ready;   // check 1
    for (let i = 0; i < 3; i++) await h.check();
    assert.equal(d.resets.length, 0, '4 checks: still nothing');
    await h.check();
    assert.deepEqual(d.resets.map(r => r.reason), ['master_down']);
    // Base unreachable: the refusal proves nothing, never a reset.
    d = fakeDeps({ pipelineState: 3, isPowered: true, bootIds: { vision: LOCAL_BOOT, base: 'B' } }, { up: false });
    h = setupRobotHealth(d); await h.ready;
    for (let i = 0; i < 6; i++) await h.check();
    assert.equal(d.resets.length, 0, 'base unreachable: no reset');
    // Docked / starting: not touched.
    d = fakeDeps({ pipelineState: 1, isPowered: true, bootIds: { vision: LOCAL_BOOT, base: 'B' } }, base);
    h = setupRobotHealth(d); await h.ready;
    for (let i = 0; i < 6; i++) await h.check();
    assert.equal(d.resets.length, 0, 'start-up stage: no reset');
    // /api/ros-master route.
    let body; await d.routes['/api/ros-master']({}, { json: b => { body = b; } });
    assert.deepEqual(body, { up: false });
}

process.exitCode = 1;
(async () => {
    await testProbe();
    await testReboot();
    await testMasterDown();
    process.exitCode = 0;
    console.log('robot health tests passed');
})().catch(e => { console.error(e); process.exit(1); });
