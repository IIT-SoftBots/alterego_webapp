// power-monitor.js (P0-1 / P0-2, 2026-12-03): the server reads BatteryStatus.txt every 2 s and keeps `power`.
// Node 10 compatible module; it only reads (no robot command).
const assert = require('node:assert/strict');
const path = require('node:path');
const { setupPowerMonitor, parsePower, READ } = require(path.join(__dirname, '..', 'src', 'power-monitor.js'));

// The file as battery_status.py writes it (the fields the page's old reader parsed), plus the age line READ adds.
const FILE = (o = {}) => `file_age_s=${o.age === undefined ? 1 : o.age}\nbattery_level: ${o.level === undefined ? 63.5 : o.level}\n` +
    `power_alert: ${o.pa ? 'True' : 'False'}\nis_charging: False\nis_docked: False\nneed_for_charge: ${o.nc ? 'True' : 'False'}\n`;

function fakeDeps(reply) {
    const d = { routes: {}, powers: [], logs: [], commands: [], state: { pipelineState: 3 },
        app: { get(p, h) { d.routes[p] = h; } },
        runOnBase: async (cmd, ms) => { d.commands.push(cmd); assert.ok(ms <= 3000); return reply(); },
        getState: () => d.state, setPower: p => d.powers.push(p), log: e => d.logs.push(e) };
    return d;
}

async function testParse() {
    assert.deepEqual(parsePower(FILE()), { powerAlert: false, isCharging: false, isDocked: false, needForCharge: false,
        level: 63.5, fileAgeS: 1, stale: false });
    assert.equal(parsePower(FILE({ age: 31 })).stale, true, 'file older than 30 s: flagged');
    assert.equal(parsePower(FILE({ pa: true, nc: true })).powerAlert, true);
    assert.equal(parsePower('battery_level: 50\npower_alert: False\n'), null, 'missing fields: null');
    assert.equal(parsePower(''), null);
}

async function testReadsAndPublishes() {
    let reply = () => FILE();
    const d = fakeDeps(() => reply());
    const m = setupPowerMonitor(d);
    await m.ready;
    assert.equal(d.powers.length, 1);
    assert.equal(d.powers[0].ok, true);
    assert.equal(d.powers[0].level, 63.5);
    assert.match(d.commands[0], /BatteryStatus\.txt/);
    assert.match(d.commands[0], /stat -c %Y/);
    assert.ok(!/rostopic pub|roslaunch|rosnode kill|poweroff|target_location/.test(READ), 'the server only reads');
    let body; d.routes['/api/power']({}, { json: b => { body = b; } });
    assert.equal(body.level, 63.5);
    // Emergency and need_for_charge changes are logged with the state.
    reply = () => FILE({ pa: true, nc: true });
    await m.read();
    assert.deepEqual(d.logs.map(l => l.event).sort(), ['power.need_for_charge', 'power.power_alert']);
    assert.match(d.logs[0].detail, /^true level=63\.5 state=3$/);
    // A failed read: ok false, no values (the page then makes no battery decision on old values).
    reply = () => { throw Object.assign(new Error('down'), { code: 'ETIMEDOUT' }); };
    await m.read();
    const last = d.powers[d.powers.length - 1];
    assert.equal(last.ok, false);
    assert.equal(last.error, 'ETIMEDOUT');
    assert.equal(last.powerAlert, undefined);
    reply = () => 'garbage';
    await m.read();
    assert.equal(d.powers[d.powers.length - 1].error, 'parse');
}

// The real read command under bash (as the base's SSH shell runs it), on a file 40 s old.
async function testReadCommandShell() {
    const fs = require('node:fs'), os = require('node:os');
    const { execSync } = require('node:child_process');
    const home = fs.mkdtempSync(path.join(os.tmpdir(), 'power-'));
    const dir = path.join(home, 'catkin_ws/src/AlterEGO_Adriano/utils/alterego_battery_status');
    fs.mkdirSync(dir, { recursive: true });
    const f = path.join(dir, 'BatteryStatus.txt');
    fs.writeFileSync(f, FILE().split('\n').slice(1).join('\n'));
    const old = new Date(Date.now() - 40000);
    fs.utimesSync(f, old, old);
    const p = parsePower(execSync(READ, { shell: '/bin/bash', env: { ...process.env, HOME: home } }).toString());
    assert.ok(p, 'parsed');
    assert.ok(p.fileAgeS >= 39 && p.fileAgeS <= 45, `file age ${p.fileAgeS}`);
    assert.equal(p.stale, true);
    fs.unlinkSync(f);
    let out = '';
    try { out = execSync(READ, { shell: '/bin/bash', env: { ...process.env, HOME: home }, stdio: ['ignore', 'pipe', 'ignore'] }).toString(); } catch (e) { out = String(e.stdout || ''); }
    assert.equal(parsePower(out), null, 'missing file: no reading');
}

process.exitCode = 1;
(async () => {
    await testParse();
    await testReadsAndPublishes();
    await testReadCommandShell();
    process.exitCode = 0;
    console.log('power monitor tests passed');
})().catch(e => { console.error(e); process.exit(1); });
