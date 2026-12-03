// settings-store.js (owner 2026-12-03): the settings the touch screen changes, and maintenance mode, which the
// server switches off at the end of its local day. Node 10 compatible module.
const assert = require('node:assert/strict');
const fs = require('node:fs'), os = require('node:os'), path = require('node:path');
const { createSettingsStore, localDate } = require(path.join(__dirname, '..', 'src', 'settings-store.js'));

function mk(t) {
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'settings-'));
    const d = { file: path.join(dir, 'settings.json'), logs: [], pushed: [], t };
    d.store = () => createSettingsStore({ file: d.file, now: () => d.t, log: e => d.logs.push(`${e.event} ${e.detail}`), onMaintenance: on => d.pushed.push(on) });
    return d;
}

async function testRefusesBadValues() {
    const d = mk(new Date(2026, 11, 3, 15, 0));
    const s = d.store();
    for (const body of [{ maintenanceMode: 'true' }, { maintenanceMode: 1 }, { autoShutdownOnDock: null }, { nope: true }, {}, { maintenanceSince: '2026-12-03' }, null])
        assert.equal(s.write(body), null, `refused: ${JSON.stringify(body)}`);
    assert.equal(fs.existsSync(d.file), false, 'nothing written');
    assert.equal(s.write({ autoShutdownOnDock: true }).autoShutdownOnDock, true);
    assert.deepEqual(d.logs, ['settings.changed autoShutdownOnDock=true']);
}

async function testMaintenanceEndOfDay() {
    // On by the operator at 23:59, the clock passes midnight: off on the next read (timer or page), logged.
    const d = mk(new Date(2026, 11, 3, 23, 59));
    const s = d.store();
    const on = s.write({ maintenanceMode: true });
    assert.equal(on.maintenanceMode, true);
    assert.equal(on.maintenanceSince, '2026-12-03');
    assert.equal(s.read().maintenanceMode, true, 'same day: still on');
    assert.deepEqual(d.logs, ['settings.changed maintenanceMode=true', 'maintenance.on reason=operator']);
    d.t = new Date(2026, 11, 4, 0, 0, 30);
    assert.equal(s.read().maintenanceMode, false, 'after midnight: off');
    assert.equal(d.logs[2], 'maintenance.off reason=end_of_day since=2026-12-03');
    assert.deepEqual(d.pushed, [true, false], 'pages told');
    assert.equal(JSON.parse(fs.readFileSync(d.file, 'utf8')).maintenanceMode, false, 'stored off');
    assert.equal(s.read().maintenanceMode, false);
    assert.equal(d.logs.length, 3, 'logged once');
    // Off by the operator.
    s.write({ maintenanceMode: true });
    s.write({ maintenanceMode: false });
    assert.equal(d.logs.slice(-1)[0], 'maintenance.off reason=operator');
}

async function testMaintenanceFromYesterdayAtStart() {
    // The server (or the PC) restarts on a later day: the first read switches it off.
    const d = mk(new Date(2026, 11, 4, 8, 0));
    fs.writeFileSync(d.file, JSON.stringify({ autoShutdownOnDock: true, maintenanceMode: true, maintenanceSince: '2026-12-03' }));
    const out = d.store().read();
    assert.equal(out.maintenanceMode, false);
    assert.equal(out.autoShutdownOnDock, true, 'the other settings kept');
    assert.deepEqual(d.logs, ['maintenance.off reason=end_of_day since=2026-12-03']);
    // Enabled today: kept after a restart.
    fs.writeFileSync(d.file, JSON.stringify({ maintenanceMode: true, maintenanceSince: localDate(d.t) }));
    assert.equal(d.store().read().maintenanceMode, true);
    // No date stored (hand-edited file): treated as another day.
    fs.writeFileSync(d.file, JSON.stringify({ maintenanceMode: true }));
    assert.equal(d.store().read().maintenanceMode, false);
}

const TESTS = [testRefusesBadValues, testMaintenanceEndOfDay, testMaintenanceFromYesterdayAtStart];
(async () => {
    for (const t of TESTS) await t();
    console.log('settings store tests passed');
})().catch(e => { console.error(e); process.exit(1); });
