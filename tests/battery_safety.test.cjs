// Owner 2026-12-04 (the robot shut down at 3 % away from the dock): level-based low-battery home (P0-2 minimal),
// critical level 10 %: home + popup (the autonomy node is the only speaker), quiet homing (no STT, head still, no
// idle gestures), and the guard polygon below 40 % for the operator's targets.
const assert = require('node:assert/strict');
const { loadWorkflow, R } = require('./startup_fixes.test.cjs');
const ws = { send() {} };
const tick = async w => { await w.log.interval(); await new Promise(r => setTimeout(r, 20)); };
const battery = (o = {}) => ({ timerIsSet: () => true, getState: () => 3, getNeedCharge: () => true,
    checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false, getReadingAgeMs: () => 1000,
    getBatteryLevel: () => 11, ...o });
const homes = w => w.log.events.filter(e => e.event === 'battery.home_webapp').length;

async function testNeedChargeAlreadyTrue() {
    // need_for_charge was already true at the first reading: no change, and the old code never went home.
    const w = await loadWorkflow({ present: new Set(), battery: battery() });
    await w.wf.startPowerMonitor(ws, { pipelineState: 3, startMode: 'full' }, R);
    await tick(w); await tick(w);
    assert.equal(homes(w), 1, 'home once, on the level');
    const s = await loadWorkflow({ present: new Set(), battery: battery({ getReadingAgeMs: () => 60000 }) });
    await s.wf.startPowerMonitor(ws, { pipelineState: 3, startMode: 'full' }, R);
    await tick(s);
    assert.equal(homes(s), 0, 'stale reading: no home');
}

async function testCriticalLevel() {
    // 10 % or less with need_for_charge still false: home anyway, and the popup on the kiosk page. The webapp itself
    // neither speaks nor plays a sound (the autonomy node does); is_docked true is ignored.
    const w = await loadWorkflow({ present: new Set(), globals: { location: { hostname: 'localhost', port: '3000' } },
        battery: battery({ getNeedCharge: () => false, getBatteryLevel: () => 9, getIsDocked: () => true, getIsCharging: () => true }) });
    await w.wf.startPowerMonitor(ws, { pipelineState: 3, startMode: 'full' }, R);
    await tick(w);
    assert.equal(homes(w), 1, 'critical: home without need_for_charge');
    assert.ok(w.log.popups.includes('Batteria quasi scarica'));
    assert.ok(!w.log.launches.concat(w.log.commands).some(c => c.includes('play_sound')), 'no webapp sound');
    const n = await loadWorkflow({ present: new Set(), battery: battery({ getNeedCharge: () => false, getBatteryLevel: () => 11 }) });
    await n.wf.startPowerMonitor(ws, { pipelineState: 3, startMode: 'full' }, R);
    await tick(n);
    assert.equal(homes(n), 0, '11 % without need_for_charge: no home');
    const { wf } = n;
    const s = { active: false, min: null, lastAt: -Infinity };
    assert.equal(wf.alarmStep(s, 11, 0, false), false, 'above critical');
    assert.equal(wf.alarmStep(s, 9, 1000, false), true);
    assert.equal(wf.alarmStep(s, 9, 30000, false), false, 'not before repeat_ms');
    assert.equal(wf.alarmStep(s, 8, 62000, false), true);
    assert.equal(wf.alarmStep(s, 10, 130000, false), true, '+2 jitter is not charging');
    assert.equal(wf.alarmStep(s, 13, 200000, false), false, 'level 5 above its lowest: charging');
    assert.equal(wf.alarmStep({ active: false, min: null, lastAt: -Infinity }, 5, 0, true), false, 'DOCKED: silent');
    assert.ok(wf.isKioskPage({ hostname: 'localhost', port: '3000' }) && !wf.isKioskPage({ hostname: '10.70.114.115', port: '3000' }));
}

async function testQuietHoming() {
    const { wf } = await loadWorkflow({ present: new Set() });
    const c = wf.homingCommand(R);
    for (const re of [/tour\/command std_msgs\/String "data: go_home"/, /head_attention\/arbiter\/enable "data: false"/,
        /face_tracking\/auto_mode_status std_msgs\/Bool "data: false"/, /set_idle_gesture "data: false"/,
        /rosnode kill \/robot_adriano/]) assert.match(c, re);
    assert.ok(!c.includes("'"), 'no single quote (bash -c)');
}

async function testGeofence() {
    const state = () => ({ pipelineState: 3, startMode: 'full' });
    let w = await loadWorkflow({ present: new Set(), battery: { getBatteryLevel: () => 35, getReadingAgeMs: () => 1000 } });
    assert.equal(await w.wf.navigateTo(ws, state(), R, 'Mostra3'), false, 'below 40 %: Mostra3 is outside the polygon');
    assert.ok(w.log.popups.includes('Batteria bassa'));
    assert.ok(!w.log.commands.some(c => c.includes('target_location')));
    assert.equal(await w.wf.navigateTo(ws, state(), R, 'Mostra1'), true, 'Mostra1 is inside');
    assert.equal(await w.wf.navigateTo(ws, state(), R, 'DockStation'), true, 'home always allowed');
    w = await loadWorkflow({ present: new Set(), battery: { getBatteryLevel: () => 60, getReadingAgeMs: () => 1000 } });
    assert.equal(await w.wf.navigateTo(ws, state(), R, 'Mostra3'), true, 'above the guard: allowed');
    const P = w.wf.insidePolygon;
    assert.ok(P({ x: 3.17, y: -3.40 }) && P({ x: 1.61, y: -1.05 }), 'Mostra1, and a point on the edge');
    assert.ok(!P({ x: 0.5, y: 0.2 }) && !P({ x: 1.45, y: -10.33 }) && !P({ x: 9.0, y: -4.0 }), 'dock, Mostra2, past the pillars');
}

process.exitCode = 1;
(async () => {
    await testNeedChargeAlreadyTrue();
    await testCriticalLevel();
    await testQuietHoming();
    await testGeofence();
    console.log('battery safety tests passed');
    process.exitCode = 0;
})().catch(e => { console.error(e); process.exitCode = 1; });
