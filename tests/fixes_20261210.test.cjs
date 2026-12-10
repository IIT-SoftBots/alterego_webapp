// Owner fixes of 2026-12-10 (FIX_PLAN P4 P5 P6 P8 P10 P11 P14). Run: node --experimental-vm-modules tests/fixes_20261210.test.cjs
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { loadWorkflow, R } = require('./startup_fixes.test.cjs');

const TTS = `/${R}/text2speech`, STT = `/${R}/speech2text`, AUTO = '/adriano_autonomy';
const tour = st => `{"data": ${JSON.stringify(JSON.stringify(st))}}\n`;
const waitFor = async pred => { for (let i = 0; i < 400 && !pred(); i++) await new Promise(r => setTimeout(r, 5)); };
const relaunching = present => c => {
    if (/launch_tts/.test(c)) present.add(TTS);
    if (/launch_stt/.test(c)) present.add(STT);
    if (/autonomy\.launch/.test(c)) present.add(AUTO);
};

const POSE = (x, y) => `header:\n  seq: 7\npose:\n  pose:\n    position:\n      x: ${x}\n      y: ${y}\n      z: 0.0\n`;
const STATUS = `header:\n  seq: 1\nstatus_list:\n  -\n    goal_id:\n      id: "a"\n    status: 3\n    text: ""\n  -\n    goal_id:\n      id: "b"\n    status: 4\n    text: "aborted"\n`;

async function testLastGoalStatus() {
    const { wf } = await loadWorkflow({ present: new Set() });
    assert.equal(wf.lastGoalStatus(STATUS), 4, 'the newest goal');
    assert.equal(wf.lastGoalStatus('header:\n  seq: 1\nstatus_list: []\n'), null);
    assert.equal(wf.lastGoalStatus(null), null);
}

// P11: an aborted drive home gets DockStation again after HOME_RESEND_MS; the operator is told once after 3 resends;
// SUCCEEDED (docking alignment) never resends; a Power Off / emergency ends the wait.
async function testHomeNeverGivesUp() {
    let reached = false, status = 4, t = 0;
    const w = await loadWorkflow({ present: new Set(), api: {
        targetReachedCheck: async () => reached, getTopicValue: async () => STATUS.replace('status: 4', `status: ${status}`) } });
    const sleep = async ms => { t += ms; if (t >= 80000) reached = true; };
    assert.equal(await w.wf.waitHome({ send() {} }, R, 0, () => t, sleep), true);
    const docks = w.log.commands.filter(c => /target_location.*DOCK_STATION/.test(c));
    assert.ok(docks.length >= 4 && docks.length <= 6, `about one DockStation per 15 s of failure: ${docks.length}`);
    assert.equal(w.log.popups.filter(p => p === 'Ritorno alla base difficile').length, 1, 'operator told once');
    // SUCCEEDED: no resend while the docking alignment may still run (K4: 30 s)
    reached = false; status = 3; t = 0;
    const early = async ms => { t += ms; if (t >= 20000) reached = true; };
    const w2 = await loadWorkflow({ present: new Set(), api: {
        targetReachedCheck: async () => reached, getTopicValue: async () => STATUS.replace('status: 4', 'status: 3') } });
    assert.equal(await w2.wf.waitHome({ send() {} }, R, 0, () => t, early), true);
    assert.equal(w2.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 0, 'alignment after SUCCEEDED: no resend');
    // K4: SUCCEEDED and no goal_reached for 30 s: DockStation again; the operator is told once after 90 s
    reached = false; t = 0;
    const late = async ms => { t += ms; if (t >= 100000) reached = true; };
    const w5 = await loadWorkflow({ present: new Set(), api: {
        targetReachedCheck: async () => reached, getTopicValue: async () => STATUS.replace('status: 4', 'status: 3') } });
    assert.equal(await w5.wf.waitHome({ send() {} }, R, 0, () => t, late), true);
    assert.equal(w5.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 3, 'K4: one DockStation per 30 s');
    assert.equal(w5.log.popups.filter(p => p === 'Ritorno alla base difficile').length, 1, 'K4: told once');
    // ABORTED, then the ended goal leaves status_list (empty list): still resent (the last status seen counts)
    reached = false; t = 0; let reads = 0;
    const w4 = await loadWorkflow({ present: new Set(), api: { targetReachedCheck: async () => reached,
        getTopicValue: async () => (++reads <= 2 ? STATUS : 'header:\n  seq: 2\nstatus_list: []\n') } });
    assert.equal(await w4.wf.waitHome({ send() {} }, R, 0, () => t, sleep), true);
    assert.ok(w4.log.commands.filter(c => /DOCK_STATION/.test(c)).length >= 4, 'resent after the goal left the list');
    // emergency ends the wait
    let n = 0;
    const w3 = await loadWorkflow({ present: new Set(), api: { targetReachedCheck: async () => false, getTopicValue: async () => '' } });
    const done = w3.wf.waitHome({ send() {} }, R, 0, () => 0, async () => { if (++n === 3) await w3.wf.emergencyButtonPressed({ send() {} }, { pipelineState: 3 }, R); });
    assert.equal(await done, false, 'emergency ends the Home wait');
}

// P5: Pausa during a tour stops the drive and remembers the station; Riprendi continues there.
async function testPauseResumeTour() {
    const present = new Set([TTS, STT, AUTO]);
    const tourOut = { value: tour({ state: 'NAVIGATING', station: 'Mostra2' }) };   // read by fetch (readTourStatus)
    // K5: the station comes from localization: near Mostra1 -> the next station, Mostra3 (amcl_pose is latched)
    const w = await loadWorkflow({ present, autonomy: true, tourOut, onLaunch: relaunching(present), waitReply: c =>
        tour(/data: start/.test(c) ? { state: 'NAVIGATING', station: 'Mostra3' } : { state: 'IDLE', station: 'Mostra1' }),
        api: { getTopicValue: async t => (/amcl_pose/.test(t) ? POSE(3.5, -4.5) : '') } });
    const state = { pipelineState: 3, startMode: 'tour' };
    const ws = { send() {} };
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
    assert.ok(w.log.commands.some(c => /move_base\/cancel/.test(c)), 'Pausa cancels the move_base goal');
    assert.ok(w.log.launches.some(c => /pkill -INT -f .*speech2text_multilang|kill_speech/.test(c)));
    tourOut.value = tour({ state: 'IDLE', station: 'Mostra1' });   // the relaunched tour
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
    await waitFor(() => w.log.launches.some(c => /data: start Mostra3/.test(c)));
    assert.ok(w.log.launches.some(c => /data: start Mostra3/.test(c)), 'Riprendi continues the tour at Mostra3');
    const cancel = w.log.order.findIndex(c => /move_base\/cancel/.test(String(c)));
    assert.ok(cancel >= 0 && cancel < w.log.order.indexOf('pause.drive'), 'K5: the base stops before the station is read');
}

// P5: Pausa during a Home drive ends that routine's wait; Riprendi drives home again.
async function testPauseResumeHome() {
    const present = new Set([TTS, STT]);
    let reached = false;
    const w = await loadWorkflow({ present, onLaunch: relaunching(present),
        api: { targetReachedCheck: async () => reached, getTopicValue: async () => '' } });
    const state = { pipelineState: 3, startMode: 'full' };
    const ws = { send() {} };
    const home = w.wf.robotHomeClick(ws, state, R);
    await waitFor(() => w.log.commands.some(c => /DOCK_STATION/.test(c)));
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
    assert.equal(await home, false, 'the paused Home routine stops waiting (no docking)');
    assert.ok(!w.log.calls.includes('docking'));
    reached = true;
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
    await waitFor(() => w.log.calls.includes('docking'));
    assert.equal(w.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 2, 'Riprendi sends DockStation again');
    assert.ok(w.log.calls.includes('docking'), 'and docks');
}

// K5: the station after the nearest one in the route (localization)
async function testNextStation() {
    const { wf } = await loadWorkflow({ present: new Set() });
    assert.equal(JSON.stringify(wf.poseXY(POSE(3.5, -4.5))), '[3.5,-4.5]');
    assert.equal(wf.poseXY(''), null);
    assert.equal(wf.nextStation(3.5, -4.5), 'Mostra3', 'near Mostra1');
    assert.equal(wf.nextStation(5.4, -14), 'Mostra1', 'at Mostra3: the route starts again');
}

// K8: a battery return due while Pausa runs wins: no PAUSED, the battery screen stays, the webapp drives home.
async function testBatteryWinsOverPause() {
    const present = new Set([TTS, STT]);
    const w = await loadWorkflow({ present, battery: { getNeedCharge: () => true, getReadingAgeMs: () => 1000, getBatteryLevel: () => 15 } });
    const state = { pipelineState: 3, startMode: 'full' };
    const states = [];
    const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true, 'isRunning false, as a battery return');
    assert.ok(!states.includes(4) && state.pipelineState === 3, 'not PAUSED');
    assert.ok(w.log.events.some(e => e.event === 'pause.battery_wins'));
    assert.equal(JSON.stringify(w.log.batteryHome), '[true]', 'battery screen on, not switched off');
    await waitFor(() => w.log.commands.some(c => /DOCK_STATION/.test(c)));
    assert.ok(w.log.commands.some(c => /DOCK_STATION/.test(c)), 'drives home');
}

// K7: a failed Pausa restarts the drive it cancelled.
async function testFailedPauseRestartsHome() {
    const present = new Set([TTS, STT]);
    let reached = false;   // set at the end: the Home loops would keep the process alive
    const w = await loadWorkflow({ present, stuck: new Set([STT]), api: { targetReachedCheck: async () => reached, getTopicValue: async () => '' } });
    const state = { pipelineState: 3, startMode: 'full' };
    const ws = { send() {} };
    w.wf.robotHomeClick(ws, state, R);
    await waitFor(() => w.log.commands.some(c => /DOCK_STATION/.test(c)));
    assert.equal(await w.wf.pauseProcedures(ws, state, R), false);
    await waitFor(() => w.log.commands.filter(c => /DOCK_STATION/.test(c)).length === 2);
    assert.equal(w.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 2, 'K7: Torna in base again');
    reached = true;
}

// K24: the drives are kept in the page state; a normal stop or start clears them; a reload resumes a Home drive.
async function testDrivesSurviveReload() {
    let reached = false;
    const api = { targetReachedCheck: async () => reached, getTopicValue: async () => '' };
    const w = await loadWorkflow({ present: new Set([TTS, STT]), api });
    const sent = [];
    const ws = { send: m => sent.push(JSON.parse(m).data) };
    const state = { pipelineState: 3, startMode: 'full' };
    w.wf.robotHomeClick(ws, state, R);
    await waitFor(() => state.homeDrive);
    assert.equal(JSON.stringify(state.homeDrive), '{"battery":false}', 'stored');
    assert.ok(sent.some(d => d && d.homeDrive), 'sent to the server');
    w.wf.updatePipelineState(ws, state, 0);   // INIT (power-off and restart)
    assert.equal(state.homeDrive, null, 'a normal stop clears it');
    const r = await loadWorkflow({ present: new Set(), api, globals: { location: KIOSK } });
    await r.wf.resumeDrivesAfterReload(ws, { pipelineState: 0, homeDrive: { battery: false } }, R);
    assert.ok(!r.log.events.some(e => e.event === 'home.resume_after_reload'), 'not after a restart (INIT)');
    await r.wf.resumeDrivesAfterReload(ws, { pipelineState: 3, startMode: 'full', homeDrive: { battery: false } }, R);
    assert.ok(r.log.events.some(e => e.event === 'home.resume_after_reload'), 'WORK_MODE: the Home wait resumes');
    reached = true;
}

const KIOSK = { hostname: 'localhost', port: '' };

// R3-3: a failed Pausa during the tour restarts the tour; when that start fails it never falls back to a direct
// drive (its NAV_STOP cancelled a later Torna in base).
async function testFailedPauseNoNavFallback() {
    const present = new Set([TTS, STT, AUTO]);
    const w = await loadWorkflow({ present, stuck: new Set([STT]), autonomy: true, tourOut: { value: tour({ state: 'IDLE' }) },
        api: { getTopicValue: async t => (/amcl_pose/.test(t) ? POSE(3.5, -4.5) : '') } });
    const state = { pipelineState: 3, startMode: 'tour' };
    assert.equal(await w.wf.pauseProcedures({ send() {} }, state, R), false);
    await waitFor(() => w.log.events.some(e => e.event === 'tour.autostart' && e.outcome === 'failed'));
    assert.ok(w.log.events.some(e => e.event === 'tour.autostart' && e.outcome === 'failed'), 'K7: the tour restart was tried');
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!w.log.commands.some(c => /target_location std_msgs\/String "data: Mostra/.test(c)), 'no direct drive to the station');
}

// R3-4: the Home resume after a reload runs only on the kiosk page and only with the ROS master up.
async function testResumeOnlyKioskWithMaster() {
    const stored = () => ({ pipelineState: 3, startMode: 'full', homeDrive: { battery: false } });
    const api = { targetReachedCheck: async () => true, getTopicValue: async () => '' };
    const resumed = w => w.log.events.some(e => e.event === 'home.resume_after_reload' && !e.outcome);
    const ws = { send() {} };
    const second = await loadWorkflow({ present: new Set(), api });   // no kiosk location: a second open page
    await second.wf.resumeDrivesAfterReload(ws, stored(), R);
    await new Promise(r => setTimeout(r, 20));
    assert.ok(!resumed(second) && !second.log.commands.some(c => /DOCK_STATION/.test(c)), 'second page: no second Home');
    const cold = await loadWorkflow({ present: new Set(), api, masterUp: null, globals: { location: KIOSK } });
    const st = stored();
    await cold.wf.resumeDrivesAfterReload(ws, st, R);
    await new Promise(r => setTimeout(r, 20));
    assert.ok(!resumed(cold) && !cold.log.calls.includes('docking'), 'master unknown (cold boot): no Home');
    assert.ok(!cold.log.order.includes('loading:true'), 'no spinner');
    assert.equal(st.homeDrive, null, 'the stored Home is dropped');
    const kiosk = await loadWorkflow({ present: new Set(), api, globals: { location: KIOSK } });
    await kiosk.wf.resumeDrivesAfterReload(ws, stored(), R);
    assert.ok(resumed(kiosk), 'kiosk, master up: the Home resumes');
    await waitFor(() => kiosk.log.calls.includes('docking'));
    const main = fs.readFileSync(path.join(__dirname, '../src/js/main.js'), 'utf8');
    assert.ok(main.includes('updatePipelineState(ws, state, STATE.INIT)'), 'main.js INIT also clears the stored drives');
}

// R3-6: the battery go_home reaches the tour right after the speech stop, before the gesture waits.
async function testHomingGoHomeBeforeWaits() {
    const { wf } = await loadWorkflow({ present: new Set() });
    const c = wf.homingCommand(R);
    const goHome = c.indexOf('data: go_home');
    assert.ok(c.indexOf('speech2text_multilang') < goHome, 'the speech node still stops first');
    assert.ok(goHome >= 0 && goHome < c.indexOf('gesture_status') && goHome < c.indexOf('gesture_active'), c);
}

// R3-7: no tour-HOME Home routine while Pausa runs; a PREEMPTED Home goal is sent again.
async function testNoTourHomeDuringPause() {
    const present = new Set([TTS, STT]);
    const hold = {};
    const w = await loadWorkflow({ present, autonomy: true, tourOut: { value: tour({ state: 'HOME', go_home: 'tour_go_home_battery' }) },
        api: { waitForNodesGone: async nodes => { await hold.w.log.interval(); const alive = nodes.filter(n => present.has(n)); return { gone: !alive.length, alive }; } } });
    hold.w = w;
    const ws = { send() {} };
    const state = { pipelineState: 3, startMode: 'full' };
    await w.wf.startPowerMonitor(ws, state, R);
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
    assert.ok(!w.log.events.some(e => e.event === 'tour.home'), 'no Home routine started during Pausa');
    let reached = false, t = 0;
    const w2 = await loadWorkflow({ present: new Set(), api: { targetReachedCheck: async () => reached,
        getTopicValue: async () => STATUS.replace('status: 4', 'status: 2') } });
    assert.equal(await w2.wf.waitHome(ws, R, 0, () => t, async ms => { t += ms; if (t >= 20000) reached = true; }), true);
    assert.equal(w2.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 1, 'PREEMPTED: DockStation again');
}

// R3-8: the move_base cancel is not delayed by the tour stop.
async function testNavStopCancelFirst() {
    const c = (await loadWorkflow({ present: new Set(), autonomy: true })).wf.navCommands.stop(R);
    assert.ok(c.indexOf('move_base/cancel') < c.indexOf('data: stop'), c);
    assert.ok(/\(timeout 5 rostopic pub -1 \/robot_adriano\/move_base\/cancel [^)]*&\)/.test(c), `cancel in the background: ${c}`);
    const off = (await loadWorkflow({ present: new Set() })).wf.navCommands.go(R, 'Mostra1');
    assert.ok(/move_base\/cancel actionlib_msgs\/GoalID "\{\}"; /.test(off) && !off.includes('&)'), `no tour: cancel in the foreground: ${off}`);
}

// R3-11: Riprendi continues to the station the tour was driving to (not the K5 one); that target is in memory only.
async function testResumeCutDrive() {
    const run = async reset => {
        const present = new Set([TTS, STT, AUTO]);
        const tourOut = { value: tour({ state: 'NAVIGATING', station: 'Mostra3' }) };
        const sent = [];
        const w = await loadWorkflow({ present, autonomy: true, tourOut, onLaunch: relaunching(present), waitReply: c =>
            tour(/data: start/.test(c) ? { state: 'NAVIGATING', station: 'Mostra3' } : { state: 'IDLE' }),
            api: { getTopicValue: async t => (/amcl_pose/.test(t) ? POSE(5.4, -14) : '') } });   // past the midpoint: K5 = Mostra1
        const ws = { send: m => sent.push(m) };
        const state = { pipelineState: 3, startMode: 'tour' };
        await w.wf.checkTourHome(ws, state, R, 0);   // the last tour/status read: driving to Mostra3
        assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
        assert.equal(state.interruptedDrive.station, 'Mostra1', 'the stored (K5) station');
        assert.ok(!sent.some(m => m.includes('Mostra3')), 'the cut target is never sent to the server');
        if (reset) { w.wf.updatePipelineState(ws, state, 0); state.pipelineState = 4; }
        tourOut.value = tour({ state: 'IDLE' });
        assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
        await waitFor(() => w.log.launches.some(c => /data: start/.test(c)));
        return w.log.launches.filter(c => /data: start/.test(c));
    };
    const starts = await run(false);
    assert.ok(starts.some(c => /data: start Mostra3/.test(c)), `Riprendi drives on to Mostra3: ${starts}`);
    assert.ok(!(await run(true)).some(c => /data: start Mostra3/.test(c)), 'a reset clears the cut target');
}

// K23: no voice node at the base: the voice node is started and the line is said once (measured 2026-12-10 14:43:
// base_line=no_tts, then the say_tired.py fallback said nothing before the power-off).
async function testBaseLineStartsVoice() {
    const present = new Set();
    let sends = 0;
    const w = await loadWorkflow({ present, onLaunch: c => { if (/launch_tts/.test(c)) present.add(TTS); },
        waitReply: c => (/Ho le batterie scariche/.test(c) ? (++sends, present.has(TTS) ? 'base_line=spoken' : 'base_line=no_tts') : '') });
    assert.equal(await w.wf.sayBaseLine(R), 'base_line=spoken');
    assert.equal(sends, 2, 'the line once more, after the voice node is up');
    assert.ok(w.log.launches.some(c => /launch_tts/.test(c)) && !w.log.launches.some(c => /say_tired/.test(c)));
}

// K23: the tour return was already docked (tour.home), then needChargeHome waited for the tour: no second Home.
async function testNoSecondHomeAfterTourHome() {
    const tourOut = { value: tour({ state: 'HOME', go_home: 'tour_go_home_battery' }) };
    let reached = false;   // set at the end: the Home loop would keep the process alive
    const w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut,
        api: { targetReachedCheck: async () => reached, getTopicValue: async () => '' } });
    const state = { pipelineState: 3, startMode: 'tour' };
    const ws = { send() {} };
    assert.equal(await w.wf.checkTourHome(ws, state, R, 0), true);
    tourOut.value = tour({ state: 'NAVIGATING', station: 'Mostra1' });   // a stale read at needChargeHome
    await w.wf.needChargeHome(ws, state, R);
    tourOut.value = tour({ state: 'HOME', go_home: 'tour_go_home_battery' });
    await w.wf.checkTourHome(ws, state, R, Date.now() + 200000);
    assert.ok(!w.log.events.some(e => e.event === 'battery.home_fallback'), 'no second Home');
    reached = true;
}

// K17: during the low-battery return a second Torna in base is ignored (no manual Home, auto-restart flag kept).
async function testHomeIgnoredDuringBatteryReturn() {
    const { loadModule } = require('./vm_loader.cjs');
    const calls = [];
    const load = batteryHome => loadModule('handlerButtonClick/handleSecondButtonClick.js', {
        '../api.js': { showSyncedPopup: async (_ws, p) => { calls.push(`popup:${p.title}`); return true; } },
        '../batterymonitor.js': { batteryMonitor: { setShouldAutoRestart(v) { calls.push(`autorestart:${v}`); } } },
        '../constants.js': { STATE: { INIT: 0, WORK_MODE: 3, DOCKED: 5, RECOVERY_FROM_EMERGENCY: 9 } },
        '../utils.js': { updateUI() {} },
        '../workflow.js': { robotHomeClick() { calls.push('home'); }, robotPowerOffClick() { calls.push('off'); } },
        '../startupLog.js': { logStartupEvent: (_id, e) => calls.push(e), newStartupAttemptId: () => 'a' },
        '../activity.js': { getRobotState: () => ({ batteryHome }) }
    }, { document: { getElementById: () => ({ disabled: false }) }, Swal: { fire() {} } });
    const ws = { send() {} };
    await (await load(true)).handleSecondButtonClick(ws, { pipelineState: 3, startMode: 'full' }, R);
    assert.ok(!calls.includes('home') && !calls.some(c => c.startsWith('autorestart')), `ignored: ${calls}`);
    assert.ok(calls.includes('home.ignored_battery'));
    calls.length = 0;
    await (await load(false)).handleSecondButtonClick(ws, { pipelineState: 3, startMode: 'full' }, R);
    assert.ok(calls.includes('home'), 'normal Torna in base still works');
}

// J1: after the startup drive to Mostra1 the tour starts at the next station.
async function testTourStartsAfterStartupStation() {
    const { wf } = await loadWorkflow({ present: new Set() });
    assert.equal(wf.routeAfter('Mostra1'), 'Mostra3');
    assert.equal(wf.routeAfter('Mostra3'), 'Mostra1');
    assert.equal(wf.routeAfter('DockStation'), null);
    const src = fs.readFileSync(path.join(__dirname, '../src/js/workflow.js'), 'utf8');
    assert.ok(src.includes('autoStartTour(ws, state, robotName, attemptId, null, routeAfter(LAUNCH_COMMANDS.TARGET_LOC))'));
}

// J2: a manual target during the tour: the tour continues after the target is reached; an operator stop cancels it.
async function testTourContinuesAfterManualTarget() {
    const present = new Set([AUTO]);
    const seq = ['status: 1', 'status: 1', 'status: 3'];
    let i = 0;
    const w = await loadWorkflow({ present, autonomy: true, tourOut: { value: tour({ state: 'IDLE', station: 'Mostra1' }) },
        waitReply: c => tour(/data: start/.test(c) ? { state: 'NAVIGATING', station: 'Mostra3' } : { state: 'IDLE' }),
        api: { getTopicValue: async () => `status_list:\n  -\n    ${seq[Math.min(i++, seq.length - 1)]}\n` } });
    const state = { pipelineState: 3, startMode: 'full' };
    const ws = { send() {} };
    let t = 0;
    assert.equal(await w.wf.continueTourAfterTarget(ws, state, R, 'Mostra1', 'a', () => t, async ms => { t += ms; }), true);
    assert.ok(w.log.launches.some(c => /data: start Mostra3/.test(c)), 'the tour continues at the next station');
    // an operator stop (Interrompi) during the drive: no restart
    i = 0;
    const w2 = await loadWorkflow({ present, autonomy: true, api: { getTopicValue: async () => 'status_list:\n  -\n    status: 1\n' } });
    let n = 0;
    const r = await w2.wf.continueTourAfterTarget(ws, state, R, 'Mostra1', 'a', () => n * 2000,
        async () => { if (++n === 2) await w2.wf.stopNavigation(ws, state, R, 'interrupt'); });
    assert.equal(r, false);
    assert.ok(!w2.log.launches.some(c => /data: start/.test(c)));
}

// P4: no speech restart outside WORK_MODE or during the battery return.
async function testRestartSpeechOnlyWorking() {
    const w = await loadWorkflow({ present: new Set([TTS, STT]) });
    assert.equal(await w.wf.restartSpeech({ send() {} }, R, { pipelineState: 4 }), false);
    assert.equal(w.log.launches.length, 0, 'nothing sent while paused');
}

// P10: no abort of a handshake; driving waits for gesture_status; homing waits for any arm gesture.
async function testHandshakeWaitNotAbort() {
    const { wf } = await loadWorkflow({ present: new Set() });
    for (const c of [wf.HANDSHAKE_CLEAR('/r'), wf.HOMING_QUIET('/r'), wf.navCommands.go(R, 'Mostra1')]) {
        assert.ok(c.includes('gesture_status') && !c.includes('handshake_cancel') && !c.includes("'"), c);
    }
    assert.ok(wf.HANDSHAKE_CLEAR('/r').includes('tr -d'), 'the wrapped YAML is joined before the grep');
    assert.ok(wf.HOMING_QUIET('/r').indexOf('gesture_active') < wf.HOMING_QUIET('/r').indexOf('set_idle_gesture'), 'arms at rest first');
}

// P1 / P4 / P8: the live launch values (constants.js is read as text: it needs the server config to load).
function testLiveFlags() {
    const src = fs.readFileSync(path.join(__dirname, '../src/js/constants.js'), 'utf8');
    assert.ok(src.includes('tour_engage_while_moving:=false') && !src.includes('tour_engage_while_moving:=true'), 'P1');
    const kill = src.match(/LAUNCH_COMMANDS\.KILL_SPEECH = '([^']*)'/)[1];
    assert.ok(kill.startsWith('pkill -INT -f') && !kill.includes('./home/'), 'P4: the STT launch ends first');
    const wfSrc = fs.readFileSync(path.join(__dirname, '../src/js/workflow.js'), 'utf8');
    assert.ok(wfSrc.includes('enable_head_sorry:=false') && !wfSrc.includes('enable_head_sorry:=${head}'), 'P8');
}

process.exitCode = 1;
let failed = 0;
const t = async fn => {   // each test reports on its own, so a run on old code shows every failing test
    try { await fn(); console.log(`PASS ${fn.name}`); } catch (e) { failed++; console.log(`FAIL ${fn.name}: ${e.message}`); }
};
(async () => {
    await t(testFailedPauseNoNavFallback);
    await t(testResumeOnlyKioskWithMaster);
    await t(testHomingGoHomeBeforeWaits);
    await t(testNoTourHomeDuringPause);
    await t(testNavStopCancelFirst);
    await t(testResumeCutDrive);
    await testLastGoalStatus();
    await testHomeNeverGivesUp();
    await testPauseResumeTour();
    await testPauseResumeHome();
    await testRestartSpeechOnlyWorking();
    await testNextStation();
    await testBaseLineStartsVoice();
    await testNoSecondHomeAfterTourHome();
    await testHomeIgnoredDuringBatteryReturn();
    await testTourStartsAfterStartupStation();
    await testTourContinuesAfterManualTarget();
    await testBatteryWinsOverPause();
    await testFailedPauseRestartsHome();
    await testDrivesSurviveReload();
    await testHandshakeWaitNotAbort();
    testLiveFlags();
    if (failed) throw new Error(`${failed} R3 test(s) failed`);
    console.log('fixes 2026-12-10 tests passed');
    process.exitCode = 0;
})().catch(e => { console.error(e); process.exitCode = 1; })
    // Backstop: a routine a test left running (a Home wait polls with the collapsed setTimeout) must not keep node alive.
    .finally(() => process.exit(process.exitCode));
