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
    // SUCCEEDED: no resend
    reached = false; status = 3; t = 0;
    const w2 = await loadWorkflow({ present: new Set(), api: {
        targetReachedCheck: async () => reached, getTopicValue: async () => STATUS.replace('status: 4', 'status: 3') } });
    assert.equal(await w2.wf.waitHome({ send() {} }, R, 0, () => t, sleep), true);
    assert.equal(w2.log.commands.filter(c => /DOCK_STATION/.test(c)).length, 0, 'alignment after SUCCEEDED: no resend');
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
    const w = await loadWorkflow({ present, autonomy: true, tourOut, onLaunch: relaunching(present), waitReply: c =>
        tour(/data: start/.test(c) ? { state: 'NAVIGATING', station: 'Mostra2' } : { state: 'IDLE', station: 'Mostra1' }) });
    const state = { pipelineState: 3, startMode: 'full' };
    const ws = { send() {} };
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
    assert.ok(w.log.commands.some(c => /move_base\/cancel/.test(c)), 'Pausa cancels the move_base goal');
    assert.ok(w.log.launches.some(c => /pkill -INT -f .*speech2text_multilang|kill_speech/.test(c)));
    tourOut.value = tour({ state: 'IDLE', station: 'Mostra1' });   // the relaunched tour
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
    await waitFor(() => w.log.launches.some(c => /data: start Mostra2/.test(c)));
    assert.ok(w.log.launches.some(c => /data: start Mostra2/.test(c)), 'Riprendi continues the tour at Mostra2');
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
(async () => {
    await testLastGoalStatus();
    await testHomeNeverGivesUp();
    await testPauseResumeTour();
    await testPauseResumeHome();
    await testRestartSpeechOnlyWorking();
    await testHandshakeWaitNotAbort();
    testLiveFlags();
    console.log('fixes 2026-12-10 tests passed');
    process.exitCode = 0;
})().catch(e => { console.error(e); process.exitCode = 1; });
