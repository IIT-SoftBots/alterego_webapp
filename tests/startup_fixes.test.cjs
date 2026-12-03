const assert = require('node:assert/strict');
const { loadModule } = require('./vm_loader.cjs');

const R = 'robot_adriano';
const TTS = `/${R}/text2speech`, STT = `/${R}/speech2text`;

// Fake ROS graph: `present` holds running nodes; relaunching a launch may add its node.
// Any other command name (also nested, e.g. STOP_PILOT.R_CTRL) reads as its own path.
function anyCommand(name, known = {}) {
    return new Proxy(known, { get: (t, k) => k === Symbol.toPrimitive ? () => name
        : (k in t ? t[k] : anyCommand(`${name}.${String(k)}`)) });
}

const EVENT_RE = /^([a-z]+\.)?[a-z_]{2,40}$/;  // server whitelist in src/webapp.js

async function loadWorkflow({ present, masterUp = true, onLaunch = () => {}, battery = {}, settings = {}, autonomy = false, tourOut = { value: '' }, stuck = new Set(),
    waitReply = () => 'data: "{\\"state\\": \\"NAVIGATING\\"}"', api = {}, globals = {} }) {
    const log = { launches: [], events: [], popups: [], order: [], commands: [], calls: [] };
    log.cfg = null;   // set below: a test may change a setting while a procedure runs
    // headIdle false: the tests written before the head controller keep face_tracking.launch (testHeadStack covers ON).
    const cfg = { autoShutdownOnDock: true, headMotion: true, headIdle: false, gestures: true, ...settings };
    log.cfg = cfg;
    let ids = 0;
    const waitForNodes = async (nodes) => {
        const missing = nodes.filter(n => !present.has(n));
        return { ready: missing.length === 0, missing };
    };
    // rosnode kill removes the named nodes (except the stuck ones), like the real graph.
    const kills = cmd => { for (const m of cmd.matchAll(/rosnode kill ([^;&]+)/g)) {
        for (const n of m[1].trim().split(/\s+/)) if (!stuck.has(n)) present.delete(n); } };
    const waitForNodesGone = async (nodes, pattern) => {
        log.order.push('gone_check'); log.goneChecks = (log.goneChecks || []).concat([pattern]);
        const alive = nodes.filter(n => present.has(n));
        return { gone: alive.length === 0, alive };
    };
    const never = new Promise(() => {});
    const wf = await loadModule('workflow.js', {
        './api.js': {
            sendCommand: async (cmd) => { log.commands.push(cmd); log.order.push(cmd); kills(cmd); return true; },
            sendLocalCommand: (cmd, _s, wait) => { log.launches.push(cmd); log.order.push(cmd); kills(cmd); onLaunch(cmd);
                if (!wait) return never;
                // Like the shell: the old retry loop exits 1 unless the tour runs; waitReply plays tour/status.
                const output = waitReply(cmd);
                return Promise.resolve({ success: /NAVIGATING|DWELL|RETRY/.test(output), output }); },
            getRobotName: async () => R, initializeIMU: async () => { log.calls.push('imu'); return true; },
            handleDockingMovement: async () => { log.calls.push('docking'); return true; },
            initializeSystem: async () => { log.calls.push('system'); return true; },
            waitForPowerAlertTrigger: async () => true,
            showSyncedPopup: async (_ws, p) => { log.popups.push(p.title); return true; },
            targetReachedCheck: async () => true, checkNodeStatus: async () => true,
            pingRemoteComputer: async () => true, waitForNodes, waitForNodesGone,
            isRosMasterUp: async () => { log.calls.push('master_check'); return masterUp; },
            ...api
        },
        './batterymonitor.js': { batteryMonitor: {
            updateFSMState() {}, timerIsSet: () => false, getState: () => 0,
            checkNeedChargeTrigger: () => false, getNeedCharge: () => false, getPowerAlert: () => true,
            setShouldAutoRestart(v) { log.autoRestart = v; },
            getBatteryLevel: () => 50, getReadingAgeMs: () => null, getIsCharging: () => false, getIsDocked: () => false,
            getStale: () => false,
            getLastUpdateMs: () => Date.now() + 1,   // default: a new reading at every look (tests override it)
            ...battery
        } },
        './constants.js': {
            ROS_COMMANDS: { SETUP: 'base', SETUP_LOCAL: 'local', CLEAR_LOG: 'clear', CLEANUP: 'cleanup' },
            LAUNCH_COMMANDS: anyCommand('', { KILL_SPEECH: `kill_speech; rosnode kill ${STT} ${TTS}`, TTS: 'launch_tts', STT2: 'launch_stt', FACE_TRACKING: 'launch_face',
                BREATH: 'launch_breath', SAY_TIRED: 'launch_say_tired', NAVIGATION: 'launch_nav', ROSCORE: 'launch_roscore',
                TOUR_NAVIGATION: 'launch_tour_nav', TOUR_STATE_MACHINE: 'launch_tour_sm',
                TOUR_NODES: ['/obstacle_manager', '/navigation_server', '/top_level_state_machine_node'] }),
            HEAD_STACK: { SCRIPT: 'HS', NODES: ['/head_command_arbiter', '/head_attention'] },
            STATE: { RESTART_AUTO: -1, INIT: 0, ACTIVATE_ROBOT: 1, STAND_UP: 2, WORK_MODE: 3, PAUSED: 4, DOCKED: 5, RECOVERY_FROM_EMERGENCY: 6 },
            AUTONOMY: { ENABLED: autonomy, WAVE: false, ENV: 'autoenv', LOG: 'log', ARGS: 'args', NODE: '/adriano_autonomy',
                DETECTOR: '/social_gesture_detector', TOUR_TOPIC: '/tour/command', TOUR_STATUS: '/tour/status',
                FRAME_HOST: 'h', FRAME_PORT: 1 },
            NAVIGATION_TARGETS: ['Mostra1', 'DockStation'],
            NAVIGATION_POSES: { Mostra1: { x: 3.1, y: -3.4, qz: -0.4, qw: 0.9 }, DockStation: { x: 0.5, y: 0.2, qz: 0.99, qw: 0.02 } }
        },
        './utils.js': { showLoading(v) { log.order.push(`loading:${v}`); }, updateUI() {} },
        './settings.js': { loadSettings: async () => cfg, getSetting: k => cfg[k] },
        './startupLog.js': {
            logStartupEvent: (id, event, f) => {
                assert.match(event, EVENT_RE, `event name ${event} must pass the server whitelist`);
                log.events.push({ id, event, ...f }); log.order.push(event);
            },
            newStartupAttemptId: () => `attempt-${++ids}`
        }
    }, {
        // Collapse the owner's fixed sleeps so tests run fast.
        setTimeout: (fn) => setTimeout(fn, 0), setInterval: () => 0, clearInterval() {},
        fetch: async () => ({ ok: true, json: async () => ({ output: tourOut.value }) }), updateUI() {},
        ...globals
    });
    return { wf, log, cfg };
}

// Launches bring their node back (the default fake keeps the graph as given).
const relaunching = present => c => {
    if (/launch_tts/.test(c)) present.add(TTS);
    if (/launch_stt/.test(c)) present.add(STT);
    if (/autonomy\.launch/.test(c)) present.add('/adriano_autonomy');
};

// Pausa (owner 2026-12-01: the STT beeped after the screen showed the pause). Speech is stopped first, and PAUSED,
// pause.complete and the end of the spinner come only after the nodes are gone. A node that stays: pause.failed.
async function testPauseLifecycle() {
    const AUTO = '/adriano_autonomy', DET = `/${R}/social_gesture_detector`;
    let present = new Set([TTS, STT, AUTO, DET, '/rosout']);
    let w = await loadWorkflow({ present, autonomy: true });
    let state = { pipelineState: 3, startMode: 'full' };
    const states = [];
    const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    assert.equal(await w.wf.pauseProcedures(ws, state, R), true);
    assert.match(w.log.launches[0], /^local && export ROBOT_NAME=robot_adriano && kill_speech; rosnode kill .*speech2text/,
        'the speech kill is the first command of the pause');
    const o = w.log.order;
    const i = re => o.findIndex(x => re.test(x));
    assert.ok(i(/kill_speech/) < i(/data: stop/), 'speech before the tour stop');
    // ANIMA-LIVE-72: a drive the tour does not own (startup drive, Navigazione target) is cancelled too.
    assert.ok(w.log.commands.some(c => /move_base\/cancel/.test(c)), 'Pausa cancels the move_base goal');
    assert.equal(o[0], 'pause.begin');
    assert.ok(i(/^gone_check$/) > i(/data: stop/), 'the check runs after the kills');
    assert.ok(i(/^pause\.complete$/) > i(/^gone_check$/), 'pause.complete after the check');
    assert.ok(i(/^loading:false$/) > i(/^pause\.complete$/), 'the spinner stays until the pause is complete');
    assert.deepEqual(states, [4]);
    assert.equal(state.pipelineState, 4);
    for (const n of [TTS, STT, AUTO, DET]) assert.ok(!present.has(n), `${n} gone`);
    for (const p of w.log.goneChecks) for (const word of p.split('|')) assert.match(word, /^(\S*)\[[a-z]\]/, `bracketed pattern: ${word}`);

    // speech2text ignores the kill: one more kill, then pause.failed, still WORK_MODE, popup, spinner off.
    present = new Set([TTS, STT, AUTO, '/rosout']);
    w = await loadWorkflow({ present, autonomy: true, stuck: new Set([STT]) });
    state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.pauseProcedures({ send() {} }, state, R), false);
    assert.equal(state.pipelineState, 3, 'not paused');
    assert.equal(w.log.launches.filter(c => /kill_speech/.test(c)).length, 2, 'one second kill');
    assert.ok(w.log.events.some(e => e.event === 'pause.check' && e.outcome === 'retry'));
    const failed = w.log.events.find(e => e.event === 'pause.failed');
    assert.ok(failed && failed.detail.includes(STT), 'pause.failed names the node');
    assert.ok(!w.log.events.some(e => e.event === 'pause.complete'));
    assert.deepEqual(w.log.popups, ['Pausa non completata']);
    assert.equal(w.log.order[w.log.order.length - 1], 'loading:false');

    // Autonomy off: only the speech nodes are awaited.
    present = new Set([TTS, STT, '/rosout']);
    w = await loadWorkflow({ present });
    assert.equal(await w.wf.pauseProcedures({ send() {} }, { pipelineState: 3, startMode: 'full' }, R), true);
}

// Riprendi: the spinner stays until the autonomy node runs; a missing node is logged and shown, not fatal.
async function testResumeWaitsForAutonomy() {
    const present = new Set(['/rosout']);
    let w = await loadWorkflow({ present, autonomy: true, onLaunch: relaunching(present) });
    let state = { pipelineState: 4, startMode: 'full' };
    assert.equal(await w.wf.restartFromPauseProcedures({ send() {} }, state, R), true);
    const o = w.log.order;
    assert.ok(o.indexOf('resume.check') > o.findIndex(c => /autonomy\.launch/.test(c)));
    assert.ok(o.indexOf('resume.check') < o.indexOf('resume.complete'));
    assert.ok(w.log.events.some(e => e.event === 'resume.check' && e.outcome === 'passed'));
    const p2 = new Set(['/rosout']);
    w = await loadWorkflow({ present: p2, autonomy: true, onLaunch: c => { if (!/autonomy\.launch/.test(c)) relaunching(p2)(c); } });
    state = { pipelineState: 4, startMode: 'full' };
    assert.equal(await w.wf.restartFromPauseProcedures({ send() {} }, state, R), true);
    assert.ok(w.log.events.some(e => e.event === 'resume.check' && e.outcome === 'failed' && e.detail === '/adriano_autonomy'));
    assert.deepEqual(w.log.popups, ['Autonomia non partita']);
}

async function testBothPresent() {
    const { wf, log } = await loadWorkflow({ present: new Set([TTS, STT]) });
    assert.equal(await wf.ensureSpeechReady(R, 'a'), true);
    assert.equal(log.launches.length, 0, 'no relaunch when both nodes run');
}

async function testRelaunchOnlyMissing() {
    const present = new Set([TTS]);
    // The launch promise never resolves: ensureSpeechReady must not await it.
    const { wf, log } = await loadWorkflow({ present, onLaunch: c => { if (c.includes('launch_stt')) present.add(STT); } });
    assert.equal(await wf.ensureSpeechReady(R, 'a'), true);
    assert.equal(log.launches.length, 1);
    assert.match(log.launches[0], /launch_stt$/);
}

async function testStillMissingBlocksWorkMode() {
    const { wf, log } = await loadWorkflow({ present: new Set([TTS, '/rosout', `/${R}/move_base`, `/${R}/navigation`]) });
    assert.equal(await wf.ensureSpeechReady(R, 'a'), false);
    const states = [];
    const state = { pipelineState: 0, isPowered: true };
    const ws = { send: (m) => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    assert.equal(await wf.robotPowerOnClick(ws, state, R, 'a'), false);
    assert.ok(!states.includes(3), 'WORK_MODE must not be set when speech is missing');
    assert.notEqual(state.pipelineState, 3);
    assert.ok(log.events.some(e => e.event === 'startup.check' && e.stage === 'speech' && e.outcome === 'failed'));
}

async function testResumeStaysPaused() {
    const { wf, log } = await loadWorkflow({ present: new Set([TTS]) });
    const state = { pipelineState: 4 };
    assert.equal(await wf.restartFromPauseProcedures({ send() {} }, state, R), false);
    assert.equal(state.pipelineState, 4);
    assert.deepEqual(log.popups, ['Speech not ready']);
}

async function testOptionalNodesDoNotAbort() {
    const { wf, log } = await loadWorkflow({ present: new Set([TTS, STT, `/${R}/move_base`, `/${R}/navigation`]) });
    assert.equal(await wf.standUpProcedures({ send() {} }, R, 'a'), true);
    for (const stage of ['face_tracking', 'breath']) {
        assert.ok(log.events.some(e => e.event === 'startup.check' && e.stage === stage && e.outcome === 'failed'), stage);
    }
}

async function testLaunchOutputGoesToFile() {
    const fs = require('node:fs'), os = require('node:os'), path = require('node:path');
    const { execSync } = require('node:child_process');
    const c = await loadModule('constants.js', {}, { fetch: async () => ({ ok: false }) });
    c.updateLaunchCommands();
    const home = fs.mkdtempSync(path.join(os.tmpdir(), 'launchlog-'));
    fs.mkdirSync(path.join(home, 'bin'));
    fs.writeFileSync(path.join(home, 'bin', 'roslaunch'), '#!/bin/sh\necho out-$2; echo err-$2 >&2\n', { mode: 0o755 });
    fs.mkdirSync(path.join(home, '.ros', 'log', 'webapp_launch'), { recursive: true });
    const old = path.join(home, '.ros', 'log', 'webapp_launch', 'tts_old.log');
    fs.writeFileSync(old, 'x');
    fs.utimesSync(old, new Date(Date.now() - 20 * 86400e3), new Date(Date.now() - 20 * 86400e3));
    for (const [key, name] of [['TTS', 'tts'], ['STT2', 'stt'], ['FACE_TRACKING', 'face_tracking']]) {
        const cmd = c.LAUNCH_COMMANDS[key];
        assert.ok(!cmd.includes("'"), `${key} must not contain single quotes (bash -c '...')`);
        assert.match(cmd, new RegExp(` >> ~/.ros/log/webapp_launch/${name}_\\$\\(date \\+%F_%H%M%S\\)\\.log 2>&1$`));
        // Same wrapper as executeLocal in src/webapp.js.
        const stdout = execSync(`bash -c '${cmd}'`, { env: { ...process.env, HOME: home, PATH: `${home}/bin:${process.env.PATH}` } });
        assert.equal(stdout.toString(), '', `${key} stdout must not reach exec()`);
    }
    const logs = fs.readdirSync(path.join(home, '.ros', 'log', 'webapp_launch'));
    assert.ok(!logs.includes('tts_old.log'), 'logs older than 14 days are pruned');
    for (const name of ['tts', 'stt', 'face_tracking']) {
        const f = logs.find(l => new RegExp(`^${name}_\\d{4}-\\d\\d-\\d\\d_\\d{6}\\.log$`).test(l));
        assert.ok(f, `log file for ${name}`);
        assert.match(fs.readFileSync(path.join(home, '.ros', 'log', 'webapp_launch', f), 'utf8'), /out-.*\nerr-/s);
    }
    fs.rmSync(home, { recursive: true, force: true });
}

async function testStartWaitsForBase() {
    // updateUI: Start disabled in INIT until the base answers over SSH.
    const els = {};
    const el = () => ({ disabled: null, style: {}, textContent: '', innerHTML: '', classList: { add() {}, remove() {}, toggle() {} },
        querySelector: () => ({ textContent: '' }) });   // John's maintenance button needs toggle and querySelector
    const document = { getElementById: id => (els[id] = els[id] || el()), querySelector: q => (els[q] = els[q] || el()), querySelectorAll: () => [] };
    const utils = await loadModule('utils.js', {
        './activity.js': { setRobotState() {} },   // John's activity screen
        './api.js': { sendLocalCommand() {} },
        './batterymonitor.js': { batteryMonitor: { getPowerAlert: () => false } },
        './constants.js': {
            STATE: { INIT: 0, WORK_MODE: 3 },
            UI_STATES: { POWER_ON: {}, POWER_OFF: {}, SYSTEM_RUNNING: {}, SYSTEM_READY: {} }
        }
    }, { document, localStorage: {} });
    utils.updateUI({ pipelineState: 0, baseReady: false });
    assert.equal(els.mainBtn.disabled, true);
    assert.equal(els['#systemStatus + span'].textContent, 'In attesa del computer base');
    utils.updateUI({ pipelineState: 0, baseReady: true });
    assert.equal(els.mainBtn.disabled, false);

    // isBaseReady reads /api/base-ready and treats any failure as not ready.
    let reply;
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '',
            ROS_SRC_FOLDER: '', ROS_COMMANDS: { SETUP: '' }, LAUNCH_COMMANDS: {} },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, { fetch: async (url) => { assert.equal(url, '/api/base-ready'); return reply(); } });
    reply = () => ({ ok: true, json: async () => ({ ready: true }) });
    assert.equal(await api.isBaseReady(), true);
    reply = () => ({ ok: true, json: async () => ({ ready: false }) });
    assert.equal(await api.isBaseReady(), false);
    reply = () => { throw new Error('offline'); };
    assert.equal(await api.isBaseReady(), false);

    // A Start press with the base not ready does not start the robot.
    let starts = 0;
    const state = { pipelineState: 0, isPowered: false, baseReady: true };
    const handler = await loadModule('handlerButtonClick/handleMainButtonClick.js', {
        '../api.js': { isBaseReady: async () => false, showSyncedPopup: async () => true },
        '../constants.js': { STATE: { INIT: 0, DOCKED: 1, RECOVERY_FROM_EMERGENCY: 2, WORK_MODE: 3, PAUSED: 4 } },
        '../utils.js': { updateUI() {} },
        '../workflow.js': { robotPowerOnClick: async () => { starts++; return true; },
            pauseProcedures() {}, restartFromPauseProcedures() {}, endChargeProcedures() {}, startTour() {}, lowBatteryRefusal: async () => false, setPoweredOff(_ws, st) { st.isPowered = false; } },
        '../startupLog.js': { logStartupEvent() {}, newStartupAttemptId: () => 't' }
    }, { document: { getElementById: () => ({ disabled: false }) } });
    await handler.handleMainButtonClick({ send() {} }, state, R);
    assert.equal(starts, 0);
    assert.equal(state.baseReady, false);
}

async function testBatteryAge() {
    const { BatteryMonitor } = await loadModule('batterymonitor.js', {});
    const m = new BatteryMonitor();
    assert.equal(m.getReadingAgeMs(), null);
    m.updateState(false, false, true, true, 17);
    assert.equal(typeof m.lastUpdateMs, 'number');
    assert.ok(m.getReadingAgeMs() >= 0 && m.getReadingAgeMs() < 1000);
}

// P0-8 (owner 2026-12-03): charging is disabled (batteries swapped by hand). Low battery at the dock: (since ~17:00
// the robot no longer says SAY_TIRED there) no automatic power-off, even with the Settings switch on. (Before P0-8 this test asserted
// the power-off: it would now defend a component the owner disabled.)
// Owner 2026-12-03 ~15:00 (decision C): the automatic power-off at the dock is back, with the Settings switch.
async function testLowBatteryShutdownLogged() {
    let { wf, log } = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: true },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 12, getReadingAgeMs: () => 800, getIsDocked: () => true } });
    assert.equal(await wf.dockingProcedures({ send() {} }, { pipelineState: 3 }, 0.0, R), true);
    await new Promise(r => setTimeout(r, 50));  // robotPowerOffClick is not awaited
    const auto = log.events.find(e => e.event === 'shutdown.auto');
    assert.ok(auto, 'shutdown.auto logged');
    assert.match(auto.detail, /^reason=low_battery_docked level=12 age_ms=800 /);
    assert.ok(auto.detail.length <= 160);
    assert.ok(!has(log.launches, /launch_say_tired/), 'no SAY_TIRED at the dock (owner 2026-12-03 ~17:00)');
    const begin = log.events.find(e => e.event === 'shutdown.begin');
    assert.equal(begin && begin.id, auto.id, 'switch on: both PCs power off (same attemptId)');
    // Switch off: no power-off, logged.
    ({ wf, log } = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: false },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 12, getReadingAgeMs: () => 800, getIsDocked: () => true } }));
    assert.equal(await wf.dockingProcedures({ send() {} }, { pipelineState: 3 }, 0.0, R), true);
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!log.events.some(e => e.event === 'shutdown.begin'), 'switch off: no power-off');
    assert.match(log.events.find(e => e.event === 'shutdown.auto_skipped').detail, /^setting=off level=12 /);
}

async function testRetryAfterFailedStart() {
    const present = new Set([TTS, '/rosout', `/${R}/move_base`, `/${R}/navigation`]);  // STT missing
    const { wf, log } = await loadWorkflow({ present });
    const state = { pipelineState: 0, isPowered: true };
    const ws = { send() {} };
    assert.equal(await wf.robotPowerOnClick(ws, state, R, 'a'), false);
    assert.equal(state.startFailed, 'stand_up');
    assert.equal(state.pipelineState, 2);
    const before = log.events.filter(e => e.event === 'startup.state' && e.stage === 'activate_robot').length;
    present.add(STT);
    assert.equal(await wf.robotPowerOnClick(ws, state, R, 'b'), true);
    assert.equal(state.pipelineState, 3);
    assert.equal(state.startFailed, false);
    const after = log.events.filter(e => e.event === 'startup.state' && e.stage === 'activate_robot').length;
    assert.equal(after, before, 'retry after a failed stand-up skips activation (no second backward move)');

    // A stale flag in INIT (e.g. after a reboot) means a full start.
    const s2 = { pipelineState: 0, startFailed: 'stand_up' };
    await wf.robotPowerOnClick(ws, s2, R, 'c');
    assert.equal(log.events.filter(e => e.event === 'startup.state' && e.stage === 'activate_robot').length, after + 1);

    // Touch screen: Retry and Power Off enabled after a failed start, disabled while starting.
    const els = {};
    const el = () => ({ disabled: null, style: {}, textContent: '', innerHTML: '', classList: { add() {}, remove() {}, toggle() {} },
        querySelector: () => ({ textContent: '' }) });   // John's maintenance button needs toggle and querySelector
    const document = { getElementById: id => (els[id] = els[id] || el()), querySelector: q => (els[q] = els[q] || el()), querySelectorAll: () => [] };
    const utils = await loadModule('utils.js', {
        './activity.js': { setRobotState() {} },   // John's activity screen
        './api.js': { sendLocalCommand() {} },
        './batterymonitor.js': { batteryMonitor: { getPowerAlert: () => false } },
        './constants.js': { STATE: { INIT: 0, ACTIVATE_ROBOT: 1, STAND_UP: 2, WORK_MODE: 3 },
            UI_STATES: { POWER_ON: {}, POWER_OFF: {}, SYSTEM_RUNNING: {}, SYSTEM_READY: {} } }
    }, { document, localStorage: {} });
    utils.updateUI({ pipelineState: 2, startFailed: false });
    assert.equal(els.mainBtn.disabled, true);
    assert.equal(els.secondBtn.disabled, true);
    utils.updateUI({ pipelineState: 2, startFailed: 'stand_up' });
    assert.equal(els.mainBtn.disabled, false);
    assert.equal(els.secondBtn.disabled, false);
    assert.match(els.mainBtn.innerHTML, /Riprova/);
}

const NAV = [`/${R}/move_base`, `/${R}/navigation`];
const has = (list, re) => list.some(c => re.test(c));

// Settings "Movimenti spontanei della testa" (headIdle): Start / Riprendi run the head controller instead of
// face_tracking.launch; the autonomy node gets the head flags; Pausa / Home stop it; OFF, static or headMotion off:
// face_tracking.launch as before.
async function testHeadStack() {
    const up = () => new Set([TTS, STT, '/rosout', ...NAV]);
    const ON = { headIdle: true };
    const vision = (w, re) => has(w.log.launches, re), base = (w, re) => has(w.log.commands, re);
    // Full start, autonomy on: the controller, the autonomy node does the idle looks (no standalone node).
    let w = await loadWorkflow({ present: up(), autonomy: true, settings: ON });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a'), true);
    assert.ok(base(w, /&& bash HS base-start$/), 'base: arbiter + lease stub');
    assert.ok(vision(w, /&& bash HS vision-start$/), 'vision: attention + gesture server, no standalone behaviour');
    assert.ok(!vision(w, /launch_face$/), 'no face_tracker (second head writer)');
    assert.ok(vision(w, /FACE_RECOGNITION_LOG/), 'face_recognition alone');
    assert.ok(vision(w, /autonomy\.launch .*enable_head_sorry:=true enable_head_idle_looks:=true/), 'autonomy head flags on');
    // Balance start: no autonomy node, the standalone idle-look node runs.
    w = await loadWorkflow({ present: up(), autonomy: true, settings: ON });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a', 'balance'), true);
    assert.ok(vision(w, /&& bash HS vision-start behaviour$/));
    // Static start: head still, face_tracking.launch with auto mode false, no controller.
    w = await loadWorkflow({ present: up(), autonomy: true, settings: ON });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a', 'static'), true);
    assert.ok(vision(w, /launch_face$/) && !vision(w, /HS vision-start/) && !base(w, /HS base-start/));
    // OFF, and headMotion off with headIdle on: today's path; autonomy head flags off.
    for (const settings of [{ headIdle: false }, { headIdle: true, headMotion: false }]) {
        w = await loadWorkflow({ present: up(), autonomy: true, settings });
        assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a'), true);
        assert.ok(vision(w, /launch_face$/) && !vision(w, /HS vision-start/) && !base(w, /HS base-start/), JSON.stringify(settings));
        assert.ok(vision(w, /enable_head_sorry:=false enable_head_idle_looks:=false/), 'autonomy head flags off');
    }
    // Pausa: the controller stops (head to the centre) before PAUSED; Riprendi starts it again with the flags.
    const present = up();
    present.add('/adriano_autonomy');
    w = await loadWorkflow({ present, autonomy: true, settings: ON, onLaunch: relaunching(present) });
    const state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.pauseProcedures({ send() {} }, state, R), true);
    const o = w.log.order;
    const stop = o.findIndex(c => /&& bash HS stop$/.test(c));
    assert.ok(stop >= 0 && stop < o.indexOf('pause.complete'), 'stop before PAUSED');
    assert.equal(await w.wf.restartFromPauseProcedures({ send() {} }, state, R), true);
    assert.ok(o.findIndex(c => /HS vision-start$/.test(c)) > stop && o.findIndex(c => /HS base-start$/.test(c)) > stop, 'resume restarts it');
    assert.ok(!vision(w, /launch_face$/));
    assert.ok(vision(w, /autonomy\.launch .*enable_head_idle_looks:=true/));
    // Home stops it too.
    w = await loadWorkflow({ present: up(), autonomy: true, settings: ON });
    await w.wf.goHomeProcedures({ send() {} }, R);
    assert.ok(vision(w, /&& bash HS stop$/), 'home stops the controller');
    // The settings switch arms / disarms the arbiter too.
    w.wf.applyHeadMotion(R, false);
    assert.ok(vision(w, /head_attention\/arbiter\/enable "data: false"/));
}

async function testStartModes() {
    // Start without motion: no IMU, body, docking move, breath or navigation; head off before face tracking.
    let w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout']) });
    let state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, state, R, 'a', 'static'), true);
    assert.equal(state.pipelineState, 3);
    assert.equal(state.startMode, 'static');
    assert.deepEqual(w.log.calls, [], 'static start must not call IMU, system or docking');
    assert.ok(!has(w.log.commands, /launch_breath|launch_nav|target_location/), 'static start: no breath or navigation');
    const headOff = w.log.order.findIndex(c => /auto_mode_status std_msgs\/Bool "data: false"/.test(c));
    assert.ok(headOff >= 0 && headOff < w.log.order.findIndex(c => /launch_face$/.test(c)), 'head off is published before face tracking starts');

    // Balance only: body activation yes, navigation no.
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout']) });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, state, R, 'a', 'balance'), true);
    assert.ok(w.log.calls.includes('imu') && w.log.calls.includes('system'));
    assert.ok(!has(w.log.commands, /launch_nav|target_location/), 'balance start: no navigation');

    // Gestures off: no breathing rosbag; head motion on: no head-off message.
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), settings: { gestures: false } });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a'), true);
    assert.ok(!has(w.log.commands, /launch_breath/));
    assert.ok(has(w.log.commands, /launch_nav/), 'full start still launches navigation');
    assert.ok(!has(w.log.launches, /auto_mode_status/));
}

async function testAutoShutdownSetting() {
    const { wf, log } = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: false },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 12, getReadingAgeMs: () => 800, getIsDocked: () => true } });
    assert.equal(await wf.dockingProcedures({ send() {} }, { pipelineState: 3 }, 0.0, R), true);
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!has(log.launches, /launch_say_tired/), 'no SAY_TIRED at the dock (owner 2026-12-03 ~17:00)');
    assert.ok(!log.events.some(e => e.event === 'shutdown.begin'), 'no power-off when auto power-off is off');
    assert.ok(log.events.some(e => e.event === 'shutdown.auto_skipped'));
}

async function testTour() {
    const tour = ['/obstacle_manager', '/navigation_server', '/top_level_state_machine_node'].map(n => `/${R}${n}`);
    const { wf, log } = await loadWorkflow({ present: new Set([...tour]) });
    const state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await wf.startTour({ send() {} }, state, R, 'a'), true);
    assert.equal(state.startMode, 'tour');
    assert.ok(!has(log.commands, /launch_roscore/), 'robot already started: tour nodes only');
    const nav = log.launches.findIndex(c => /launch_tour_nav$/.test(c));
    const sm = log.launches.findIndex(c => /launch_tour_sm$/.test(c));
    assert.ok(nav >= 0 && sm > nav, 'navigation server before the tour state machine');
    await wf.pauseProcedures({ send() {} }, state, R);
    assert.ok(has(log.launches, /rosnode kill .*top_level_state_machine_node/), 'pause stops the tour');
}

// AUTONOMY.ENABLED: Start Tour sends "start" to the autonomy tour, never the old tour; balance starts no autonomy;
// pause and home stop it. ENABLED false: no autonomy command at all.
async function testAutonomyTour() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const AUTO = '/adriano_autonomy';
    let w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV, AUTO]), autonomy: true });
    let state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.startTour({ send() {} }, state, R, 'a'), true);
    assert.equal(state.startMode, 'tour');
    assert.ok(!has(w.log.launches, /launch_tour_nav|launch_tour_sm/), 'old tour never starts');
    assert.ok(has(w.log.launches, /tour\/command std_msgs\/String "data: start"/), 'start sent to the autonomy tour');
    assert.ok(w.log.launches.every(c => !c.includes("'")), 'no single quote in local commands');
    await w.wf.pauseProcedures({ send() {} }, state, R);
    assert.ok(has(w.log.launches, /tour\/command std_msgs\/String "data: stop".*rosnode kill \/adriano_autonomy/), 'pause stops the tour and the node');
    // the pkill patterns of the pause must still find the launches now that they run with "roslaunch --wait" (2026-12-02)
    {
        const stop = w.log.launches.find(c => /rosnode kill \/adriano_autonomy/.test(c));
        const pats = [...stop.matchAll(/pkill -(?:INT|TERM) -f "([^"]+)"/g)].map(m => new RegExp(m[1]));
        const waiting = 'bash -c for i in $(seq 120); do x && break; sleep 1; done; if x; then roslaunch --wait adriano_autonomy autonomy.launch; fi';
        const running = '/usr/bin/python3 /opt/ros/noetic/bin/roslaunch --wait adriano_autonomy autonomy.launch';
        assert.equal(pats.length, 2, 'pause has the SIGINT and the SIGTERM pkill');
        assert.ok(pats[0].test(running), 'SIGINT pattern finds a running roslaunch --wait');
        assert.ok(pats[1].test(waiting), 'SIGTERM pattern finds a launch still waiting for its inputs');
    }

    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a', 'balance'), true);
    assert.ok(!has(w.log.launches, /autonomy\.launch/), 'balance start: no autonomy');
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'b'), true);
    assert.ok(has(w.log.launches, /roslaunch --wait adriano_autonomy autonomy\.launch args enable_social_events:=false/), 'full start: autonomy');

    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]) });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'c'), true);
    await w.wf.pauseProcedures({ send() {} }, { pipelineState: 3, startMode: 'full' }, R);
    assert.ok(!has(w.log.launches, /autonomy|tour\/command/), 'ENABLED false: no autonomy command');
}

// Navigazione menu: known targets only, WORK_MODE only; the tour stops first, the goal is cancelled before the target.
async function testNavigation() {
    const ws = { send() {} };
    let w = await loadWorkflow({ present: new Set(), autonomy: true });
    let state = { pipelineState: 3, startMode: 'tour' };
    assert.equal(await w.wf.navigateTo(ws, state, R, 'Mostra9'), false, 'unknown target refused');
    assert.equal(await w.wf.navigateTo(ws, { pipelineState: 4 }, R, 'Mostra1'), false, 'paused: refused');
    assert.equal(await w.wf.navigateTo(ws, { pipelineState: 3, startMode: 'balance' }, R, 'Mostra1'), false, 'balance: refused');
    assert.equal(await w.wf.navigateTo(ws, state, R, 'Mostra1'), true);
    assert.equal(state.startMode, 'full', 'old tour mode ends');
    assert.equal(state.navTarget, 'Mostra1');
    const go = w.log.commands.find(c => c.includes('target_location'));
    assert.ok(/tour\/command std_msgs\/String "data: stop".*move_base\/cancel.*sleep 2.*target_location std_msgs\/String "data: Mostra1"/.test(go), go);
    assert.ok(!go.includes("'"), 'no single quote');
    await w.wf.stopNavigation(ws, state, R, 'pause');
    assert.ok(w.log.commands[w.log.commands.length - 1].includes('move_base/cancel'));
    assert.equal(await w.wf.retryNavigation(ws, state, R), true);
    assert.equal(w.log.commands.filter(c => c.includes('target_location')).length, 2, 'retry resends the last target');
    w = await loadWorkflow({ present: new Set() });
    await w.wf.navigateTo(ws, { pipelineState: 3, startMode: 'full' }, R, 'DockStation');
    assert.ok(!has(w.log.commands, /tour\/command/), 'ENABLED false: no autonomy tour command');
}

// Tour return home (adriano_autonomy docs/TOUR_STATUS.md): a change to HOME with go_home "tour_go_home_*" docks
// without a second DockStation; a latched HOME, or our own DockStation (dock_requested, go_home null), does nothing.
const tourMsg = st => `data: "${JSON.stringify(st).replace(/"/g, '\\"')}"`;
const TOUR_HOME = { state: 'HOME', reason: 'tour_go_home_battery', go_home: 'tour_go_home_battery' };
// Owner 2026-12-03 ~17:00: the webapp's own low-battery speech (SAY_TIRED, SAY_MOVE_OVER, the tired line).
const lowBatterySpeech = w => w.log.order.filter(c => typeof c === 'string' &&
    (/SAY_MOVE_OVER|launch_say_tired/.test(c) || c.includes('Sono stanco, torno alla mia postazione di ricarica.')));
async function waitFor(pred) { for (let i = 0; i < 100 && !pred(); i++) await new Promise(r => setTimeout(r, 5)); }

async function testTourHome() {
    const ws = { send() {} };
    const tourOut = { value: tourMsg({ state: 'HOME', go_home: 'tour_go_home_other' }) };
    const w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut });
    const state = { pipelineState: 3, startMode: 'full' };
    let t = 0;
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), false, 'latched non-battery HOME at the first read: no dock');
    tourOut.value = tourMsg({ state: 'NAVIGATING', station: 'Mostra2', go_home: null });
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), false);
    tourOut.value = tourMsg({ state: 'HOME', reason: 'dock_requested', go_home: null });
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), false, 'our own DockStation: no dock');
    tourOut.value = tourMsg({ state: 'GO_HOME', reason: 'conversation', go_home: 'tour_go_home_battery' });
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), false, 'GO_HOME held: wait');
    tourOut.value = tourMsg(TOUR_HOME);
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), true, 'tour went home: dock');
    await waitFor(() => w.log.calls.includes('docking'));
    assert.ok(w.log.calls.includes('docking'), 'charger alignment runs');
    assert.ok(!has(w.log.commands, /target_location.*DOCK_STATION/), 'no second DockStation');
    assert.equal(w.log.autoRestart, true, 'battery return: auto restart');
    assert.ok(has(w.log.launches, /rosnode kill \/robot_adriano.*STOP_FACE_RECOGNITION/), "face nodes stopped");
    tourOut.value = tourMsg({ state: 'NAVIGATING', go_home: null });
    await w.wf.checkTourHome(ws, state, R, t += 5000);
    tourOut.value = tourMsg(TOUR_HOME);
    assert.equal(await w.wf.checkTourHome(ws, state, R, t += 5000), false, 'one dock per start');
}

// Live bug 2026-12-01 15:35 (measured): after Riprendi the tour went home for battery, the first status the webapp read
// was already HOME tour_go_home_battery, and the webapp stayed in WORK_MODE (no docking). A battery HOME always docks,
// with the homing order: autonomy and head stay until the drive ends, then they stop, then the docking.
async function testTourBatteryHomeFirstRead() {
    const ws = { send() {} };
    const w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut: { value: tourMsg(TOUR_HOME) } });
    assert.equal(await w.wf.checkTourHome(ws, { pipelineState: 3, startMode: 'full' }, R, 5000), true, 'battery HOME at the first read: dock');
    await waitFor(() => w.log.calls.includes('docking'));
    assert.ok(w.log.calls.includes('docking'), 'docking_backward runs');
    assert.deepEqual(lowBatterySpeech(w), [], 'tour battery return: no webapp speech');
    assert.ok(w.log.events.some(e => e.event === 'battery.homing_drive'), 'homing order');
    assert.ok(!has(w.log.commands, /target_location.*DOCK_STATION/), 'no second DockStation');
}

// Owner 2026-12-01 15:40: battery go-home with the autonomy node running: "go_home" to the tour (homing), STT off,
// DockStation at once (no tired line first: the node says it while driving), autonomy and head stopped only after
// the drive ended.
async function testNeedChargeHoming() {
    const ws = { send() {} };
    const w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: true, tourOut: { value: tourMsg({ state: 'IDLE', go_home: null }) } });
    assert.equal(await w.wf.needChargeHome(ws, { pipelineState: 3, startMode: 'full' }, R), 'webapp');
    await waitFor(() => w.log.calls.includes('docking'));
    const all = w.log.order.map(c => typeof c === 'string' ? c : '');
    const goHome = all.findIndex(c => /tour\/command std_msgs\/String "data: go_home"/.test(c));
    const dock = all.findIndex(c => /target_location.*DOCK_STATION/.test(c));
    const kill = all.findIndex(c => /rosnode kill \/adriano_autonomy|rosnode kill .*ADRIANO|tour\/command std_msgs\/String "data: stop"/.test(c));
    assert.ok(goHome >= 0 && dock > goHome, `go_home before DockStation (${goHome}, ${dock})`);
    assert.ok(kill > dock, `autonomy stopped only after the drive (${kill} > ${dock})`);
        assert.ok(all.slice(0, dock).some(c => /rosnode kill \/robot_adriano\/speech2text|STOP_STT/.test(c)), 'STT off before the drive');
    assert.deepEqual(lowBatterySpeech(w), [], 'homing: no webapp speech (the autonomy node speaks)');
    // Tour already HOME on need_for_charge (battery dock through batteryHomeDrive): silent too.
    const t = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: true, tourOut: { value: tourMsg(TOUR_HOME) } });
    assert.equal(await t.wf.needChargeHome(ws, { pipelineState: 3, startMode: 'full' }, R), 'tour_home');
    await waitFor(() => t.log.calls.includes('docking'));
    assert.ok(t.log.calls.includes('docking'));
    assert.deepEqual(lowBatterySpeech(t), [], 'tour HOME battery dock: no webapp speech');
}

// need_for_charge with the autonomy tour: one trigger only.
async function testNeedChargeHome() {
    const ws = { send() {} };
    const state = () => ({ pipelineState: 3, startMode: 'full' });
    const dockSent = w => has(w.log.commands, /target_location.*DOCK_STATION/);
    const tourStopSent = w => has(w.log.launches.concat(w.log.commands), /tour\/command.*stop/);
    // 1. Tour running: no DockStation, no tour stop, no autonomy kill; dock on the tour's HOME.
    let tourOut = { value: tourMsg({ state: 'NAVIGATING', go_home: null }) };
    let w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut });
    let st = state();
    assert.equal(await w.wf.needChargeHome(ws, st, R), 'wait_tour');
    await new Promise(r => setTimeout(r, 20));
    assert.ok(!dockSent(w) && !tourStopSent(w) && !has(w.log.launches, /adriano_autonomy/), 'tour keeps its go-home');
    tourOut.value = tourMsg({ state: 'GO_HOME', reason: 'conversation', go_home: 'tour_go_home_battery' });
    assert.equal(await w.wf.checkTourHome(ws, st, R, Date.now() + 5000), false);
    tourOut.value = tourMsg(TOUR_HOME);
    assert.equal(await w.wf.checkTourHome(ws, st, R, Date.now() + 10000), true);
    await waitFor(() => w.log.calls.includes('docking'));
    assert.ok(w.log.calls.includes('docking') && !dockSent(w), 'docked without a second DockStation');
    assert.deepEqual(lowBatterySpeech(w), [], 'checkTourHome battery return: no webapp speech');
    assert.ok(w.log.events.some(e => e.event === 'battery.home_by_tour'), 'path logged');
    // 2. Tour already HOME when need_for_charge fires: dock now, no DockStation; the watcher does not dock again.
    tourOut = { value: tourMsg(TOUR_HOME) };
    w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut });
    st = state();
    assert.equal(await w.wf.needChargeHome(ws, st, R), 'tour_home');
    assert.equal(await w.wf.checkTourHome(ws, st, R, Date.now() + 5000), false, 'no second dock');
    await waitFor(() => w.log.calls.includes('docking'));
    assert.ok(!dockSent(w));
    // 3. Tour silent for 120 s: our own Home (DockStation).
    tourOut = { value: tourMsg({ state: 'GO_HOME', reason: 'conversation', go_home: 'tour_go_home_battery' }) };
    w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut });
    st = state();
    assert.equal(await w.wf.needChargeHome(ws, st, R), 'wait_tour');
    assert.equal(await w.wf.checkTourHome(ws, st, R, Date.now() + 60000), false, 'still waiting at 60 s');
    assert.equal(await w.wf.checkTourHome(ws, st, R, Date.now() + 121000), true, 'fallback at 120 s');
    await waitFor(() => dockSent(w));
    assert.ok(dockSent(w), 'own DockStation after the timeout');
    assert.ok(w.log.events.some(e => e.event === 'battery.home_fallback'));
    // 4. Tour idle or stopped: our own Home as before.
    for (const idle of ['IDLE', 'STOPPED']) {
        w = await loadWorkflow({ present: new Set(), autonomy: true, tourOut: { value: tourMsg({ state: idle, go_home: null }) } });
        assert.equal(await w.wf.needChargeHome(ws, state(), R), 'webapp', idle);
        await waitFor(() => dockSent(w));
        assert.ok(dockSent(w), `${idle}: own DockStation`);
    }
    // 5. AUTONOMY off: our own Home, no tour read.
    w = await loadWorkflow({ present: new Set(), autonomy: false, tourOut: { value: tourMsg(TOUR_HOME) } });
    assert.equal(await w.wf.needChargeHome(ws, state(), R), 'webapp');
    await waitFor(() => dockSent(w));
    assert.ok(dockSent(w), 'autonomy off: own DockStation');
    assert.equal(w.wf.isTourGoHome({ state: 'HOME', reason: 'tour_complete_go_home', go_home: null }), false, 'prefix only');
    assert.equal(w.wf.isTourGoHome({ state: 'HOME', go_home: 'something_else' }), false, 'prefix only');
}


// Review round 7 (item 3), owner decision H: the manual Torna in base is unchanged, so a manual Home that docks at
// 15 % still says SAY_TIRED. The low-battery Homes (webapp path, homing path) do not.
async function testDockSayTiredManualOnly() {
    const ws = { send() {} };
    const battery = { timerIsSet: () => true, getBatteryLevel: () => 15, getReadingAgeMs: () => 800, getIsDocked: () => true, getPowerAlert: () => false };
    const settings = { autoShutdownOnDock: false };
    const tired = w => has(w.log.launches, /launch_say_tired$/);
    let w = await loadWorkflow({ present: new Set([TTS, STT]), battery, settings });
    assert.equal(await w.wf.robotHomeClick(ws, { pipelineState: 3, startMode: 'full' }, R), true);
    assert.ok(tired(w), 'manual Home at 15 %: SAY_TIRED at the dock');
    w = await loadWorkflow({ present: new Set([TTS, STT]), battery, settings });
    assert.equal(await w.wf.needChargeHome(ws, { pipelineState: 3, startMode: 'full' }, R), 'webapp');
    await waitFor(() => w.log.events.some(e => /^shutdown\.auto/.test(e.event)));
    assert.ok(w.log.events.some(e => /^shutdown\.auto/.test(e.event)), 'low-battery Home reached the dock check');
    assert.deepEqual(lowBatterySpeech(w), [], 'low-battery Home: no SAY_TIRED');
    w = await loadWorkflow({ present: new Set([TTS, STT]), battery, settings, autonomy: true, tourOut: { value: tourMsg({ state: 'IDLE', go_home: null }) } });
    assert.equal(await w.wf.needChargeHome(ws, { pipelineState: 3, startMode: 'full' }, R), 'webapp');
    await waitFor(() => w.log.events.some(e => /^shutdown\.auto/.test(e.event)));
    assert.ok(w.log.events.some(e => /^shutdown\.auto/.test(e.event)), 'homing Home reached the dock check');
    assert.deepEqual(lowBatterySpeech(w), [], 'homing Home: no SAY_TIRED');
}

// Owner 2026-12-03 ~17:00: a low-battery Home WITHOUT the autonomy node is silent: no tired line, no SAY_TIRED, no
// SAY_MOVE_OVER (logged battery.tired_line skipped_no_autonomy). The arm still clears before DockStation. The manual
// Home button keeps SAY_MOVE_OVER as before.
async function testBatteryTiredLine() {
    const ws = { send() {} };
    const st = () => ({ pipelineState: 3, startMode: 'full' });
    const dockSent = w => has(w.log.commands, /target_location.*DOCK_STATION/);
    const skipped = w => w.log.events.some(e => e.event === 'battery.tired_line' && e.detail === 'tired_line=skipped_no_autonomy');
    // 1. AUTONOMY off, 2. autonomy on but no tour status (node not answering).
    for (const autonomy of [false, true]) {
        const w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy, tourOut: { value: '' } });
        assert.equal(await w.wf.needChargeHome(ws, st(), R), 'webapp');
        await waitFor(() => w.log.calls.includes('docking'));
        assert.ok(w.log.calls.includes('docking'), `autonomy=${autonomy}: docked`);
        assert.deepEqual(lowBatterySpeech(w), [], `autonomy=${autonomy}: silent`);
        assert.ok(skipped(w), `autonomy=${autonomy}: logged`);
        const order = w.log.order;
        const cancel = order.findIndex(c => typeof c === 'string' && c.includes('handshake_cancel'));
        assert.ok(cancel >= 0 && cancel < order.findIndex(c => typeof c === 'string' && /target_location.*DOCK_STATION/.test(c)), 'arm first');
    }
    // 3. Tour silent for 120 s: the fallback Home is silent too.
    let w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: true,
        tourOut: { value: tourMsg({ state: 'GO_HOME', reason: 'conversation', go_home: 'tour_go_home_battery' }) } });
    const s3 = st();
    assert.equal(await w.wf.needChargeHome(ws, s3, R), 'wait_tour');
    assert.equal(await w.wf.checkTourHome(ws, s3, R, Date.now() + 121000), true);
    await waitFor(() => w.log.calls.includes('docking'));
    assert.ok(dockSent(w) && w.log.calls.includes('docking'), 'fallback docked');
    assert.deepEqual(lowBatterySpeech(w), [], 'fallback: silent');
    assert.ok(skipped(w), 'fallback: logged');
    // 4. Manual Torna in base: SAY_MOVE_OVER as before, nothing logged as skipped.
    w = await loadWorkflow({ present: new Set([TTS, STT]) });
    assert.equal(await w.wf.robotHomeClick(ws, st(), R), true);
    assert.ok(has(w.log.launches, /&& \.SAY_MOVE_OVER$/), 'manual Home: SAY_MOVE_OVER');
    assert.ok(!skipped(w));
    const go = w.wf.navCommands.go(R, 'Mostra1');
    assert.ok(go.indexOf('handshake_cancel') >= 0 && go.indexOf('handshake_status') < go.indexOf('target_location'), 'target waits for the arm');
    assert.ok(w.wf.navCommands.unstuck(R, 'Mostra1').indexOf('handshake_status') < w.wf.navCommands.unstuck(R, 'Mostra1').indexOf('target_location'));
    assert.ok(!go.includes("'"));
}

// Settings "Avvia il tour all'avvio" (tourAutostart): a full Start and a Riprendi send "start" once; switch off,
// static/balance, a tour already running, or Start Tour's own full start send nothing extra.
async function testTourAutostart() {
    const ws = { send() {} };
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const up = () => new Set([TTS, STT, '/rosout', ...NAV, '/adriano_autonomy']);
    const starts = log => log.launches.filter(c => /tour\/command std_msgs\/String "data: start"/.test(c)).length;
    const auto = log => log.events.filter(e => e.event === 'tour.autostart').map(e => e.outcome + (e.detail ? ':' + e.detail : ''));

    const skip = (s, st, en = true, sw = true) => w.wf.tourAutostartSkip(en, sw, s, st);
    const p0 = up();
    let w = await loadWorkflow({ present: p0, autonomy: true, onLaunch: relaunching(p0) });
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, null), null);
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, { state: 'IDLE' }), null);
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, { state: 'STOPPED' }), null);
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, null, true, undefined), null, 'missing key: default ON');
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, null, false), 'autonomy_off');
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, null, true, false), 'switch_off');
    assert.equal(skip({ pipelineState: 4, startMode: 'full' }, null), 'not_work_mode');
    assert.equal(skip({ pipelineState: 3, startMode: 'balance' }, null), 'mode_balance');
    assert.equal(skip({ pipelineState: 3, startMode: 'static' }, null), 'mode_static');
    for (const st of ['NAVIGATING', 'PAUSED', 'RETRY', 'DWELL', 'GO_HOME']) {
        assert.equal(skip({ pipelineState: 3, startMode: 'tour' }, { state: st }), `tour_${st}`, st);
    }
    // 2026-12-01 15:35: never "start" against a battery go-home
    assert.equal(skip({ pipelineState: 3, startMode: 'full' }, { state: 'HOME', go_home: 'tour_go_home_battery' }), 'tour_going_home');
    assert.equal(w.wf.tourAutostartSkip(true, true, { pipelineState: 3, startMode: 'full' }, null, true), 'need_charge');

    // Start: one "start" after WORK_MODE, then Pausa / Riprendi: one more.
    let state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'a'), true);
    await waitFor(() => auto(w.log).length === 2);
    assert.equal(starts(w.log), 1, 'Start: tour started once');
    assert.ok(!has(w.log.commands, /target_location std_msgs/), 'autostart: no startup drive, Mostra1 is the first station of the tour');
    assert.equal(state.startMode, 'tour');
    const order = w.log.order;
    assert.ok(order.indexOf('startup.complete') < order.indexOf('tour.autostart'), 'after WORK_MODE');
    assert.equal(state.pipelineState, 3);
    assert.deepEqual(auto(w.log), ['dispatched', 'passed']);
    await w.wf.pauseProcedures(ws, state, R);
    state.pipelineState = 4;
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
    await waitFor(() => starts(w.log) === 2);
    assert.equal(starts(w.log), 2, 'Riprendi: tour started again');

    // Start Tour from Settings (robot off): its own start only, no second "start".
    w = await loadWorkflow({ present: up(), autonomy: true });
    assert.equal(await w.wf.startTour(ws, { pipelineState: 0 }, R, 'b'), true);
    await new Promise(r => setTimeout(r, 50));
    assert.equal(starts(w.log), 1, 'Start Tour: one start');
    assert.deepEqual(auto(w.log), []);

    // Switch off; balance mode; tour already running; autonomy off.
    w = await loadWorkflow({ present: up(), autonomy: true, settings: { tourAutostart: false } });
    assert.equal(await w.wf.robotPowerOnClick(ws, { pipelineState: 0 }, R, 'c'), true);
    await waitFor(() => auto(w.log).length > 0);
    assert.equal(starts(w.log), 0);
    assert.deepEqual(auto(w.log), ['skipped:switch_off']);
    assert.ok(has(w.log.commands, /target_location std_msgs/), 'no autostart: the startup drive, as before');
    // The status as rostopic echo prints it on the robot (2026-12-03 11:29): three lines.
    const wrapped = 'x\ndata: "{\\"state\\": \\"PAUSED\\", \\"station\\": \\"Mostra1\\", \\"reason\\": \\"conversation\\", \\"\\\n' +
        '  goal_id\\": null, \\"go_home\\": null, \\"busy\\": \\"conversation\\", \\"dwell_left\\":\\\n  \\ null}"\n---\n';
    assert.deepEqual(w.wf.parseTourStatus(wrapped), { state: 'PAUSED', station: 'Mostra1', reason: 'conversation',
        goal_id: null, go_home: null, busy: 'conversation', dwell_left: null });
    assert.equal(w.wf.parseTourStatus(''), null);
    // Navigazione panel (settingsPanel.js): the same three lines, each prefixed "TOUR " by navCommands.status.
    const panel = wrapped.split('\n').filter(l => l && l !== 'x' && l !== '---').map(l => `TOUR ${l}`);
    assert.equal(w.wf.parseTourStatus(panel.map(l => l.slice(5)).join('\n')).busy, 'conversation');
    assert.match(w.wf.navCommands.status(R), /tour\/status 2>\/dev\/null \| sed -n "\/\^data:\/,\/\^---\/p"/, 'panel reads every line');
    w = await loadWorkflow({ present: up(), autonomy: true });
    assert.equal(await w.wf.robotPowerOnClick(ws, { pipelineState: 0 }, R, 'd', 'balance'), true);
    await waitFor(() => auto(w.log).length > 0);
    assert.deepEqual(auto(w.log), ['skipped:mode_balance']);
    assert.equal(starts(w.log), 0, 'balance: no tour');
    w = await loadWorkflow({ present: up(), autonomy: true, tourOut: { value: tourMsg({ state: 'DWELL' }) } });
    assert.equal(await w.wf.robotPowerOnClick(ws, { pipelineState: 0 }, R, 'e'), true);
    await waitFor(() => auto(w.log).length > 0);
    assert.equal(starts(w.log), 0, 'tour already running: nothing');
    assert.deepEqual(auto(w.log), ['skipped:tour_DWELL']);
    w = await loadWorkflow({ present: up() });
    assert.equal(await w.wf.robotPowerOnClick(ws, { pipelineState: 0 }, R, 'f'), true);
    await new Promise(r => setTimeout(r, 50));
    assert.equal(starts(w.log), 0);
    assert.deepEqual(auto(w.log), [], 'autonomy off: not even logged');
}

// 2026-12-01 on the robot: the startup drive to Mostra1 was still active when the autostart sent "start"; the tour
// refused (start_refused_another_goal_is_active) and the autostart gave up after 60 s. It must wait for the drive,
// never cancel it, and stop waiting on Pausa, Home, Stop, a state other than WORK_MODE, or the switch off.
async function testTourWaitsForStartupDrive() {
    const ws = { send() {} };
    const up = () => new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`, '/adriano_autonomy']);
    const START = /tour\/command std_msgs\/String "data: start"/;
    const starts = log => log.launches.filter(c => START.test(c)).length;
    const auto = log => log.events.filter(e => e.event === 'tour.autostart').map(e => e.outcome);
    const ev = (log, name) => log.events.filter(e => e.event === name).map(e => e.outcome);
    const refused = tourMsg({ state: 'IDLE', reason: 'start_refused_another_goal_is_active' });
    const running = tourMsg({ state: 'NAVIGATING', station: 'Mostra2' });
    // Other stdout lines before the status (setup scripts) must not hide it.
    const drive = n => { let calls = 0; return cmd => 'setup noise\n' + (START.test(cmd) && ++calls > n ? running : refused); };
    const settle = () => new Promise(r => setTimeout(r, 30));

    // Start: refused for 30 rounds (longer than the old 18 retries), then the drive ends: the tour starts.
    let w = await loadWorkflow({ present: up(), autonomy: true, waitReply: drive(30) });
    let state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'a'), true);
    await waitFor(() => auto(w.log).length === 2);
    assert.deepEqual(auto(w.log), ['dispatched', 'passed'], 'autostart waits for the startup drive');
    assert.equal(starts(w.log), 31);
    assert.deepEqual(ev(w.log, 'tour.wait'), ['waiting', 'ended'], 'the wait is logged');
    assert.equal(state.startMode, 'tour');
    assert.ok(!has(w.log.launches.concat(w.log.commands), /move_base\/cancel|data: stop/), 'the startup drive is never cancelled');
    assert.ok(w.log.launches.every(c => !c.includes("'")), 'no single quote in local commands');

    // Pausa during the wait: no "start" after it.
    w = await loadWorkflow({ present: up(), autonomy: true, waitReply: () => refused });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'b'), true);
    await waitFor(() => ev(w.log, 'tour.wait').length === 1);
    await w.wf.pauseProcedures(ws, state, R);
    await waitFor(() => auto(w.log).length === 2);
    let n = starts(w.log);
    await settle();
    assert.equal(starts(w.log), n, 'Pausa: no start after it');
    assert.deepEqual(auto(w.log), ['dispatched', 'cancelled']);
    assert.ok(w.log.events.some(e => e.event === 'tour.check' && e.outcome === 'cancelled'));

    // Switch turned off during the wait.
    w = await loadWorkflow({ present: up(), autonomy: true, waitReply: () => refused });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'c'), true);
    await waitFor(() => ev(w.log, 'tour.wait').length === 1);
    w.cfg.tourAutostart = false;
    await waitFor(() => auto(w.log).length === 2);
    assert.deepEqual(auto(w.log), ['dispatched', 'cancelled'], 'switch off ends the wait');
    n = starts(w.log);
    await settle();
    assert.equal(starts(w.log), n);

    // Settings "Start Tour" during the drive: returns at once (button free), the tour starts after the drive.
    w = await loadWorkflow({ present: up(), autonomy: true, waitReply: drive(5) });
    state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.startTour(ws, state, R, 'd'), true, 'manual start: waits, does not fail');
    await waitFor(() => state.startMode === 'tour');
    assert.equal(state.startMode, 'tour');
    assert.equal(starts(w.log), 6);

    // Navigazione Stop during a manual wait: no "start" after it, no popup.
    w = await loadWorkflow({ present: up(), autonomy: true, waitReply: () => refused });
    state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.startTour(ws, state, R, 'e'), true);
    await w.wf.stopNavigation(ws, state, R, 'interrupt');
    await settle();
    n = starts(w.log);
    await settle();
    assert.equal(starts(w.log), n, 'Stop: no start after it');
    assert.equal(state.startMode, 'full');
    assert.ok(w.log.events.some(e => e.event === 'tour.check' && e.outcome === 'cancelled'));
    assert.deepEqual(w.log.popups, [], 'operator stop: no failure popup');
}

// "Sono a" and "Sblocca e riprova".
async function testRelocalize() {
    const ws = { send() {} };
    const w = await loadWorkflow({ present: new Set(), autonomy: true });
    const state = { pipelineState: 3, startMode: 'full', navTarget: 'Mostra1' };
    assert.equal(await w.wf.relocalizeAt(ws, state, R, 'Nowhere'), false);
    assert.equal(await w.wf.relocalizeAt(ws, state, R, 'Mostra1'), true);
    const c = w.log.commands[w.log.commands.length - 1];
    assert.ok(/tour\/command.*"data: stop".*move_base\/cancel.*\/initialpose .*x: 3.1, y: -3.4.*z: -0.4, w: 0.9.*clear_costmaps/.test(c), c);
    assert.ok(!c.includes("'") && !c.includes('target_location'), 'no quote, no motion');
    assert.equal(await w.wf.unstuckNavigation(ws, state, R), true);
    const u = w.log.commands[w.log.commands.length - 1];
    assert.ok(/move_base\/cancel.*clear_costmaps.*target_location std_msgs\/String "data: Mostra1"/.test(u), u);
    assert.equal(await w.wf.unstuckNavigation(ws, { pipelineState: 4, navTarget: 'Mostra1' }, R), false, 'paused: no motion');
}

// 2026-12-02: after a power cut the saved state said PAUSED; Riprendi launched speech and head with no ROS master
// and spun for 2 minutes. Master refused: nothing is launched, the state goes to INIT and the operator is told.
async function testNoMasterBlocksResumePauseHome() {
    for (const [name, call, from] of [
        ['resume', (wf, ws, st) => wf.restartFromPauseProcedures(ws, st, R), 4],
        ['pause', (wf, ws, st) => wf.pauseProcedures(ws, st, R), 3],
        ['home', (wf, ws, st) => wf.robotHomeClick(ws, st, R), 3]]) {
        const w = await loadWorkflow({ present: new Set(), masterUp: false, autonomy: true });
        const state = { pipelineState: from, startMode: 'full', isPowered: true, isRunning: true };
        const sent = [];
        const ws = { send: m => sent.push(JSON.parse(m)) };
        assert.equal(await call(w.wf, ws, state), false, `${name}: refused`);
        assert.equal(state.pipelineState, 0, `${name}: back to INIT`);
        assert.equal(state.isPowered, false, `${name}: not powered`);
        assert.equal(w.log.launches.length + w.log.commands.length, 0, `${name}: nothing launched or sent`);
        assert.ok(w.log.events.some(e => e.event === `${name}.blocked` && e.stage === 'ros_master'), `${name}: logged`);
        assert.ok(w.log.popups.includes('Adriano non è attivo'), `${name}: operator told`);
        assert.ok(sent.some(m => m.data && m.data.pipelineState === 0), `${name}: INIT sent to the server`);
        const loading = w.log.order.filter(o => o.startsWith('loading:'));
        assert.equal(loading[0], 'loading:true', `${name}: spinner up while the master is checked`);
        assert.equal(loading[loading.length - 1], 'loading:false', `${name}: spinner down after the refusal`);
    }
    // A second tap while the check runs (up to 6 s) does not start a second procedure.
    {
        let answer;
        const slow = new Promise(r => { answer = r; });
        const w = await loadWorkflow({ present: new Set(), masterUp: slow, autonomy: true });
        const state = { pipelineState: 3, startMode: 'full', isPowered: true, isRunning: true };
        const ws = { send() {} };
        const first = w.wf.pauseProcedures(ws, state, R);
        assert.equal(await w.wf.pauseProcedures(ws, state, R), false, 'second tap: refused at once');
        assert.ok(w.log.events.some(e => e.event === 'pause.busy'), 'second tap: logged as busy');
        assert.equal(state.pipelineState, 3, 'second tap: state untouched');
        answer(false);
        assert.equal(await first, false, 'first tap: refused (master off)');
        assert.equal(w.log.events.filter(e => e.event === 'pause.blocked').length, 1, 'one check, one reset');
        assert.equal(w.log.calls.filter(c => c === 'master_check').length, 1, 'the master is asked once');
    }
    // Unknown (base booting, Wi-Fi): the resume runs as before.
    const present = new Set([TTS, STT]);
    const w = await loadWorkflow({ present, masterUp: null, onLaunch: relaunching(present) });
    assert.equal(await w.wf.restartFromPauseProcedures({ send() {} }, { pipelineState: 4, startMode: 'full' }, R), true);
    assert.ok(w.log.calls.includes('master_check'));
}

// A hung await leaves the event loop empty and node exits 0: fail unless the end is reached.
process.exitCode = 1;
// ANIMA-LIVE-68: the emergency button during Start, Riprendi or Pausa. The procedure launches nothing more after the
// press, never writes WORK_MODE or PAUSED over RECOVERY_FROM_EMERGENCY, and no tour start follows.
async function testEmergencyStopsProcedures() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const states = [];
    const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    let w, state, pressed = false;
    const pressOn = re => c => { if (!pressed && re.test(c)) { pressed = true; w.wf.emergencyButtonPressed(ws, state, R); } };

    // Start: the press comes with the TTS launch (stand-up phase).
    let present = new Set([TTS, STT, '/rosout', ...NAV, '/adriano_autonomy']);
    w = await loadWorkflow({ present, autonomy: true, onLaunch: pressOn(/launch_tts/) });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'e1'), false);
    await new Promise(r => setTimeout(r, 20));
    assert.ok(pressed);
    assert.equal(state.pipelineState, 6, 'RECOVERY_FROM_EMERGENCY stays');
    assert.ok(!states.includes(3), 'never WORK_MODE');
    assert.ok(!w.log.commands.some(c => /launch_nav|target_location/.test(c)), 'no navigation after the press');
    assert.ok(!w.log.launches.some(c => /data: start/.test(c)), 'no tour start');
    assert.ok(w.log.events.some(e => e.event === 'emergency.refused' || e.event === 'emergency.aborted'));

    // Riprendi: the press comes with the TTS relaunch.
    pressed = false; states.length = 0;
    present = new Set(['/rosout', '/adriano_autonomy']);
    w = await loadWorkflow({ present, autonomy: true, onLaunch: c => { relaunching(present)(c); pressOn(/launch_tts/)(c); } });
    state = { pipelineState: 4, startMode: 'full', isPowered: true };
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), false);
    assert.equal(state.pipelineState, 6);
    assert.ok(!states.includes(3), 'Riprendi: never WORK_MODE');
    assert.ok(!w.log.launches.some(c => /data: start/.test(c)), 'Riprendi: no tour start');

    // Pausa: the press comes with the speech kill; the nodes then vanish (CLEANUP), which must not read as paused.
    pressed = false; states.length = 0;
    present = new Set([TTS, STT, '/rosout']);
    w = await loadWorkflow({ present, onLaunch: pressOn(/kill_speech/) });
    state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.pauseProcedures(ws, state, R), false);
    assert.equal(state.pipelineState, 6);
    assert.ok(!states.includes(4), 'Pausa: never PAUSED');
}

// P0-7 (audit 2026-12-03): "Restart speech" in PAUSED relaunched both speech nodes, so the paused robot listened
// and answered. It runs in WORK_MODE only; in any other state nothing is launched or killed.
async function testRestartSpeechOnlyInWorkMode() {
    for (const st of [0, 4, 5, 6]) {
        const w = await loadWorkflow({ present: new Set([TTS, STT]) });
        assert.equal(await w.wf.restartSpeech({ send() {} }, R, { pipelineState: st }), false, `state ${st}: refused`);
        assert.equal(w.log.launches.length + w.log.commands.length, 0, `state ${st}: nothing killed or launched`);
        assert.ok(w.log.events.some(e => e.event === 'speech.restart' && e.outcome === 'refused'), `state ${st}: logged`);
    }
    const present = new Set([TTS, STT]);
    const w = await loadWorkflow({ present, onLaunch: relaunching(present) });
    assert.equal(await w.wf.restartSpeech({ send() {} }, R, { pipelineState: 3 }), true, 'WORK_MODE: restarted');
    assert.ok(has(w.log.launches, /rosnode kill .*speech2text/) && has(w.log.launches, /launch_stt/));
    // Review defect 11: an emergency during the restart -> no speech launch after it.
    const p2 = new Set([TTS, STT]);
    const ws = { send() {} };
    const st = { pipelineState: 3, startMode: 'full' };
    let w2;
    w2 = await loadWorkflow({ present: p2, onLaunch: c => { if (/rosnode kill .*speech2text/.test(c)) w2.wf.emergencyButtonPressed(ws, st, R); } });
    await w2.wf.restartSpeech(ws, R, st);
    assert.ok(!has(w2.log.launches, /launch_stt|launch_tts/), 'emergency: no speech launch after it');
}

// P0-6 (audit 2026-12-03): with the tour autostart a Start sends no drive to Mostra1 (7b83e8a). When the tour then
// fails to start, a popup and the old startup drive follow. A cancelled start (Pausa) or an emergency: no drive.
async function testTourFailureFallsBackToStartupDrive() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const drive = log => log.commands.filter(c => /target_location std_msgs\/String/.test(c)).length;
    const auto = log => log.events.filter(e => e.event === 'tour.autostart').map(e => e.outcome);
    // No autonomy node: startAutonomyTour fails (false).
    let w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true });
    let state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, state, R, 'a'), true);
    await waitFor(() => drive(w.log) > 0);
    assert.deepEqual(auto(w.log), ['dispatched', 'failed']);
    assert.ok(w.log.events.some(e => e.event === 'startup.service' && e.stage === 'target_location' && e.outcome === 'skipped'), 'Start left the drive to the tour');
    assert.deepEqual(w.log.popups, ['Il tour non è partito'], 'operator told');
    assert.equal(drive(w.log), 1, 'the old startup drive, once');
    assert.ok(w.log.order.indexOf('tour.fallback') > w.log.order.lastIndexOf('tour.autostart'), 'after the failure');
    // Review defect 8: the fallback drive stops the tour and move_base first, then waits 2 s.
    const fb = w.log.commands.find(c => /target_location std_msgs\/String/.test(c));
    assert.ok(/data: stop".*move_base\/cancel.*sleep 2;.*target_location std_msgs\/String "data: '.TARGET_LOC'"/.test(fb), 'tour stopped first: ' + fb.slice(0, 200));
    // A newer tour start (Navigazione, Home, Pausa: tourStartEpoch changes) during the popup: no drive.
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true,
        api: { showSyncedPopup: async (_ws, p) => { w.log.popups.push(p.title); if (p.title === 'Il tour non è partito') await w.wf.navigateTo({ send() {} }, state, R, 'DockStation'); return true; } } });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, state, R, 'a2'), true);
    await waitFor(() => w.log.popups.includes('Il tour non è partito'));
    await new Promise(r => setTimeout(r, 30));
    assert.ok(!w.log.commands.some(c => /target_location std_msgs\/String "data: '.TARGET_LOC'"/.test(c)), 'tour epoch changed: no fallback drive');
    // Emergency before the failure is known: no drive.
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true });
    state = { pipelineState: 0 };
    const ws = { send() {} };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'b'), true);
    w.wf.emergencyButtonPressed(ws, state, R);
    await new Promise(r => setTimeout(r, 50));
    assert.equal(drive(w.log), 0, 'emergency: no drive');
    // Pausa during the popup: no drive.
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true,
        api: { showSyncedPopup: async (_ws, p) => { w.log.popups.push(p.title); if (p.title === 'Il tour non è partito') state.pipelineState = 4; return true; } } });
    state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'c'), true);
    await waitFor(() => w.log.popups.length > 0);
    await new Promise(r => setTimeout(r, 20));
    assert.equal(drive(w.log), 0, 'paused during the popup: no drive');
}

// P0-4 (audit 2026-12-03): an emergency during Torna in base or its docking. The emergency's CLEANUP also ends the
// docking node, which handleDockingMovement read as "move done", and DOCKED was written over RECOVERY_FROM_EMERGENCY.
async function testEmergencyDuringHomeAndDocking() {
    const states = [];
    const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    let w, state, abortedSeen;
    // 1. Press during the docking move; the move itself reports done (as the old api did when the node vanished).
    w = await loadWorkflow({ present: new Set(), api: { handleDockingMovement: async (_ws, _r, dir, _d, _id, aborted) => {
        w.log.calls.push('docking');
        await w.wf.emergencyButtonPressed(ws, state, R);
        abortedSeen = typeof aborted === 'function' && aborted();
        return true; } } });
    state = { pipelineState: 3, startMode: 'full' };
    const homed = await w.wf.robotHomeClick(ws, state, R);
    assert.ok(!states.includes(5), 'never DOCKED');
    assert.equal(state.pipelineState, 6, 'RECOVERY_FROM_EMERGENCY stays');
    assert.equal(abortedSeen, true, 'the docking move is told about the emergency');
    assert.equal(homed, false, 'Home reports the abort');
    assert.equal(w.log.order.filter(o => /^loading:/.test(o)).pop(), 'loading:false', 'spinner down');
    // 2. Press during the stops before the drive: no DockStation, no docking.
    states.length = 0;
    let pressed = false;
    w = await loadWorkflow({ present: new Set(), onLaunch: c => { if (!pressed && /handshake_cancel/.test(c)) { pressed = true; w.wf.emergencyButtonPressed(ws, state, R); } } });
    state = { pipelineState: 3, startMode: 'full' };
    const homed2 = await w.wf.robotHomeClick(ws, state, R);
    assert.ok(pressed);
    assert.ok(!has(w.log.commands, /target_location.*DOCK_STATION/), 'no DockStation after the press');
    assert.equal(homed2, false);
    assert.ok(!w.log.calls.includes('docking'), 'no docking after the press');
    assert.equal(state.pipelineState, 6);
    assert.ok(!states.includes(5));
    // 3. No emergency: DOCKED as before.
    states.length = 0;
    w = await loadWorkflow({ present: new Set() });
    state = { pipelineState: 3, startMode: 'full' };
    assert.equal(await w.wf.robotHomeClick(ws, state, R), true);
    assert.equal(state.pipelineState, 5);
}

// P0-4, api side: the docking node vanishes because of the emergency CLEANUP -> false, no "Fatto" popup.
async function testDockingMoveEmergency() {
    let nodeUp = true, aborted = false;
    const popups = [];
    const loadApi = () => loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'base' }, LAUNCH_COMMANDS: { DOCKING: 'docking_launch' } },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, {
        setTimeout: fn => setTimeout(fn, 0), WebSocket: { OPEN: 1 },
        Swal: { isVisible: () => false, close() {}, showLoading() {}, fire: p => { popups.push(p.title); return Promise.resolve({ isConfirmed: true }); } },
        fetch: async (url) => {
            if (url === '/grep-command') {
                const out = nodeUp ? `/${R}/wheels/docking\n` : '';
                nodeUp = false; aborted = true;   // the press comes right after the move started: CLEANUP ends the node
                return { ok: true, json: async () => ({ output: out }) };
            }
            return { ok: true, json: async () => ({ success: true }) };
        }
    });
    let api = await loadApi();
    const ws = { send() {}, readyState: 1 };
    assert.equal(await api.handleDockingMovement(ws, R, 'forward', 0, 'a', () => aborted), false, 'emergency: not done');
    assert.ok(!popups.includes('Fatto'), 'no "move done" popup');
    nodeUp = true; aborted = false; popups.length = 0;
    api = await loadApi();
    assert.equal(await api.handleDockingMovement(ws, R, 'forward', 0, 'a', () => false), true, 'no emergency: done as before');
    assert.ok(popups.includes('Fatto'));
    // Review defect 4: the emergency comes during the 5 s "Libera lo spazio" popup: the move is not sent.
    const sent = [];
    api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'base' }, LAUNCH_COMMANDS: { DOCKING: 'docking_launch' } },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, {
        setTimeout: fn => setTimeout(fn, 0), WebSocket: { OPEN: 1 },
        Swal: { isVisible: () => false, close() {}, showLoading() {}, fire: p => { if (/si sposta/.test(p.title)) aborted = true; return Promise.resolve({ isConfirmed: true }); } },
        fetch: async (url, o) => { sent.push(`${url} ${o && o.body}`); return { ok: true, json: async () => ({ success: true, output: '' }) }; }
    });
    aborted = false;
    for (const dir of ['forward', 'backward']) {
        aborted = false;
        assert.equal(await api.handleDockingMovement(ws, R, dir, 0, 'a', () => aborted), false, `${dir}: emergency during the popup`);
    }
    assert.ok(!sent.some(x => /docking_launch/.test(x)), 'no docking launch after the emergency');
}

// P0-3 + owner decision B (2026-12-03): each drive home has 10 min (clock faked); after a timeout it is retried
// once (owner: 2 attempts; tour stop + move_base cancel, DockStation again); after the second: goal cancelled, spinner down, the blocking
// procedure popup, and the robot repeats the procedure every 20 s until the operator proceeds or the emergency.
async function testHomeDriveDeadline() {
    let t = 0;
    class FakeDate extends Date { static now() { return t; } }
    const ws = { send() {} };
    let reached = () => false, polls = 0;
    // Each poll takes 2 s of the fake clock; the old endless loop is let out after 2000 polls so it fails, not hangs.
    const api = (extra = {}) => ({ targetReachedCheck: async () => { t += 2000; return ++polls > 2000 || reached(); }, ...extra });
    const says = w => w.log.launches.filter(c => c.includes('ego_speech') && c.includes('Non riesco a tornare in base')).length;
    const retries = w => w.log.commands.filter(c => /move_base\/cancel.*target_location std_msgs\/String "data: .DOCK_STATION"/.test(c)).length;
    for (const path of ['button', 'battery', 'tour']) {
        t = 0; polls = 0;
        let tap;
        const tourOut = { value: tourMsg(path === 'tour' ? { state: 'HOME', reason: 'tour_go_home_battery', go_home: 'tour_go_home_battery' } : { state: 'IDLE', go_home: null }) };
        const w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: path !== 'button', tourOut, globals: { Date: FakeDate },
            battery: { getPowerAlert: () => false },   // the harness default is true (emergency on)
            api: api({ showSyncedPopup: (_ws, p) => { w.log.popups.push(p.title); return p.title === 'Non riesco a tornare in base' ? new Promise(r => { tap = r; }) : Promise.resolve(true); } }) });
        const state = { pipelineState: 3, startMode: 'full' };
        if (path === 'button') await w.wf.robotHomeClick(ws, state, R);
        else if (path === 'battery') await w.wf.needChargeHome(ws, state, R);
        else await w.wf.checkTourHome(ws, state, R, 5000);
        for (let i = 0; i < 2000 && !tap; i++) await new Promise(r => setTimeout(r, 5));   // 3 x 300 polls, not awaited on these paths
        assert.deepEqual(w.log.popups, ['Non riesco a tornare in base'], `${path}: the procedure popup`);
        assert.equal(retries(w), 1, `${path}: retried once (2 attempts)`);
        assert.ok(polls >= 2 * 300 && polls <= 2 * 302, `${path}: 2 x 10 min (${polls} polls of 2 s)`);
        assert.deepEqual(w.log.events.filter(e => e.event === 'home.drive').map(e => e.outcome), ['timeout', 'timeout']);
        assert.ok(w.log.commands.slice(-3).some(c => /move_base\/cancel/.test(c) && !/target_location/.test(c)), `${path}: goal cancelled at the end`);
        assert.ok(!w.log.calls.includes('docking'), `${path}: no docking`);
        assert.equal(w.log.order.filter(o => /^loading:/.test(o)).pop(), 'loading:false', `${path}: spinner down`);
        assert.equal(state.homeFailed, true, `${path}: kept in the server state (a reload resumes it)`);
        await waitFor(() => says(w) >= 2);
        assert.ok(says(w) >= 2, `${path}: the robot repeats the procedure`);
        assert.ok(w.log.launches.filter(c => c.includes('ego_speech')).every(c => !c.includes("'")), 'no single quote');
        tap(true);   // the operator proceeds
        await new Promise(r => setTimeout(r, 30));
        const n = says(w);
        await new Promise(r => setTimeout(r, 50));
        assert.equal(says(w), n, `${path}: the repetition stops when the operator taps`);
        assert.equal(state.homeFailed, false);
        assert.equal(state.pipelineState, 3);
    }
    // The emergency ends it (popup closed by the press, repetition stops); the TTS node down: launched once.
    t = 0; polls = 0;
    let w;
    const present = new Set([STT]);
    const state = { pipelineState: 3, startMode: 'full' };
    w = await loadWorkflow({ present, globals: { Date: FakeDate }, onLaunch: relaunching(present), battery: { getPowerAlert: () => false },
        api: api({ showSyncedPopup: (_ws, p) => { w.log.popups.push(p.title); return p.title === 'Non riesco a tornare in base' ? new Promise(() => {}) : Promise.resolve(true); } }) });
    await w.wf.robotHomeClick(ws, state, R);
    await waitFor(() => says(w) >= 1);
    assert.equal(w.log.launches.filter(c => /launch_tts/.test(c)).length, 1, 'TTS down: launched once for the message');
    await w.wf.emergencyButtonPressed(ws, state, R);
    await new Promise(r => setTimeout(r, 30));
    const n = says(w);
    await new Promise(r => setTimeout(r, 50));
    assert.equal(says(w), n, 'the repetition stops on the emergency');
    assert.equal(state.homeFailed, false);
    // power_alert seen by the repetition itself (no monitor on this page): stops too.
    t = 0; polls = 0;
    const b = { alert: false };
    const st2 = { pipelineState: 3, startMode: 'full' };
    w = await loadWorkflow({ present: new Set([TTS, STT]), globals: { Date: FakeDate }, battery: { getPowerAlert: () => b.alert },
        api: api({ showSyncedPopup: (_ws, p) => { w.log.popups.push(p.title); return p.title === 'Non riesco a tornare in base' ? new Promise(() => {}) : Promise.resolve(true); } }) });
    await w.wf.robotHomeClick(ws, st2, R);
    await waitFor(() => says(w) >= 1);
    b.alert = true;
    await new Promise(r => setTimeout(r, 30));
    const n2 = says(w);
    await new Promise(r => setTimeout(r, 50));
    assert.equal(says(w), n2, 'power_alert stops the repetition');
    assert.equal(st2.homeFailed, false);
    // Emergency during the drive: the wait ends at once, no procedure, no docking.
    t = 0; polls = 0;
    const st3 = { pipelineState: 3, startMode: 'full' };
    w = await loadWorkflow({ present: new Set(), globals: { Date: FakeDate },
        api: { targetReachedCheck: async () => { t += 2000; if (++polls === 3) await w.wf.emergencyButtonPressed(ws, st3, R); return polls > 2000; } } });
    assert.equal(await w.wf.robotHomeClick(ws, st3, R), false);
    assert.ok(polls <= 4, `emergency ends the wait (${polls} polls)`);
    assert.ok(!w.log.popups.includes('Non riesco a tornare in base') && !w.log.calls.includes('docking'));
    assert.equal(st3.pipelineState, 6);
}

// P0-5 (audit 2026-12-03): Avvia first ends the launches still waiting for a master, on the base and the vision PC,
// before roscore; the end-of-charge restart reloads the page only after the CLEANUP was sent.
async function testAvviaKillsWaitingLaunches() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    for (const mode of ['full', 'static']) {
        let w;
        w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), globals: {
            fetch: async (url, o) => { const c = o && o.body ? JSON.parse(o.body).command : '';
                if (/oslaunch --wait/.test(c)) w.log.order.push(`base_kill ${c}`);
                return { ok: true, json: async () => ({ output: 'waiting_launches_killed=1' }) }; } } });
        assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'a', mode), true, mode);
        const o = w.log.order.map(x => String(x));
        const baseKill = o.findIndex(x => x.startsWith('base_kill base && '));
        const visionKill = o.findIndex(x => x.startsWith('local && ') && x.includes(w.wf.KILL_WAITING_LAUNCHES));
        const roscore = o.findIndex(x => /launch_roscore/.test(x));
        assert.ok(baseKill >= 0 && visionKill >= 0, `${mode}: both PCs`);
        assert.ok(baseKill < roscore && visionKill < roscore, `${mode}: before roscore (${baseKill}, ${visionKill}, ${roscore})`);
        assert.ok(w.log.events.some(e => e.stage === 'kill_waiting_launches' && /base waiting_launches_killed=1/.test(e.detail)), `${mode}: logged`);
    }
}

async function testEndChargeCleanupBeforeReload() {
    let w;
    w = await loadWorkflow({ present: new Set(), globals: { window: { location: { reload: () => w.log.order.push('reload') } } } });
    await w.wf.endChargeProcedures({ send() {} }, { pipelineState: 5 });
    await new Promise(r => setTimeout(r, 50));
    const o = w.log.order;
    assert.ok(o.indexOf('cleanup') >= 0 && o.indexOf('cleanup') < o.indexOf('reload'), `CLEANUP before the reload (${o.indexOf('cleanup')}, ${o.indexOf('reload')})`);
}

// P0-5, the kill command under real processes (bash, pgrep, ps on Linux): a waiting launch, its wrapper and an
// autonomy waitThen loop die; a launch with a live node child (argument __name:=) and that node stay. Master up:
// nothing is killed.
async function testKillWaitingLaunchesShell() {
    const fs = require('node:fs'), os = require('node:os'), path = require('node:path');
    const { spawn, execSync } = require('node:child_process');
    const { KILL_WAITING_LAUNCHES: cmd } = (await loadWorkflow({ present: new Set() })).wf;
    assert.ok(!cmd.includes("'"), 'no single quote (bash -c)');
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'killwait-'));
    const alive = pid => { try { process.kill(pid, 0); return true; } catch (e) { return false; } };
    const start = (script) => { const c = spawn('bash', ['-c', script], { detached: true, stdio: 'ignore' }); c.unref(); return c.pid; };
    const pids = [];
    // The master is judged by a TCP connect to ROS_MASTER_URI (review defect 2): a listening port = up, a closed
    // port = refused (no master), an address that never answers = unknown (hung master or network).
    const net = require('node:net');
    const master = net.createServer().listen(0, '127.0.0.1');
    await new Promise(r => master.once('listening', r));
    const closed = await new Promise(r => { const t = net.createServer().listen(0, '127.0.0.1', () => { const p = t.address().port; t.close(() => r(p)); }); });
    const URI = { up: `http://127.0.0.1:${master.address().port}`, refused: `http://127.0.0.1:${closed}/`, hung: 'http://10.255.255.1:11311' };
    // rosnode always fails here: the old check (timeout 3 rosnode list) would read every case as "no master".
    fs.writeFileSync(path.join(dir, 'rosnode'), '#!/bin/sh\nexit 1\n', { mode: 0o755 });
    const run = (uri) => execSync(`bash -c '${cmd}'`, { env: { ...process.env, ROS_MASTER_URI: uri, COLUMNS: '80', PATH: `${dir}:${process.env.PATH}` } }).toString().trim();
    try {
        // roslaunch waiting for a master: one process, no child (exec -a sets its command line).
        const waiting = start('exec -a "python3 /opt/ros/noetic/bin/roslaunch --wait alterego_robot imu.launch" sleep 300');
        // A wrapper like toLaunchLog: bash -c "... roslaunch --wait ..." with the waiting roslaunch as its child.
        const wrapper = start('bash -c "exec -a \\"python3 roslaunch --wait alterego_text2speech x.launch\\" sleep 300"; true # roslaunch --wait wrapper');
        // waitThen (autonomy): a loop that has not launched yet; its children are sleep / rostopic.
        const waitThen = start('for i in $(seq 120); do sleep 1; done; echo roslaunch --wait adriano_autonomy autonomy.launch');
        // A running launch: its node child carries __name:= (sh -c keeps its own command line with "; true"), after
        // more than 200 characters, as real node lines do (review 2026-12-03: ps -o args= cut it at COLUMNS=80).
        const longPath = '/home/alterego-base/catkin_ws/devel/lib/alterego_robot/' + 'x'.repeat(200) + '/wheels_controller_node';
        const running = start(`sh -c "sleep 300; true" ${longPath} __name:=wheels_controller & sleep 300; true # roslaunch --wait alterego_robot wheels.launch`);
        pids.push(waiting, wrapper, waitThen, running);
        await new Promise(r => setTimeout(r, 400));
        const node = Number(execSync(`pgrep -f "__name:=wheels_controller"`).toString().trim().split('\n')[0]);
        assert.ok(alive(node), 'fake node runs');
        pids.push(node);
        assert.equal(run(URI.up), 'waiting_launches=master_up', 'master up: nothing');
        assert.equal(run(URI.hung), 'waiting_launches=master_unknown', 'master not answering: unknown, nothing killed');
        assert.equal(run(''), 'waiting_launches=master_unknown', 'no ROS_MASTER_URI: unknown, nothing killed');
        await new Promise(r => setTimeout(r, 200));
        assert.ok([waiting, wrapper, waitThen, running, node].every(alive), 'master up or unknown: every process alive');
        const out = run(URI.refused);
        assert.match(out, /^waiting_launches_killed=\d+$/, out);
        await new Promise(r => setTimeout(r, 500));
        assert.ok(!alive(waiting), 'waiting roslaunch killed');
        assert.ok(!alive(waitThen), 'waitThen loop killed');
        assert.ok(!alive(wrapper), 'wrapper of a waiting launch ended');
        assert.ok(alive(running), 'running launch kept');
        assert.ok(alive(node), 'its node kept');
    } finally {
        for (const p of pids) { try { process.kill(-p, 'SIGKILL'); } catch (e) { /* gone */ } try { process.kill(p, 'SIGKILL'); } catch (e) { /* gone */ } }
        try { execSync('pkill -KILL -f "__name:=wheels_controller"; true'); } catch (e) { /* none */ }
        master.close();
    }
}

// P0-8: no end-of-charge auto restart: need_for_charge going back to false while DOCKED starts nothing.
async function testEndOfChargeRestartDisabled() {
    const intervals = [];
    const b = { timer: false, edge: false, need: false };
    const states = [];
    const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
    const w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`]),
        battery: { timerIsSet: () => b.timer, getState: () => 5, checkNeedChargeTrigger: () => { const e = b.edge; b.edge = false; return e; },
            getNeedCharge: () => b.need, getShouldAutoRestart: () => true, checkPowerAlertTrigger: () => false, getPowerAlert: () => false },
        globals: { setInterval: fn => { intervals.push(fn); return intervals.length; }, window: { location: { reload: () => states.push('reload') } } } });
    const state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'a', 'static'), true);
    assert.ok(intervals.length >= 1, 'power monitor running');
    state.pipelineState = 5; states.length = 0;
    b.timer = true; b.edge = true; b.need = false;   // need_for_charge true -> false while DOCKED
    await intervals[intervals.length - 1]();
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!states.includes(-1) && !states.includes('reload'), `no RESTART_AUTO, no reload (${states})`);
    assert.ok(!has(w.log.commands, /^cleanup$/), 'no CLEANUP');
}

// P0-1 / P0-2 (audit 2026-12-03). The power monitor acts on LEVELS: after a page reload (monitor started by main.js)
// and when WORK_MODE begins with need_for_charge already true, the low-battery home runs (once); an emergency that
// is already on after a reload in WORK_MODE / PAUSED stops the robot (once). One monitor per page.
async function testPowerMonitorLevels() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const mk = (b, extra = {}) => {
        const intervals = [], cleared = [];
        return { intervals, cleared, opts: { present: new Set([TTS, STT, '/rosout', ...NAV]), ...extra,
            battery: { timerIsSet: () => b.timer, getState: () => 0, checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false,
                getNeedCharge: () => b.need, getPowerAlert: () => b.alert, getStale: () => !!b.stale },
            globals: { setInterval: fn => { intervals.push(fn); return intervals.length; }, clearInterval: id => cleared.push(id) } } };
    };
    const docks = w => w.log.commands.filter(c => /target_location.*DOCK_STATION/.test(c)).length;
    const tick = async (m) => { await m.intervals[m.intervals.length - 1](); await new Promise(r => setTimeout(r, 30)); };
    const ws = { send() {} };

    // 1. need_for_charge turns true in WORK_MODE with no change ever seen by the monitor: home, once.
    //    (A Start with need_for_charge already true is refused: owner decision A, testLowBatteryRefusesStart.)
    let b = { timer: true, need: false, alert: false };
    let m = mk(b);
    let w = await loadWorkflow(m.opts);
    let state = { pipelineState: 0 };
    assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'a'), true);
    assert.equal(state.pipelineState, 3);
    b.need = true;
    await tick(m);
    assert.equal(docks(w), 1, 'low-battery home at WORK_MODE (level, not change)');
    await tick(m); await tick(m);
    assert.equal(docks(w), 1, 'once');

    // 2. Page reload in PAUSED with need true: the monitor starts (main.js -> ensurePowerMonitor), nothing in PAUSED;
    //    Riprendi -> WORK_MODE -> home. A second ensure does not start a second monitor.
    b = { timer: true, need: true, alert: false };
    m = mk(b, { onLaunch: c => { if (/launch_tts/.test(c)) w.log.order.push('tts'); } });
    w = await loadWorkflow(m.opts);
    state = { pipelineState: 4, startMode: 'full' };
    assert.equal(w.wf.ensurePowerMonitor(ws, state, R), true, 'monitor started after the reload');
    assert.equal(w.wf.ensurePowerMonitor(ws, state, R), false, 'never two monitors');
    assert.equal(m.intervals.length, 1);
    await tick(m);
    assert.equal(docks(w), 0, 'PAUSED: no home');
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true);
    await tick(m);
    assert.equal(docks(w), 1, 'Riprendi with need_for_charge: home');

    // 3. Reload in WORK_MODE while the emergency is on (its change happened before the reload): stop, once.
    // Round 5 (item 1): ACTIVATE_ROBOT after a reload is left alone: this page never ran the start's power-on check,
    // and Avvia with the button pressed is a designed case (testAvviaWithEmergencyPressed).
    for (const [from, expect] of [[1, 1], [2, 6], [3, 6], [4, 6], [5, 5], [0, 0]]) {
        b = { timer: true, need: false, alert: true };
        m = mk(b);
        w = await loadWorkflow(m.opts);
        state = { pipelineState: from, startMode: 'full' };
        w.wf.ensurePowerMonitor(ws, state, R);
        await tick(m);
        assert.equal(state.pipelineState, expect, `emergency on after a reload in state ${from}`);
        assert.equal(w.log.events.filter(e => e.event === 'emergency.level').length, expect === 6 ? 1 : 0);
        await tick(m);
        assert.ok(w.log.events.filter(e => e.event === 'emergency.level').length <= 1, 'once');
    }
    // 3b. Review defect 3: the emergency is pressed during a read outage (timer cleared, baselines reset, so no
    //     change is seen when readings resume): the level is checked again on the first new reading.
    b = { timer: true, need: false, alert: false };
    m = mk(b);
    w = await loadWorkflow(m.opts);
    state = { pipelineState: 3, startMode: 'full' };
    w.wf.ensurePowerMonitor(ws, state, R);
    await tick(m);
    b.timer = false;
    await tick(m);
    b.alert = true;
    await tick(m);
    b.timer = true;
    await tick(m);
    assert.equal(state.pipelineState, 6, 'emergency pressed during the outage: acted on when readings resume');
    // 3c. Review defect 7: battery file older than 30 s -> the level rules wait for a fresh reading.
    b = { timer: true, need: true, alert: true, stale: true };
    m = mk(b);
    w = await loadWorkflow(m.opts);
    state = { pipelineState: 3, startMode: 'full' };
    w.wf.ensurePowerMonitor(ws, state, R);
    await tick(m); await tick(m);
    assert.equal(state.pipelineState, 3, 'stale reading: no emergency from the level');
    assert.equal(docks(w), 0, 'stale reading: no low-battery home from the level');
    b.alert = false; b.stale = false;
    await tick(m);
    assert.equal(docks(w), 1, 'fresh reading: low-battery home');
    b = { timer: true, need: false, alert: true, stale: true };
    m = mk(b);
    w = await loadWorkflow(m.opts);
    state = { pipelineState: 3, startMode: 'full' };
    w.wf.ensurePowerMonitor(ws, state, R);
    await tick(m);
    b.stale = false;
    await tick(m);
    assert.equal(state.pipelineState, 6, 'fresh reading: the pending emergency level check runs');

    // 4. Home already running (operator's button) when need_for_charge comes: no second home.
    b = { timer: true, need: false, alert: false };
    let release;
    m = mk(b);
    w = await loadWorkflow({ ...m.opts, api: { targetReachedCheck: () => new Promise(r => { release = r; }) } });
    state = { pipelineState: 3, startMode: 'full' };
    w.wf.ensurePowerMonitor(ws, state, R);
    const home = w.wf.robotHomeClick(ws, state, R);
    await waitFor(() => !!release);
    b.need = true;
    await tick(m);
    assert.equal(docks(w), 1, 'no second home during a home');
    release(true);
    await home;
}

// P0-1: the page fills its battery monitor from the server's readings (power in the page state).
async function testApplyPowerStatus() {
    const { BatteryMonitor } = await loadModule('batterymonitor.js', {}, { clearInterval() {} });
    const bm = new BatteryMonitor();
    const sent = [];
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: bm },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'base' }, LAUNCH_COMMANDS: { BATTERY_MONITOR: { RESTART: 'restart_battery' } } },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, { fetch: async (url, o) => { sent.push(JSON.parse(o.body).command); return { ok: true }; }, clearInterval() {} });
    const p = { ok: true, level: 40, needForCharge: true, powerAlert: false, isCharging: false, isDocked: false, fileAgeS: 1, stale: false };
    assert.equal(api.applyPowerStatus(p, R), true);
    assert.equal(bm.timerIsSet(), true, 'a reading has arrived');
    assert.equal(bm.getNeedCharge(), true);
    assert.equal(bm.getBatteryLevel(), 40);
    for (let i = 0; i < 3; i++) api.applyPowerStatus({ ok: false, error: 'ETIMEDOUT' }, R);
    assert.equal(bm.timerIsSet(), false, '3 failed readings: no decisions on old values');
    api.applyPowerStatus(p, R);
    assert.equal(bm.timerIsSet(), true, 'the next good reading resumes');
    // Review defect 7: a stale file (older than 30 s): kept for the monitor and shown with its age.
    const shown = [];
    const api2 = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: bm },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '', ROS_COMMANDS: {}, LAUNCH_COMMANDS: { BATTERY_MONITOR: {} } },
        './utils.js': { updateBatteryGraphics: (...a) => shown.push(a[4]) },
        './startupLog.js': { logStartupEvent() {} }
    }, { fetch: async () => ({ ok: true }), clearInterval() {} });
    api2.applyPowerStatus({ ...p, readAt: 1, fileAgeS: 45, stale: true }, R);
    assert.equal(bm.getStale(), true, 'stale kept for the monitor');
    api2.applyPowerStatus({ ...p, readAt: 2, fileAgeS: 2, stale: false }, R);
    assert.equal(bm.getStale(), false);
    assert.deepEqual(shown, [45, null], 'the age is shown only while stale');
    for (let i = 0; i < 51; i++) api.applyPowerStatus(p, R);
    assert.ok(sent.some(c => /restart_battery/.test(c)), 'stuck level: the page restarts the battery script as before');
}

// P0-6 follow-up: while the tour start still waits for the autonomy node (up to 180 s), Torna in base, a Navigazione
// target or need_for_charge must cancel it: no "tour failed" fallback drive to Mostra1 in the middle of a Home.
async function testFallbackNotDuringHome() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    const drive = log => log.commands.filter(c => /target_location std_msgs\/String "data: '.TARGET_LOC'"/.test(c)).length;
    for (const how of ['home', 'need_charge']) {
        let release, arrive, b = { need: false }, w;
        w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), autonomy: true,
            battery: { getNeedCharge: () => b.need },
            api: { targetReachedCheck: () => new Promise(r => { arrive = r; }),   // the Home drive is still under way
                waitForNodes: async (nodes) => {
                if (nodes.includes('/adriano_autonomy')) { await new Promise(r => { release = r; }); return { ready: false, missing: nodes }; }
                return { ready: true, missing: [] }; } } });
        const state = { pipelineState: 0 };
        const ws = { send() {} };
        assert.equal(await w.wf.robotPowerOnClick(ws, state, R, 'a'), true);
        await waitFor(() => !!release);
        let home;
        if (how === 'home') home = w.wf.robotHomeClick(ws, state, R);
        else b.need = true;
        await new Promise(r => setTimeout(r, 20));
        release();   // the node never came: the wait ends with "not ready"
        await new Promise(r => setTimeout(r, 50));
        assert.equal(drive(w.log), 0, `${how}: no fallback drive to Mostra1`);
        assert.ok(!w.log.popups.includes('Il tour non è partito'), `${how}: no "tour did not start" popup`);
        if (home) { await waitFor(() => !!arrive); arrive(true); await home; }
    }
}

// P0-1 follow-up: the server re-sends the same power reading inside every full state broadcast; one reading is applied once.
async function testPowerReadingAppliedOnce() {
    const { BatteryMonitor } = await loadModule('batterymonitor.js', {}, { clearInterval() {} });
    const bm = new BatteryMonitor();
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: bm },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'base' }, LAUNCH_COMMANDS: { BATTERY_MONITOR: { RESTART: 'restart_battery' } } },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, { fetch: async () => ({ ok: true }), clearInterval() {} });
    api.applyPowerStatus({ ok: true, level: 40, needForCharge: false, powerAlert: false, isCharging: false, isDocked: false, readAt: 't1' }, R);
    const bad = { ok: false, error: 'ETIMEDOUT', readAt: 't2' };
    for (let i = 0; i < 3; i++) api.applyPowerStatus(bad, R);
    assert.equal(bm.timerIsSet(), true, 'one failed reading sent 3 times counts once');
}

// Owner decision A (2026-12-03): need_for_charge true at Avvia -> refused, nothing started, one popup only.
async function testLowBatteryRefusesStart() {
    const NAV = [`/${R}/move_base`, `/${R}/navigation`];
    for (const mode of ['full', 'static', 'balance']) {
        const w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), battery: { timerIsSet: () => true, getNeedCharge: () => true } });
        const sent = [];
        const state = { pipelineState: 0, isPowered: true };
        const r = await w.wf.robotPowerOnClick({ send: m => sent.push(JSON.parse(m)) }, state, R, 'a', mode);
        assert.equal(w.log.commands.length + w.log.launches.length, 0, `${mode}: nothing started (no roscore, no launch)`);
        assert.equal(r, null, `${mode}: refused (null)`);
        assert.deepEqual(w.log.popups, ['Batteria scarica']);
        assert.equal(state.pipelineState, 0);
        assert.equal(state.isPowered, true, 'isPowered unchanged (review round 4, item 8)');
        assert.ok(w.log.events.some(e => e.event === 'startup.refused' && e.stage === 'battery'));
    }
    // Start Tour from Settings: refused the same way.
    let w = await loadWorkflow({ present: new Set(), battery: { timerIsSet: () => true, getNeedCharge: () => true } });
    assert.equal(await w.wf.startTour({ send() {} }, { pipelineState: 0 }, R, 'b'), null);
    // No reading yet: the start runs as before (it waits for the reading later).
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', ...NAV]), battery: { timerIsSet: () => false, getNeedCharge: () => true } });
    assert.equal(await w.wf.robotPowerOnClick({ send() {} }, { pipelineState: 0 }, R, 'c'), true);
    // Review round 4 (item 8): the Avvia button checks the battery first: in INIT and in DOCKED no confirmation ("si
    // sposterà indietro"), no endChargeProcedures, no start, isPowered unchanged, no "Avvio non completato".
    for (const st of [0, 5]) {
        const popups = [], calls = [], sent = [];
        const handler = await loadModule('handlerButtonClick/handleMainButtonClick.js', {
            '../api.js': { isBaseReady: async () => true, showSyncedPopup: async (_ws, p) => { popups.push(p.title); return true; } },
            '../constants.js': { STATE: { INIT: 0, DOCKED: 5, RECOVERY_FROM_EMERGENCY: 6, WORK_MODE: 3, PAUSED: 4 } },
            '../utils.js': { updateUI() {} },
            '../workflow.js': { robotPowerOnClick: async () => { calls.push('start'); return null; }, pauseProcedures() {}, restartFromPauseProcedures() {},
                endChargeProcedures() { calls.push('endCharge'); }, startTour() {},
                lowBatteryRefusal: async () => { popups.push('Batteria scarica'); return true; }, setPoweredOff(_ws, st) { st.isPowered = false; } },
            '../startupLog.js': { logStartupEvent() {}, newStartupAttemptId: () => 't' }
        }, { document: { getElementById: () => ({ disabled: false }) } });
        const state = { pipelineState: st, isPowered: st === 5 };
        await handler.handleMainButtonClick({ send: m => sent.push(m) }, state, R);
        assert.deepEqual(popups, ['Batteria scarica'], `state ${st}: only the battery popup`);
        assert.deepEqual(calls, [], `state ${st}: no endChargeProcedures, no start`);
        assert.equal(state.isPowered, st === 5, `state ${st}: isPowered unchanged`);
        assert.ok(!sent.some(m => /isPowered/.test(m)), `state ${st}: no isPowered sent`);
    }
    // The Settings start modes (static, balance, tour from INIT): refused before isPowered:true.
    for (const mode of ['static', 'balance', 'tour']) {
        const popups = [], calls = [], sent = [];
        const handler = await loadModule('handlerButtonClick/handleMainButtonClick.js', {
            '../api.js': { isBaseReady: async () => true, showSyncedPopup: async (_ws, p) => { popups.push(p.title); return true; } },
            '../constants.js': { STATE: { INIT: 0, DOCKED: 5, RECOVERY_FROM_EMERGENCY: 6, WORK_MODE: 3, PAUSED: 4 } },
            '../utils.js': { updateUI() {} },
            '../workflow.js': { robotPowerOnClick: async () => { calls.push('start'); return null; }, pauseProcedures() {}, restartFromPauseProcedures() {},
                endChargeProcedures() {}, startTour: async () => { calls.push('tour'); return null; },
                lowBatteryRefusal: async () => { popups.push('Batteria scarica'); return true; }, setPoweredOff(_ws, st) { st.isPowered = false; } },
            '../startupLog.js': { logStartupEvent() {}, newStartupAttemptId: () => 't' }
        }, { document: { getElementById: () => ({ disabled: false }) } });
        const state = { pipelineState: 0, isPowered: false };
        await handler.handleStartMode({ send: m => sent.push(m) }, state, R, mode);
        assert.deepEqual([popups, calls, state.isPowered], [['Batteria scarica'], [], false], `${mode}: refused before anything`);
        assert.ok(!sent.some(m => /isPowered/.test(m)), `${mode}: no isPowered sent`);
    }
    // restartAuto: refused before its "si sposterà indietro" popup, no isPowered:true.
    const sent = [];
    w = await loadWorkflow({ present: new Set(), battery: { timerIsSet: () => true, getNeedCharge: () => true } });
    const rs = { pipelineState: 0, isPowered: false };
    await w.wf.restartAuto({ send: m => sent.push(m) }, rs, R);
    assert.deepEqual(w.log.popups, ['Batteria scarica'], 'restartAuto: only the battery popup');
    assert.equal(rs.isPowered, false);
    assert.ok(!sent.some(m => /isPowered/.test(m)), 'restartAuto: no isPowered sent');
}

// Review defect 5: only the kiosk page (served on localhost / 127.0.0.1) runs the power monitor and acts; a page
// opened from another machine only displays. Also the failed-home speech: only the kiosk speaks.
async function testOnlyKioskActs() {
    const ws = { send() {} };
    // The kiosk: localhost / 127.0.0.1 (any port), or port 80 (no port: main.js then uses ws://localhost:3000).
    for (const [host, port, acts] of [['localhost', '3000', true], ['127.0.0.1', '', true], ['192.168.88.111', '', true],
        ['192.168.88.111', '3000', false], ['adriano.local', '3001', false]]) {
        const intervals = [];
        const w = await loadWorkflow({ present: new Set([TTS, STT]),
            battery: { timerIsSet: () => true, getNeedCharge: () => true, getPowerAlert: () => true, checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false },
            globals: { location: { hostname: host, port }, setInterval: fn => { intervals.push(fn); return intervals.length; }, clearInterval() {} } });
        const state = { pipelineState: 3, startMode: 'full' };
        assert.equal(w.wf.ensurePowerMonitor(ws, state, R), acts, `${host}: monitor`);
        for (const f of intervals) await f();
        await new Promise(r => setTimeout(r, 30));
        assert.equal(state.pipelineState, acts ? 6 : 3, `${host}: ${acts ? 'acts on' : 'only displays'} the emergency`);
    }
    // A Home started on a display-only page stops sending commands once the kiosk reports the emergency.
    {
        let release;
        const w = await loadWorkflow({ present: new Set([TTS, STT]), globals: { location: { hostname: '192.168.88.111', port: '3000' } },
            api: { targetReachedCheck: () => new Promise(r => { release = r; }) } });
        const state = { pipelineState: 3, startMode: 'full' };
        const home = w.wf.robotHomeClick(ws, state, R);
        await waitFor(() => !!release);
        w.wf.noteEmergencyElsewhere();
        release(true);
        assert.equal(await home, false, 'remote page: Home ends after the kiosk saw the emergency');
        assert.ok(!w.log.calls.includes('docking'), 'remote page: no docking');
    }
    for (const [host, acts] of [['localhost', true], ['192.168.88.111', false]]) {
        const port = acts ? '' : '3000';
        // A failed drive home seen from another screen (homeFailed set): only the kiosk speaks.
        const w2 = await loadWorkflow({ present: new Set([TTS, STT]), battery: { getPowerAlert: () => false }, globals: { location: { hostname: host, port } } });
        const st = { pipelineState: 3, homeFailed: true };
        assert.equal(w2.wf.resumeHomeFailed(ws, st, R, false), acts, `${host}: resume`);
        await new Promise(r => setTimeout(r, 30));
        assert.equal(w2.log.launches.some(c => /ego_speech/.test(c)), acts, `${host}: speech`);
        st.homeFailed = false;   // cleared on another screen: the repetition stops
        await new Promise(r => setTimeout(r, 30));
        const n = w2.log.launches.length;
        await new Promise(r => setTimeout(r, 50));
        assert.equal(w2.log.launches.length, n, `${host}: stops when cleared elsewhere`);
    }
}

// Review defect 6: after a server restart main.js opens a new WebSocket; the monitor and the procedures must write
// to it, not to the socket they started with.
async function testWritesFollowTheNewSocket() {
    const src = require('node:fs').readFileSync(require('node:path').join(__dirname, '../src/js/main.js'), 'utf8');
    for (const call of ['ensurePowerMonitor', 'resumeHomeFailed', 'handleMainButtonClick', 'handleSecondButtonClick', 'restartAuto'])
        for (const m of src.matchAll(new RegExp(`${call}\\((\\w+)`, 'g'))) assert.equal(m[1], 'liveWs', `main.js passes the live socket to ${call}`);
    assert.ok(/getWs: \(\) => liveWs/.test(src), 'settings panel gets the live socket');
    // Review defect 5 follow-up: a display-only page counts an emergency on the change to RECOVERY only.
    if (/noteEmergencyElsewhere/.test(src)) assert.ok(/!wasEmergency && !isKioskPage\(\)\) noteEmergencyElsewhere/.test(src), 'edge, not level');
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '', ROS_COMMANDS: {}, LAUNCH_COMMANDS: {} },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, { WebSocket: { OPEN: 1, CLOSED: 3 } });
    const old = { readyState: 3, sent: [], send(m) { this.sent.push(m); } };
    const fresh = { readyState: 1, sent: [], send(m) { this.sent.push(m); } };
    let cur = old;
    const live = api.liveSocket(() => cur);
    live.send('a');
    assert.equal(live.readyState, 3);
    cur = fresh;   // the server restarted, main.js reconnected
    live.send('b');
    assert.deepEqual([old.sent, fresh.sent], [[], ['b']]);
    assert.equal(live.readyState, 1);
}

// Review defect 10: the low-battery home refused as "busy" (a Riprendi / Pausa / Home check was running) must be
// tried again by the monitor; it was marked handled and never ran that WORK_MODE period.
async function testLowBatteryHomeRetriedAfterBusy() {
    const intervals = [];
    let release, checks = 0;
    const b = { need: false };
    const w = await loadWorkflow({ present: new Set([TTS, STT]),
        battery: { timerIsSet: () => true, getNeedCharge: () => b.need, getPowerAlert: () => false, checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false },
        api: { isRosMasterUp: () => ++checks === 1 ? new Promise(r => { release = r; }) : Promise.resolve(true), targetReachedCheck: async () => true },
        globals: { setInterval: fn => { intervals.push(fn); return 1; }, clearInterval() {} } });
    const ws = { send() {} };
    const state = { pipelineState: 3, startMode: 'full' };
    w.wf.ensurePowerMonitor(ws, state, R);
    const pause = w.wf.pauseProcedures(ws, state, R);   // its master check is still running
    await waitFor(() => !!release);
    b.need = true;
    await intervals[0]();                                  // low-battery home -> busy
    assert.ok(w.log.events.some(e => e.event === 'home.busy'), 'refused as busy');
    release(true); await pause;
    state.pipelineState = 3;
    await intervals[0]();
    await new Promise(r => setTimeout(r, 30));
    assert.ok(w.log.commands.some(c => /target_location.*DOCK_STATION/.test(c)), 'the monitor tries the home again');
}

// Owner 2026-12-03 (decision D): maintenance mode. Its special settings come from MAINTENANCE_OVERRIDES in
// settings.js (getSetting); the first one: no automatic power-off at the dock. The banner follows the state.
async function testMaintenanceMode() {
    // The real settings.js: the override applies only while maintenanceMode is on.
    let served = { autoShutdownOnDock: true, maintenanceMode: true };
    const st = await loadModule('settings.js', {}, { fetch: async () => ({ ok: true, json: async () => served }) });
    await st.loadSettings();
    assert.equal(st.getSetting('autoShutdownOnDock'), false, 'maintenance: auto power-off off');
    assert.equal(st.getSetting('headMotion'), undefined, 'keys without an override: as served');
    served = { autoShutdownOnDock: true, maintenanceMode: false };
    await st.loadSettings();
    assert.equal(st.getSetting('autoShutdownOnDock'), true, 'no maintenance: as set');
    // Docking at low battery in maintenance: no power-off, logged with reason=maintenance.
    const { wf, log } = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: false, maintenanceMode: true },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 12, getReadingAgeMs: () => 800, getIsDocked: () => true } });
    assert.equal(await wf.dockingProcedures({ send() {} }, { pipelineState: 3 }, 0.0, R), true);
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!log.events.some(e => e.event === 'shutdown.begin'), 'maintenance: no power-off');
    assert.match(log.events.find(e => e.event === 'shutdown.auto_skipped').detail, /^reason=maintenance level=12 /);
    // The banner (main screen and Settings panel) from the state.
    const banners = [{ hidden: true }, { hidden: true }];
    const el = new Proxy({}, { get: (o, k) => k === 'style' ? {} : k === 'classList' ? { toggle() {}, add() {}, remove() {} } :
        k === 'querySelector' ? () => el : k in o ? o[k] : (typeof k === 'string' && /^(add|remove)/.test(k) ? () => {} : undefined), set: (o, k, v) => { o[k] = v; return true; } });
    const utils = await loadModule('utils.js', {
        './api.js': { sendLocalCommand() {} },
        './batterymonitor.js': { batteryMonitor: { getPowerAlert: () => false } },
        './constants.js': { STATE: { INIT: 0, WORK_MODE: 3, PAUSED: 4, DOCKED: 5 }, UI_STATES: new Proxy({}, { get: () => ({ color: '', text: '' }) }) },
        './activity.js': { setRobotState() {} }
    }, { document: { getElementById: () => el, querySelector: () => el, querySelectorAll: sel => sel === '.mm-banner' ? banners : [] } });
    try { utils.updateUI({ pipelineState: 3, maintenanceMode: true }); } catch (e) { /* other elements of the page */ }
    assert.deepEqual(banners.map(b => b.hidden), [false, false], 'maintenance on: banners shown');
    try { utils.updateUI({ pipelineState: 3, maintenanceMode: false }); } catch (e) { /* idem */ }
    assert.deepEqual(banners.map(b => b.hidden), [true, true], 'maintenance off: banners hidden');
}

// Review 2026-12-03 (blocker, defect 9): the automatic power-off at the dock acts only on a fresh real reading under
// 20 %, re-checks after its 15 s wait, and does not write DOCKED over the INIT of the power-off.
async function testAutoPowerOffNeedsFreshReading() {
    const dock = async (battery, settings = { autoShutdownOnDock: true }, during) => {
        const states = [];
        const w = await loadWorkflow({ present: new Set(), settings, battery: { getReadingAgeMs: () => 800, getIsDocked: () => true, ...battery },
            globals: during ? { setTimeout: (fn, ms) => { if (ms === 15000) during(w); return setTimeout(fn, 0); } } : {} });
        const state = { pipelineState: 3 };
        const ws = { send: m => { const d = JSON.parse(m).data; if (d && 'pipelineState' in d) states.push(d.pipelineState); } };
        await w.wf.dockingProcedures(ws, state, 0.0, R);
        await new Promise(r => setTimeout(r, 30));
        return { off: w.log.events.some(e => e.event === 'shutdown.begin'), w, state, states,
            skipped: (w.log.events.filter(e => e.event === 'shutdown.auto_skipped').pop() || {}).detail || '' };
    };
    let r = await dock({ timerIsSet: () => false, getBatteryLevel: () => 0 });
    assert.equal(r.off, false, 'no reading yet (level 0): no power-off');
    assert.match(r.skipped, /^reason=no_fresh_reading/);
    r = await dock({ timerIsSet: () => true, getStale: () => true, getBatteryLevel: () => 15 });
    assert.equal(r.off, false, 'stale 15 %: no power-off');
    r = await dock({ timerIsSet: () => true, getBatteryLevel: () => 0 });
    assert.equal(r.off, false, 'fresh 0 % (file not written yet): no power-off');
    r = await dock({ timerIsSet: () => false, getBatteryLevel: () => 15 });
    assert.equal(r.off, false, 'readings stopped (timer cleared), old 15 %: no power-off');
    r = await dock({ timerIsSet: () => true, getBatteryLevel: () => 15 });
    assert.equal(r.off, true, 'fresh 15 %: power-off');
    assert.equal(r.state.pipelineState, 0, 'ends in INIT');
    assert.ok(!r.states.includes(5), 'no DOCKED written around the power-off');
    // During the 15 s: an emergency, maintenance mode, or another state -> no power-off.
    r = await dock({ timerIsSet: () => true, getBatteryLevel: () => 15 }, undefined, w => w.wf.emergencyButtonPressed({ send() {} }, { pipelineState: 3 }, R));
    assert.equal(r.off, false, 'emergency during the wait');
    r = await dock({ timerIsSet: () => true, getBatteryLevel: () => 15 }, undefined, w => { w.log.cfg.autoShutdownOnDock = false; w.log.cfg.maintenanceMode = true; });
    assert.equal(r.off, false, 'maintenance switched on during the wait');
    assert.match(r.skipped, /reason=maintenance after_wait/);
    const st2 = { pipelineState: 3 };
    const w3 = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: true },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 15, getReadingAgeMs: () => 1, getIsDocked: () => true },
        globals: { setTimeout: (fn, ms) => { if (ms === 15000) st2.pipelineState = 4; return setTimeout(fn, 0); } } });
    await w3.wf.dockingProcedures({ send() {} }, st2, 0.0, R);
    await new Promise(r2 => setTimeout(r2, 30));
    assert.ok(!w3.log.events.some(e => e.event === 'shutdown.begin'), 'state changed during the wait: no power-off');
    // Review round 5 (item 4): during the 15 s the reading goes stale, the readings stop, or the level is back to 20 %+.
    for (const [name, change] of [['stale', b => { b.stale = true; }], ['no readings', b => { b.timer = false; }], ['level 25 %', b => { b.level = 25; }]]) {
        const b = { timer: true, stale: false, level: 15 };
        r = await dock({ timerIsSet: () => b.timer, getStale: () => b.stale, getBatteryLevel: () => b.level }, undefined, () => change(b));
        assert.equal(r.off, false, `${name} after the wait: no power-off`);
        assert.match(r.skipped, /reason=no_fresh_low_reading after_wait/);
    }
    // Review round 7 (item 2): the reads fail during the wait (ok:false once or twice: the level stays, stale stays
    // false, the timer stays set): no new reading, no power-off.
    const atDock = Date.now() - 800;
    r = await dock({ timerIsSet: () => true, getBatteryLevel: () => 15, getLastUpdateMs: () => atDock });
    assert.equal(r.off, false, 'failed reads during the wait: no power-off');
    assert.match(r.skipped, /reason=no_fresh_low_reading after_wait/);
    // A new reading 1 s into the wait, then failures for 14 s: too old (5 s at most).
    let t = 1e6;
    const b = { last: t - 800 };
    class FakeDate extends Date { static now() { return t; } }
    const w4 = await loadWorkflow({ present: new Set(), settings: { autoShutdownOnDock: true },
        battery: { timerIsSet: () => true, getBatteryLevel: () => 15, getReadingAgeMs: () => 800, getIsDocked: () => true, getLastUpdateMs: () => b.last },
        globals: { Date: FakeDate, setTimeout: (fn, ms) => { if (ms === 15000) { b.last = t + 1000; t += 15000; } return setTimeout(fn, 0); } } });
    await w4.wf.dockingProcedures({ send() {} }, { pipelineState: 3 }, 0.0, R);
    await new Promise(r2 => setTimeout(r2, 30));
    assert.ok(!w4.log.events.some(e => e.event === 'shutdown.begin'), 'reading 14 s old after the wait: no power-off');
}

// Review round 4 (item 2): a Home the operator cancelled (Pausa, Navigazione go / Interrompi, Spegni) during the drive
// is not retried and does not end in the "Non riesco a tornare in base" procedure.
async function testHomeCancelledNoRetry() {
    const ws = { send() {} };
    const retry = w => w.log.commands.some(c => /move_base\/cancel.*target_location std_msgs\/String "data: .DOCK_STATION"/.test(c));
    for (const how of ['pause', 'navigate', 'interrupt', 'poweroff', 'state']) {
        let t = 0, polls = 0, w;
        class FakeDate extends Date { static now() { return t; } }
        const state = { pipelineState: 3, startMode: 'full' };
        w = await loadWorkflow({ present: new Set([TTS, STT]), globals: { Date: FakeDate }, battery: { getPowerAlert: () => false },
            api: { targetReachedCheck: async () => {
                t += 2000; polls++;
                if (polls === 310) {   // after the first 10 min, during the retry
                    if (how === 'pause') w.wf.pauseProcedures(ws, state, R);
                    if (how === 'navigate') w.wf.navigateTo(ws, state, R, 'Mostra1');
                    if (how === 'interrupt') w.wf.stopNavigation(ws, state, R, 'interrupt');
                    if (how === 'poweroff') w.wf.robotPowerOffClick(ws, state, false);
                    if (how === 'state') state.pipelineState = 4;
                }
                return polls > 2000;
            } } });
        const home = w.wf.robotHomeClick(ws, state, R);
        await Promise.race([home, new Promise(r => setTimeout(r, 3000))]);
        await new Promise(r => setTimeout(r, 30));
        const retries = w.log.commands.filter(c => /move_base\/cancel.*target_location std_msgs\/String "data: .DOCK_STATION"/.test(c)).length;
        assert.ok(retries <= 1 && polls < 320, `${how}: no further wait or retry after the cancel (${polls} polls, ${retries} retries)`);
        assert.ok(!w.log.popups.includes('Non riesco a tornare in base'), `${how}: no failed-home procedure`);
        assert.ok(!state.homeFailed, `${how}: homeFailed not set`);
        assert.ok(!w.log.calls.includes('docking'), `${how}: no docking`);
    }
    // A refused Navigazione target (unknown, or a static start) does not cancel the Home: it docks.
    for (const how of ['unknown', 'static']) {
        let t = 0, polls = 0, w;
        class FakeDate extends Date { static now() { return t; } }
        const state = { pipelineState: 3, startMode: 'full' };
        w = await loadWorkflow({ present: new Set([TTS, STT]), globals: { Date: FakeDate }, battery: { getPowerAlert: () => false },
            api: { targetReachedCheck: async () => {
                t += 2000; polls++;
                if (polls === 3) {
                    if (how === 'unknown') w.wf.navigateTo(ws, state, R, 'Nowhere');
                    else w.wf.navigateTo(ws, { ...state, startMode: 'static' }, R, 'Mostra1');
                }
                return polls >= 5;
            } } });
        await w.wf.robotHomeClick(ws, state, R);
        assert.ok(!w.log.events.some(e => e.event === 'home.drive' && e.outcome === 'cancelled'), `${how} target refused: the Home goes on`);
    }
}

// Review round 4 (item 3): the low-battery drive with the autonomy node "homing": the retry must not send the tour
// "stop" (it ends homing); it cancels move_base and sends DockStation only.
async function testHomingRetryKeepsHoming() {
    let t = 0;
    class FakeDate extends Date { static now() { return t; } }
    const tourOut = { value: tourMsg({ state: 'IDLE', go_home: null }) };
    let w;
    w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: true, tourOut, globals: { Date: FakeDate }, battery: { getPowerAlert: () => false },
        api: { targetReachedCheck: async () => { t += 2000; return false; }, showSyncedPopup: (_ws, p) => { w.log.popups.push(p.title); return new Promise(() => {}); } } });
    const state = { pipelineState: 3, startMode: 'full' };
    w.wf.needChargeHome({ send() {} }, state, R);
    for (let i = 0; i < 2000 && !w.log.popups.length; i++) await new Promise(r => setTimeout(r, 5));
    const retries = w.log.commands.filter(c => /move_base\/cancel/.test(c) && /target_location.*DOCK_STATION/.test(c));
    assert.equal(retries.length, 1, 'one retry (2 attempts)');
    assert.ok(!/data: stop/.test(retries[0]), 'homing retry: no tour "stop" (it would end homing): ' + retries[0].slice(0, 160));
    // Review round 4 (item 7): autonomy and head stopped before the procedure (they would talk to visitors).
    const stopIdx = w.log.order.findIndex(o => /rosnode kill \/adriano_autonomy/.test(o));
    assert.ok(stopIdx >= 0 && stopIdx < w.log.order.indexOf('home.failed'), 'autonomy node stopped before the procedure');
    const headIdx = w.log.order.findIndex(o => / stop$/.test(o) && /bash /.test(o));
    assert.ok(headIdx >= 0 && headIdx < w.log.order.indexOf('home.failed'), 'head stopped before the procedure');
    w.wf.endHomeFailed({ send() {} }, state, 'test');   // end the repetition so the process can exit
}

// Review round 4 (item 4): after the operator acknowledged the failed-home procedure, a reload or Pausa + Riprendi must
// not start the automatic low-battery home again; Avvia or an emergency clears the block.
async function testNoAutoHomeAfterAcknowledgedFailure() {
    const ws = { send() {} };
    const mk = async (state, need = true) => {
        const intervals = [];
        const w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`]),
            battery: { timerIsSet: () => true, getNeedCharge: () => need, getPowerAlert: () => false, checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false },
            api: { showSyncedPopup: async () => true },
            globals: { setInterval: fn => { intervals.push(fn); return intervals.length; }, clearInterval() {} } });
        return { w, tick: async () => { await intervals[intervals.length - 1](); await new Promise(r => setTimeout(r, 30)); } };
    };
    const docks = w => w.log.commands.filter(c => /target_location.*DOCK_STATION/.test(c)).length;
    // The procedure was shown and acknowledged.
    const state = { pipelineState: 3, startMode: 'full', homeFailed: true };
    let { w, tick } = await mk(state);
    await w.wf.resumeHomeFailed(ws, state, R, true);   // popup resolves at once = operator tapped
    await new Promise(r => setTimeout(r, 30));
    assert.equal(state.homeFailed, false);
    assert.equal(state.homeFailedAck, true, 'acknowledged: kept in the server state');
    // Page reload: a new page, same state from the server.
    ({ w, tick } = await mk(state));
    w.wf.ensurePowerMonitor(ws, state, R);
    await tick();
    assert.equal(docks(w), 0, 'reload: no automatic low-battery home');
    // Pausa + Riprendi.
    await w.wf.pauseProcedures(ws, state, R);
    await w.wf.restartFromPauseProcedures(ws, state, R);
    await tick();
    assert.equal(docks(w), 0, 'Pausa + Riprendi: no automatic low-battery home');
    // Emergency clears it.
    const st2 = { ...state };
    await w.wf.emergencyButtonPressed(ws, st2, R);
    assert.equal(st2.homeFailedAck, false, 'emergency clears it');
    // Avvia (batteries swapped: need_for_charge false, else the start is refused) clears it.
    const st3 = { pipelineState: 0, startMode: 'full', homeFailedAck: true };
    ({ w, tick } = await mk(st3, false));
    await w.wf.robotPowerOnClick(ws, st3, R, 'a').catch(() => {});
    assert.equal(st3.homeFailedAck, false, 'Avvia clears it');
}

// Review round 4 (item 5, measured): the tour-return docking refused as busy (another master check running) was never
// tried again: tourHomeDone stayed true and the retry returned 'skipped', 0 dockings. Both triggers.
async function testTourHomeRetriedAfterBusy() {
    const ws = { send() {} };
    for (const path of ['need_charge', 'tour_check']) {
        let release, checks = 0;
        const tourOut = { value: tourMsg({ state: 'HOME', reason: 'tour_go_home_battery', go_home: 'tour_go_home_battery' }) };
        const w = await loadWorkflow({ present: new Set([TTS, STT]), autonomy: true, tourOut, battery: { getPowerAlert: () => false },
            api: { isRosMasterUp: () => ++checks === 1 ? new Promise(r => { release = r; }) : Promise.resolve(true), targetReachedCheck: async () => true } });
        const state = { pipelineState: 3, startMode: 'full' };
        const pause = w.wf.pauseProcedures(ws, state, R);   // its master check is still running
        await waitFor(() => !!release);
        const first = path === 'need_charge' ? await w.wf.needChargeHome(ws, state, R) : await w.wf.checkTourHome(ws, state, R, 1e12);
        await new Promise(r => setTimeout(r, 30));
        assert.ok(w.log.events.some(e => e.event === 'home.busy'), `${path}: refused as busy (${first})`);
        release(true); await pause;
        state.pipelineState = 3;
        const again = path === 'need_charge' ? await w.wf.needChargeHome(ws, state, R) : await w.wf.checkTourHome(ws, state, R, 2e12);
        await new Promise(r => setTimeout(r, 50));
        assert.notEqual(again, 'skipped', `${path}: not skipped after the busy refusal`);
        assert.ok(w.log.calls.includes('docking') || w.log.events.some(e => e.event === 'home.drive'), `${path}: the docking runs (${again})`);
    }
}

// Review round 4 (item 6): after the operator's tap on the kiosk, an echoed full state with homeFailed:true must not
// start the repetition (and a TTS launch) again; the TTS launch also waits for going().
async function testHomeFailedEchoIgnored() {
    const ws = { send() {} };
    let w;
    w = await loadWorkflow({ present: new Set([STT]), battery: { getPowerAlert: () => false }, api: { showSyncedPopup: async () => true } });
    const state = { pipelineState: 3, homeFailed: true };
    await w.wf.resumeHomeFailed(ws, state, R, true);   // popup tapped at once
    await new Promise(r => setTimeout(r, 30));
    assert.equal(state.homeFailed, false);
    const n = w.log.launches.length;
    state.homeFailed = true;                             // the echo (main.js Object.assign), then main.js calls:
    assert.equal(w.wf.resumeHomeFailed(ws, state, R, false), false, 'echo within 2 s: ignored');
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!w.log.launches.slice(n).some(c => /launch_tts|ego_speech/.test(c)), 'no TTS launch, no line after the tap');
}

// Review round 4 (item 5 follow-up): the busy retry flag must not survive into a new start or a Riprendi, where a
// latched HOME from before must not dock again (2026-12-01).
async function testTourHomeRetryResetOnRestart() {
    const ws = { send() {} };
    let release, checks = 0;
    const tourOut = { value: tourMsg({ state: 'NAVIGATING', go_home: null }) };
    const AUTO = '/adriano_autonomy';
    const present = new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`, AUTO]);
    const w = await loadWorkflow({ present, onLaunch: relaunching(present), autonomy: true, tourOut,
        battery: { getPowerAlert: () => false, getNeedCharge: () => false },
        api: { isRosMasterUp: () => ++checks === 1 ? new Promise(r => { release = r; }) : Promise.resolve(true), targetReachedCheck: async () => true } });
    const state = { pipelineState: 3, startMode: 'full' };
    await w.wf.checkTourHome(ws, state, R, 1e12);                       // NAVIGATING
    const pause = w.wf.pauseProcedures(ws, state, R);                   // its master check is still running
    await waitFor(() => !!release);
    tourOut.value = tourMsg({ state: 'HOME', reason: 'tour_go_home_end', go_home: 'tour_go_home_end' });
    await w.wf.checkTourHome(ws, state, R, 2e12);                       // tour return -> busy
    await new Promise(r => setTimeout(r, 30));
    assert.ok(w.log.events.some(e => e.event === 'home.busy'), 'tour-return docking refused as busy');
    release(true); await pause;                                          // the pause completes (PAUSED)
    assert.equal(await w.wf.restartFromPauseProcedures(ws, state, R), true, 'Riprendi');   // new autonomy, latched HOME still there
    const before = w.log.events.filter(e => e.event === 'tour.home').length;
    await w.wf.checkTourHome(ws, state, R, 3e12);
    await new Promise(r => setTimeout(r, 30));
    assert.equal(w.log.events.filter(e => e.event === 'tour.home').length, before, 'after Riprendi: the latched HOME does not dock');
}

// Review round 5 (item 1, measured): Avvia with the emergency button still pressed is the designed case: after roscore
// and the IMU the start shows "Premi il pulsante di emergenza per accenderla" and waits for the release. The level
// check must not stop it in ACTIVATE_ROBOT before that. Here waitForPowerAlertTrigger behaves as the real one (popup
// while power_alert is true, then true), not mocked to true at once.
async function testAvviaWithEmergencyPressed() {
    const intervals = [];
    const b = { alert: true };
    let w;
    const tick = async () => { await intervals[intervals.length - 1](); await new Promise(r => setTimeout(r, 10)); };
    w = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`]),
        battery: { timerIsSet: () => true, getNeedCharge: () => false, getPowerAlert: () => b.alert, getStale: () => false,
            checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false },
        api: { waitForPowerAlertTrigger: async () => {
            while (b.alert) { w.log.popups.push('Pulsante di emergenza'); await tick(); await new Promise(r => setTimeout(r, 10)); }
            return true;
        } },
        globals: { setInterval: fn => { intervals.push(fn); return intervals.length; }, clearInterval() {} } });
    const state = { pipelineState: 0, startMode: 'full' };
    const start = w.wf.robotPowerOnClick({ send() {} }, state, R, 'a');
    // Review round 7 (item 4): on a failed assert the mocked wait loop ends too (b.alert false), so the test exits.
    try {
        await waitFor(() => w.log.popups.length >= 3);   // the monitor ticked during the wait
        assert.equal(state.pipelineState, 1, 'still ACTIVATE_ROBOT while the operator is asked to release the button');
        assert.ok(!w.log.events.some(e => e.event === 'emergency.level'), 'no emergency from the level before the power-on check');
    } finally {
        b.alert = false;                                 // the operator releases the button
    }
    assert.equal(await start, true, 'the start goes on');
    assert.equal(state.pipelineState, 3);
    // After the power-on check, an emergency level in ACTIVATE_ROBOT (reload / read outage) still stops the start.
    const st2 = { pipelineState: 0, startMode: 'full' };
    const intervals2 = [];
    const b2 = { alert: false };
    let w2;
    w2 = await loadWorkflow({ present: new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`]),
        battery: { timerIsSet: () => true, getNeedCharge: () => false, getPowerAlert: () => b2.alert, getStale: () => false,
            checkNeedChargeTrigger: () => false, checkPowerAlertTrigger: () => false },
        api: { handleDockingMovement: async () => { b2.alert = true; await intervals2[intervals2.length - 1](); return true; } },
        globals: { setInterval: fn => { intervals2.push(fn); return intervals2.length; }, clearInterval() {} } });
    await w2.wf.robotPowerOnClick({ send() {} }, st2, R, 'b');
    assert.ok(w2.log.events.some(e => e.event === 'emergency.level'), 'after the power-on check: the level stops the start');
}

// Review round 5 (item 2, measured): a cancel in the first ~15 s of a Home (handshake and stops, before the drive wait)
// was lost, and the operator's Navigazione arrival was read as the Home's arrival (docking + DOCKED at Mostra1).
async function testHomeCancelDuringStops() {
    const ws = { send() {} };
    for (const how of ['navigate', 'interrupt', 'pause', 'other_page']) {
        let t = 0, polls = 0, w, fired = false;
        class FakeDate extends Date { static now() { return t; } }
        const state = { pipelineState: 3, startMode: 'full' };
        w = await loadWorkflow({ present: new Set([TTS, STT]), globals: { Date: FakeDate }, battery: { getPowerAlert: () => false },
            onLaunch: c => { if (!fired && /handshake_cancel/.test(c)) { fired = true;
                if (how === 'navigate') w.wf.navigateTo(ws, state, R, 'Mostra1');
                if (how === 'interrupt') w.wf.stopNavigation(ws, state, R, 'interrupt');
                if (how === 'pause') w.wf.pauseProcedures(ws, state, R);
                if (how === 'other_page') state.navSeq = (state.navSeq || 0) + 1;   // a phone sent a target (shared state)
            } },
            api: { showSyncedPopup: (_ws, p) => { w.log.popups.push(p.title); return p.title === 'Non riesco a tornare in base' ? new Promise(() => {}) : Promise.resolve(true); },
                targetReachedCheck: async () => { t += 2000; polls++; return polls > 2000; } } });
        const home = w.wf.robotHomeClick(ws, state, R);
        await Promise.race([home, new Promise(r => setTimeout(r, 4000))]);
        await new Promise(r => setTimeout(r, 30));
        assert.ok(fired, `${how}: fired`);
        assert.ok(polls < 5, `${how}: no drive wait after the cancel (${polls} polls)`);
        assert.ok(!w.log.commands.some(c => /target_location std_msgs\/String "data: '?DOCK_STATION/.test(c)), `${how}: no DockStation sent`);
        assert.ok(!w.log.popups.includes('Non riesco a tornare in base'), `${how}: no procedure`);
        assert.ok(!w.log.calls.includes('docking'), `${how}: no docking`);
        w.wf.endHomeFailed(ws, state, 'test');
    }
    // The operator's target is reached during the Home's stops: not read as the Home's arrival.
    let w, fired = false, navSent = false;
    const state = { pipelineState: 3, startMode: 'full' };
    w = await loadWorkflow({ present: new Set([TTS, STT]), battery: { getPowerAlert: () => false },
        onLaunch: c => { if (!fired && /handshake_cancel/.test(c)) { fired = true; w.wf.navigateTo(ws, state, R, 'Mostra1'); navSent = true; } },
        api: { targetReachedCheck: async () => navSent } });
    assert.equal(await w.wf.robotHomeClick(ws, state, R), false);
    assert.ok(!w.log.calls.includes('docking'), 'Mostra1 reached: no docking');
    assert.equal(state.pipelineState, 3, 'not DOCKED at Mostra1');
}

// Review round 5 (item 3, measured): homeFailedAck did not block checkTourHome: after the acknowledge, Pausa + Riprendi,
// a HOME tour_go_home_battery status docked.
async function testAckBlocksTourBatteryDock() {
    const ws = { send() {} };
    const AUTO = '/adriano_autonomy';
    const present = new Set([TTS, STT, '/rosout', `/${R}/move_base`, `/${R}/navigation`, AUTO]);
    const tourOut = { value: tourMsg({ state: 'IDLE', go_home: null }) };
    const w = await loadWorkflow({ present, onLaunch: relaunching(present), autonomy: true, tourOut,
        battery: { getPowerAlert: () => false, getNeedCharge: () => true, timerIsSet: () => true },
        api: { targetReachedCheck: async () => true } });
    const state = { pipelineState: 3, startMode: 'full', homeFailedAck: true };
    await w.wf.pauseProcedures(ws, state, R);
    await w.wf.restartFromPauseProcedures(ws, state, R);
    tourOut.value = tourMsg({ state: 'HOME', reason: 'tour_go_home_battery', go_home: 'tour_go_home_battery' });
    await w.wf.checkTourHome(ws, state, R, 1e12);
    await new Promise(r => setTimeout(r, 50));
    assert.ok(!w.log.calls.includes('docking') && !w.log.events.some(e => e.event === 'tour.home'), 'acknowledged: no battery dock from the tour');
    assert.ok(w.log.events.some(e => e.event === 'battery.home_skipped' && /home_failed_acknowledged path=tour/.test(e.detail)), 'logged');
    await w.wf.checkTourHome(ws, state, R, 2e12);
    assert.equal(w.log.events.filter(e => e.event === 'battery.home_skipped').length, 1, 'logged once');
    assert.equal(state.pipelineState, 3);
}

// Review round 5 (item 5): a start refused inside robotPowerOnClick (null) after the caller set isPowered true -> false.
async function testRefusedStartPoweredOff() {
    const mkHandler = async () => loadModule('handlerButtonClick/handleMainButtonClick.js', {
        '../api.js': { isBaseReady: async () => true, showSyncedPopup: async () => true },
        '../constants.js': { STATE: { INIT: 0, DOCKED: 5, RECOVERY_FROM_EMERGENCY: 6, WORK_MODE: 3, PAUSED: 4 } },
        '../utils.js': { updateUI() {} },
        '../workflow.js': { robotPowerOnClick: async () => null, pauseProcedures() {}, restartFromPauseProcedures() {}, endChargeProcedures() {},
            startTour: async () => null, lowBatteryRefusal: async () => false,
            setPoweredOff(ws, st) { st.isPowered = false; ws.send(JSON.stringify({ type: 'stateUpdate', data: { isPowered: false } })); } },
        '../startupLog.js': { logStartupEvent() {}, newStartupAttemptId: () => 't' }
    }, { document: { getElementById: () => ({ disabled: false }) } });
    let h = await mkHandler();
    let state = { pipelineState: 0, isPowered: false };
    await h.handleMainButtonClick({ send() {} }, state, R);
    assert.equal(state.isPowered, false, 'Avvia refused inside: isPowered false');
    for (const mode of ['static', 'tour']) {
        h = await mkHandler();
        state = { pipelineState: 0, isPowered: false };
        await h.handleStartMode({ send() {} }, state, R, mode);
        assert.equal(state.isPowered, false, `${mode} refused inside: isPowered false`);
    }
    // restartAuto: need_for_charge comes during its 10 s popup.
    const b = { need: false };
    const w = await loadWorkflow({ present: new Set(), battery: { timerIsSet: () => true, getNeedCharge: () => b.need },
        api: { showSyncedPopup: async (_ws, p) => { w.log.popups.push(p.title); if (p.title === 'Adriano riparte') b.need = true; return true; } } });
    const rs = { pipelineState: 0, isPowered: false };
    await w.wf.restartAuto({ send() {} }, rs, R);
    await new Promise(r => setTimeout(r, 30));
    assert.equal(rs.isPowered, false, 'restartAuto refused inside: isPowered false');
}

// ONLY=testA,testB runs just those (to show a new test failing on the old code without the others in the way).
const TESTS = [
    testBothPresent, testRelaunchOnlyMissing, testStillMissingBlocksWorkMode, testResumeStaysPaused,
    testPauseLifecycle, testNoMasterBlocksResumePauseHome, testResumeWaitsForAutonomy, testOptionalNodesDoNotAbort,
    testLaunchOutputGoesToFile, testStartWaitsForBase, testBatteryAge, testLowBatteryShutdownLogged,
    testRetryAfterFailedStart, testStartModes, testHeadStack, testAutoShutdownSetting,
    testTour, testAutonomyTour, testNavigation, testTourHome,
    testNeedChargeHome, testTourBatteryHomeFirstRead, testNeedChargeHoming, testBatteryTiredLine,
    testRelocalize, testTourAutostart, testTourWaitsForStartupDrive, testEmergencyStopsProcedures,
    testRestartSpeechOnlyInWorkMode, testTourFailureFallsBackToStartupDrive,
    testEmergencyDuringHomeAndDocking, testDockingMoveEmergency, testHomeDriveDeadline,
    testAvviaKillsWaitingLaunches, testKillWaitingLaunchesShell, testEndChargeCleanupBeforeReload,
    testEndOfChargeRestartDisabled, testPowerMonitorLevels, testApplyPowerStatus,
    testFallbackNotDuringHome, testPowerReadingAppliedOnce,
    testLowBatteryRefusesStart, testOnlyKioskActs, testWritesFollowTheNewSocket,
    testLowBatteryHomeRetriedAfterBusy, testMaintenanceMode, testDockSayTiredManualOnly,
    testAutoPowerOffNeedsFreshReading, testHomeCancelledNoRetry,
    testHomingRetryKeepsHoming, testNoAutoHomeAfterAcknowledgedFailure,
    testTourHomeRetriedAfterBusy, testHomeFailedEchoIgnored, testTourHomeRetryResetOnRestart,
    testAvviaWithEmergencyPressed, testHomeCancelDuringStops,
    testAckBlocksTourBatteryDock, testRefusedStartPoweredOff
];
(async () => {
    const only = process.env.ONLY ? process.env.ONLY.split(',') : null;
    for (const t of TESTS) if (!only || only.includes(t.name)) await t();
    console.log('startup fixes tests passed');
    process.exitCode = 0;
})().catch(error => { console.error(error); process.exit(1); });   // exit now: a failed test can leave a loop running
