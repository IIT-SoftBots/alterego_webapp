const assert = require('node:assert/strict');

const { loadModule } = require('./vm_loader.cjs');

async function testNodeReadiness() {
    let output = '/rosout\n';
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': {
            NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '',
            ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'source setup' }, LAUNCH_COMMANDS: {}
        },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, {
        fetch: async (url, options) => {
            assert.equal(url, '/grep-command');
            assert.match(JSON.parse(options.body).command, /rosnode list$/);
            return { ok: true, json: async () => ({ output }) };
        }
    });

    const ready = await api.waitForNodes(['/rosout'], 100);
    assert.equal(ready.ready, true);
    const missing = await api.waitForNodes(['/robot_adriano/move_base'], 20);
    assert.equal(missing.ready, false);
    assert.deepEqual(Array.from(missing.missing), ['/robot_adriano/move_base']);
    output = '/robot_adriano/move_base\n';
    const exact = await api.waitForNodes(['/robot_adriano/move_base_extra'], 20);
    assert.equal(exact.ready, false, 'readiness must use exact node names');
}

async function testStartStaysBusy() {
    let resolveStart;
    const startup = new Promise(resolve => { resolveStart = resolve; });
    const button = { disabled: false };
    let updates = 0;
    let starts = 0;
    const state = { pipelineState: 0, isPowered: false, isRunning: false };
    const ws = { send() {} };
    const handler = await loadModule('handlerButtonClick/handleMainButtonClick.js', {
        '../api.js': { isBaseReady: async () => true, showSyncedPopup: async () => true },
        '../constants.js': { STATE: { INIT: 0, DOCKED: 1, RECOVERY_FROM_EMERGENCY: 2, WORK_MODE: 3, PAUSED: 4 } },
        '../utils.js': { updateUI() { updates++; } },
        '../workflow.js': {
            robotPowerOnClick: async () => { starts++; return startup; },
            pauseProcedures() {}, restartFromPauseProcedures() {}, endChargeProcedures() {}, startTour() {}, lowBatteryRefusal: async () => false, setPoweredOff(_ws, st) { st.isPowered = false; }
        },
        '../startupLog.js': { logStartupEvent() {}, newStartupAttemptId: () => 'test-attempt' }
    }, { document: { getElementById: () => button } });

    const first = handler.handleMainButtonClick(ws, state, 'robot_adriano');
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(starts, 1);
    assert.equal(button.disabled, true);
    assert.equal(await handler.handleMainButtonClick(ws, state, 'robot_adriano'), false);
    assert.equal(starts, 1, 'a second click must not start another workflow');
    resolveStart(true);
    await first;
    assert.equal(updates, 1, 'UI refresh happens after startup settles');
}

// Pausa: the button stays busy until the pause settles; isRunning follows its result (owner 2026-12-01).
async function testPauseStaysBusy() {
    let resolvePause;
    let pauses = 0;
    const events = [];
    const state = { pipelineState: 3, isPowered: true, isRunning: true };
    const sent = [];
    const ws = { send: m => sent.push(JSON.parse(m)) };
    const handler = await loadModule('handlerButtonClick/handleMainButtonClick.js', {
        '../api.js': { isBaseReady: async () => true, showSyncedPopup: async () => true },
        '../constants.js': { STATE: { INIT: 0, DOCKED: 1, RECOVERY_FROM_EMERGENCY: 2, WORK_MODE: 3, PAUSED: 4 } },
        '../utils.js': { updateUI() {} },
        '../workflow.js': {
            robotPowerOnClick: async () => true, restartFromPauseProcedures() {}, endChargeProcedures() {}, startTour() {}, lowBatteryRefusal: async () => false, setPoweredOff(_ws, st) { st.isPowered = false; },
            pauseProcedures: () => { pauses++; return new Promise(resolve => { resolvePause = resolve; }); }
        },
        '../startupLog.js': { logStartupEvent: (_id, e, f) => events.push(e + (f && f.outcome ? ':' + f.outcome : '')), newStartupAttemptId: () => 't' }
    }, { document: { getElementById: () => ({ disabled: false }) } });

    let first = handler.handleMainButtonClick(ws, state, 'robot_adriano');
    await new Promise(resolve => setImmediate(resolve));
    assert.equal(pauses, 1);
    assert.equal(await handler.handleMainButtonClick(ws, state, 'robot_adriano'), false);
    assert.equal(pauses, 1, 'a press during the pause starts no second pause');
    assert.ok(events.includes('button.ignored:busy'));
    assert.equal(state.isRunning, true, 'still running while the pause runs');
    assert.ok(!sent.some(m => m.data && m.data.isRunning === false), 'no "paused" state sent before the pause settles');
    resolvePause(true);
    await first;
    assert.equal(state.isRunning, false);

    // A failed pause leaves the robot running.
    state.isRunning = true;
    first = handler.handleMainButtonClick(ws, state, 'robot_adriano');
    await new Promise(resolve => setImmediate(resolve));
    resolvePause(false);
    await first;
    assert.equal(state.isRunning, true);
}

async function testNodesGone() {
    let nodes = '/rosout\n/robot_adriano/speech2text\n', procs = '', localOk = true;
    const commands = [];
    const api = await loadModule('api.js', {
        './batterymonitor.js': { batteryMonitor: {} },
        './constants.js': { NUC_BASE_IP: '', ROS_CATKIN_WS: '', ROS_HOSTNAME: '', ROS_IP: '', ROS_MASTER_URI: '', ROS_SRC_FOLDER: '',
            ROS_COMMANDS: { SETUP: 'source setup' }, LAUNCH_COMMANDS: {} },
        './utils.js': { updateBatteryGraphics() {} },
        './startupLog.js': { logStartupEvent() {} }
    }, {
        fetch: async (url, options) => {
            const body = JSON.parse(options.body);
            if (url === '/grep-command') return { ok: true, json: async () => ({ output: nodes }) };
            assert.equal(url, '/execute-local');
            commands.push(body.command);
            assert.equal(body.wait, true);
            return { ok: localOk, json: async () => ({ success: true, output: procs }) };
        }
    });
    const P = '[s]peech2text|[t]ext2speech';
    let r = await api.waitForNodesGone(['/robot_adriano/speech2text'], P, 20);
    assert.equal(r.gone, false);
    assert.deepEqual(Array.from(r.alive), ['/robot_adriano/speech2text']);
    assert.equal(commands[0], `pgrep -af "${P}"; true`);
    nodes = '/rosout\n';
    procs = '4242 python3 speech2text_demo_v2_with_vad_multilang.py\n';
    r = await api.waitForNodesGone(['/robot_adriano/speech2text'], P, 20);
    assert.equal(r.gone, false, 'a live process is not gone, even when rosnode list has no node');
    assert.match(r.alive[0], /^pid 4242/);
    localOk = false;
    r = await api.waitForNodesGone(['/robot_adriano/speech2text'], P, 20);
    assert.deepEqual(Array.from(r.alive), ['process check failed'], 'a failed check is never "gone"');
    localOk = true; procs = '';
    r = await api.waitForNodesGone(['/robot_adriano/speech2text'], P, 20);
    assert.equal(r.gone, true);
}

// A hung await leaves the event loop empty and node exits 0: fail unless the end is reached.
process.exitCode = 1;
(async () => {
    await testNodeReadiness();
    await testStartStaysBusy();
    await testPauseStaysBusy();
    await testNodesGone();
    console.log('startup synchronization tests passed');
    process.exitCode = 0;
})().catch(error => { console.error(error); process.exitCode = 1; });
