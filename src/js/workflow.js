import { sendCommand as rawSendCommand, sendLocalCommand as rawSendLocalCommand, getRobotName, initializeIMU, handleDockingMovement, initializeSystem, waitForPowerAlertTrigger, showSyncedPopup, targetReachedCheck, checkNodeStatus, pingRemoteComputer, waitForNodes, waitForNodesGone, isRosMasterUp} from './api.js';
import { batteryMonitor } from './batterymonitor.js';
import { ROS_COMMANDS, LAUNCH_COMMANDS, STATE, AUTONOMY, HEAD_STACK, NAVIGATION_TARGETS, NAVIGATION_POSES } from './constants.js';
import { showLoading, updateUI } from './utils.js';
import { logStartupEvent, newStartupAttemptId } from './startupLog.js';
import { loadSettings, getSetting } from './settings.js';

// Audit 2026-12-01 (ANIMA-LIVE-68): the emergency button ran CLEANUP and set RECOVERY_FROM_EMERGENCY, but a Start,
// Riprendi or Pausa already running went on: it launched more nodes and then wrote WORK_MODE or PAUSED over the
// emergency. Now each of these procedures registers its attemptId with the emergency count at its start; after a
// press, its commands are refused (logged) and it returns false before any state change.
// ponytail: only commands that carry the procedure's attemptId are refused; the launches inside api.js
// (initializeSystem, docking) end with their phase, then the phase check below stops the procedure.
let emergencyCount = 0;
const procedureCounts = new Map();
function beginProcedure(attemptId) {
    procedureCounts.set(attemptId, emergencyCount);
    return () => procedureCounts.get(attemptId) !== emergencyCount;   // true: an emergency came after the start
}
const refusedAfterEmergency = startup => {
    const id = startup && startup.attemptId;
    if (!id || !procedureCounts.has(id) || procedureCounts.get(id) === emergencyCount) return false;
    logStartupEvent(id, 'emergency.refused', { stage: startup.stage || '' });
    return true;
};
const sendCommand = (command, startup, ...rest) =>
    refusedAfterEmergency(startup) ? Promise.resolve(false) : rawSendCommand(command, startup, ...rest);
const sendLocalCommand = (command, startup, ...rest) =>
    refusedAfterEmergency(startup) ? Promise.resolve(undefined) : rawSendLocalCommand(command, startup, ...rest);
function abortedByEmergency(stale, attemptId, ws, state) {
    if (!stale()) return false;
    logStartupEvent(attemptId, 'emergency.aborted', { pipelineState: state.pipelineState });
    return true;
}

var batteryInterval;

// Battery facts for shutdown logs (11 Nov: two automatic power-offs with no level recorded).
function batteryDetail() {
    return `level=${batteryMonitor.getBatteryLevel()} age_ms=${batteryMonitor.getReadingAgeMs()} ` +
        `charging=${batteryMonitor.getIsCharging()} docked=${batteryMonitor.getIsDocked()}`;
}

function updatePipelineState(ws, state, value){
    state.pipelineState = value;
    if (value == STATE.WORK_MODE) needChargeHandled = false;   // P0-2: Start / Riprendi: need_for_charge is checked again
            
    ws.send(JSON.stringify({
        type: 'stateUpdate',
        data: { pipelineState: value }
    }));

    batteryMonitor.updateFSMState(state.pipelineState);
}

async function poweroffNUCs(ws, attemptId) {

    // Power Off BASE NUC
    logStartupEvent(attemptId, 'shutdown.phase', { stage: 'poweroff_base', outcome: 'dispatched' });
    sendCommand('echo 111 | sudo -S poweroff', { attemptId, stage: 'poweroff_base' });
    await new Promise(r => setTimeout(r, 2000));
    
    // Power Off VISION NUC
    logStartupEvent(attemptId, 'shutdown.phase', { stage: 'poweroff_vision', outcome: 'dispatched' });
    sendLocalCommand(`echo 111 | sudo -S poweroff`, { attemptId, stage: 'poweroff_vision' });
}

// Home with the screen updated (battery return, tour return). sendDock false: the tour already sent DockStation.
function homeAndShow(ws, state, robotName, opts = {}) {
    robotHomeClick(ws, state, robotName, opts);
    state.isRunning = false;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { isRunning: false } }));
    updateUI(state);
}

// --------------------- Tour return home (AUTONOMY.ENABLED, tour_go_home) --------------------------------- //
// Contract: adriano_autonomy docs/TOUR_STATUS.md. The tour publishes DockStation on target_location itself and
// reports {"state": "HOME", "go_home": "tour_go_home_<why>", ...} on /<robot>/tour/status (latched, 10 Hz).
// HOME with go_home null (reason "dock_requested") means somebody else sent DockStation (our Home button, the
// Navigazione menu): not a tour return. On a tour return the webapp runs its normal Home steps without a second
// DockStation: face and speech nodes off, its line, the charger alignment (dockingProcedures), DOCKED.
const TOUR_DRIVING = ['NAVIGATING', 'PAUSED', 'RETRY', 'DWELL', 'GO_HOME'];   // "running": not IDLE, STOPPED, HOME
const TOUR_HOME_TIMEOUT_MS = 120000;   // battery return left to the tour: our own Home after this
let lastTourStatus = null;      // last tour/status read in WORK_MODE (null: none yet)
let tourHomeDeadline = null;    // battery return handed to the tour: fallback time for our own Home
let tourHomeDone = false;       // this start's tour return already docked (both triggers see the same HOME)
let tourHomeRetry = false;      // its Home was refused as busy: the next HOME read triggers it again (review round 4, item 5)
let tourCheckAt = 0, tourCheckBusy = false;

export const tourStatusCommand = robotName =>
    `${ROS_COMMANDS.SETUP} && timeout 3 rostopic echo -n1 /${robotName}${AUTONOMY.TOUR_STATUS} 2>/dev/null | sed -n "/^data:/,/^---/p"`;

// 2026-12-03: rostopic echo prints a string longer than 80 characters on several lines (YAML: a backslash ends a
// line, "\ " is a space that starts one). Every tour status is that long, so the first line alone never parsed and
// the tour start ended with "no tour status" (journal 2026-12-01 to 2026-12-03, 5 of 5). Other stdout lines may come first.
export function parseTourStatus(out) {
    const text = String(out || '');
    const at = text.lastIndexOf('data:');
    if (at < 0) return null;
    const yaml = text.slice(at + 5).split('\n---')[0].trim().replace(/\\\n\s*/g, '').replace(/\\ /g, ' ');
    try { return JSON.parse(JSON.parse(yaml)); } catch (error) { return null; }
}

export function isTourGoHome(st) {
    return !!st && st.state === 'HOME' && typeof st.go_home === 'string' && st.go_home.startsWith('tour_go_home_');
}

async function readTourStatus(robotName) {
    try {
        const r = await fetch('/grep-command', { method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ command: tourStatusCommand(robotName) }) });
        const st = r.ok ? parseTourStatus((await r.json()).output) : null;
        if (st) lastTourStatus = st;
        return st;
    } catch (error) {
        return null;
    }
}

export async function checkTourHome(ws, state, robotName, now = Date.now()) {
    if (tourCheckBusy || now < tourCheckAt) return false;
    tourCheckBusy = true;
    tourCheckAt = now + 3000;
    try {
        const waiting = tourHomeDeadline !== null;
        const before = lastTourStatus;
        const st = await readTourStatus(robotName);
        // Only a change to HOME: a latched HOME from before this start (or one already handled) must not dock again.
        // While a battery return is left to the tour, a HOME at the first read counts too.
        // 2026-12-01 15:35 (measured): after Riprendi the first read already said HOME tour_go_home_battery and the
        // webapp never docked. A battery HOME always docks (in WORK_MODE, once per start).
        const battery_home = st && st.go_home === 'tour_go_home_battery';
        if (st && isTourGoHome(st) && !tourHomeDone && (waiting || battery_home || tourHomeRetry || (before && before.state !== 'HOME'))) {
            tourHomeDone = true;
            tourHomeRetry = false;
            const battery = waiting || st.go_home === 'tour_go_home_battery';
            tourHomeDeadline = null;
            // Review round 5 (item 3): after the operator acknowledged a failed drive home (homeFailedAck), the
            // robot is moved by hand: no battery-reason dock from the tour's return either, until Avvia or an emergency.
            if (battery && state.homeFailedAck) {
                logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: `home_failed_acknowledged path=tour reason=${st.go_home}` });
                return false;   // tourHomeDone stays true: logged once per start
            }
            batteryMonitor.setShouldAutoRestart(battery);
            logStartupEvent(newStartupAttemptId(), 'tour.home', { detail: `reason=${st.go_home} auto_restart=${battery}` });
            homeAndShow(ws, state, robotName, { sendDock: false, battery, tourHome: true });
            return true;
        }
        if (waiting && now >= tourHomeDeadline) {
            tourHomeDeadline = null;
            if (state.homeFailedAck) {
                logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: 'home_failed_acknowledged path=tour_fallback' });
                return false;
            }
            logStartupEvent(newStartupAttemptId(), 'battery.home_fallback',
                { detail: `no tour HOME in ${TOUR_HOME_TIMEOUT_MS / 1000} s, tour=${st ? st.state : 'none'}` });
            await sayTiredBeforeHome(robotName);
            homeAndShow(ws, state, robotName);   // stopAutonomy first, then our DockStation
            return true;
        }
        return false;
    } finally {
        tourCheckBusy = false;
    }
}

// Owner 2026-12-01: the base never drives while a handshake runs. Measured 13:32 that day: the battery Home started
// while the arm was out; the Home steps killed the hand detector and the robot left with the arm extended, silent.
// Cancel it (gesture_control handshake_cancel: an empty id cancels any) and wait up to 6 s for the arm
// (handshake_status lowering, aborted or done; latched). No status (no handshake since the manager started) or a
// finished one: no wait. A shell fragment, no single quotes: it runs on the vision (local) and on the base.
export const HANDSHAKE_CLEAR = r => `{ timeout 5 rostopic pub -1 ${r}/handshake_cancel std_msgs/String "{}" >/dev/null 2>&1 & } ; ` +
    `hs_end=$((SECONDS+6)); while [ $SECONDS -lt $hs_end ]; do hs=$(timeout 2 rostopic echo -n1 ${r}/handshake_status 2>/dev/null); ` +
    `[ -z "$hs" ] && break; echo "$hs" | grep -Eq "lowering|aborted|done" && break; sleep 0.5; done`;

// Battery Home by the webapp (owner 2026-12-01): before any node stops, the handshake ends (HANDSHAKE_CLEAR) and the
// robot says TIRED_LINE, then the Home steps run once the voice is done (finished_speaking, or is_speaking True then
// False; 8 s at most after the line is sent). No text2speech node: no line, no wait. The autonomy said its own
// tired sentence in the last 10 min (say_tired_spoken in its metrics): no second one.
export const TIRED_LINE = 'Sono stanco, torno alla mia postazione di ricarica.';
export const tiredLineCommand = robotName => {
    const r = `/${robotName}`;
    return `${HANDSHAKE_CLEAR(r)}; ` +
        `if ! rosnode list 2>/dev/null | grep -qx ${r}/text2speech; then echo tired_line=no_tts; ` +
        `elif find ~/.ros/log/adriano_autonomy -name "*.jsonl" -mmin -10 2>/dev/null | xargs -r grep -l say_tired_spoken | grep -q .; then echo tired_line=autonomy_said_it; ` +
        `else D=$(mktemp -d); ` +
        `{ timeout 14 rostopic echo -n1 ${r}/finished_speaking 2>/dev/null | grep -q True && touch $D/end; } >/dev/null 2>&1 & ` +
        `{ timeout 14 rostopic echo ${r}/is_speaking 2>/dev/null | grep -m1 -q True && timeout 10 rostopic echo ${r}/is_speaking 2>/dev/null | grep -m1 -q False && touch $D/end; } >/dev/null 2>&1 & ` +
        `sleep 1; timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|${TIRED_LINE}" >/dev/null 2>&1; ` +
        `{ timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|(EOS)" >/dev/null 2>&1 & } ; ` +
        `sp_end=$((SECONDS+8)); while [ ! -e $D/end ] && [ $SECONDS -lt $sp_end ]; do sleep 0.25; done; ` +
        `if [ -e $D/end ]; then echo tired_line=spoken; else echo tired_line=timeout; fi; rm -rf $D; fi`;
};

export async function sayTiredBeforeHome(robotName) {
    const res = await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && ( ${tiredLineCommand(robotName)} )`, null, true);
    const m = String((res && res.output) || '').match(/tired_line=\S+/);
    logStartupEvent(newStartupAttemptId(), 'battery.tired_line', { detail: m ? m[0] : 'no_output' });
}

// need_for_charge Home. One trigger only (docs/TOUR_STATUS.md): the running autonomy tour goes home on the same
// condition, 0-2 s apart. Then no DockStation, no "stop" to the tour, no autonomy kill here (a stop in GO_HOME
// cancels the tour's go-home); checkTourHome docks on its HOME, or runs our own Home after TOUR_HOME_TIMEOUT_MS.
// Tour not running (IDLE, STOPPED, no status) or AUTONOMY off: our own Home, as before. Returns the path taken.
// Owner 2026-12-01 15:40: on the battery go-home the robot does not stop to speak, keeps asking to pass, looks straight
// ahead (face only while it speaks). The autonomy node does that in its "homing" mode (tour command "go_home"); so
// with a fresh tour status (the node runs) the webapp sends "go_home", stops the STT node, and keeps the autonomy and
// head nodes until the dock drive ends (goHomeProcedures battery). No fresh status: the old path (tired line first).
export const homingCommand = robotName => `${ROS_COMMANDS.SETUP_LOCAL} && ( ${HANDSHAKE_CLEAR(`/${robotName}`)} ); ` +
    `timeout 5 rostopic pub -1 /${robotName}${AUTONOMY.TOUR_TOPIC} std_msgs/String "data: go_home" >/dev/null 2>&1; ` +
    `rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_STT} >/dev/null 2>&1; true`;

export async function needChargeHome(ws, state, robotName) {
    const fresh = AUTONOMY.ENABLED ? await readTourStatus(robotName) : null;
    const st = fresh || (AUTONOMY.ENABLED ? lastTourStatus : null);
    if (fresh && !tourHomeDone) {
        cancelTourStart();   // the autostart never sends "start" during a battery go-home
        await sendLocalCommand(homingCommand(robotName), null, true);
        logStartupEvent(newStartupAttemptId(), 'battery.homing', { detail: `tour=${fresh.state}` });
    }
    if (isTourGoHome(st) && tourHomeDone) {
        logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: 'tour return already docking' });
        return 'skipped';
    } else if (isTourGoHome(st)) {
        tourHomeDone = true;
        logStartupEvent(newStartupAttemptId(), 'tour.home', { detail: `reason=${st.go_home} auto_restart=true path=need_for_charge` });
        homeAndShow(ws, state, robotName, { sendDock: false, battery: true, lowBattery: true, tourHome: true });
        return 'tour_home';
    } else if (st && TOUR_DRIVING.includes(st.state)) {
        tourHomeDeadline = Date.now() + TOUR_HOME_TIMEOUT_MS;
        logStartupEvent(newStartupAttemptId(), 'battery.home_by_tour', { detail: `tour=${st.state} wait_s=${TOUR_HOME_TIMEOUT_MS / 1000}` });
        return 'wait_tour';
    } else {
        logStartupEvent(newStartupAttemptId(), 'battery.home_webapp', { detail: `tour=${st ? st.state : 'none'} homing=${!!fresh}` });
        if (!fresh) await sayTiredBeforeHome(robotName);   // homing: the autonomy node says it while the base drives
        homeAndShow(ws, state, robotName, { battery: !!fresh, lowBattery: true });
        return 'webapp';
    }
}

// P0-2 (audit 2026-12-03): need_for_charge acted only on its change, so a change in PAUSED or during Start was used
// up and the robot never went home that day. Now it acts on the LEVEL: in WORK_MODE with need_for_charge true and no
// Home running, the low-battery home runs, once per WORK_MODE period (reset when WORK_MODE begins and when the
// monitor starts, e.g. after a page reload). A Home that timed out (P0-3) is not repeated by itself.
let needChargeHandled = false;
let homeRunning = 0;   // robotHomeClick in progress (button, battery or tour return)
// P0-1: after a reload the power_alert change had already happened; the first reading after the monitor starts is
// checked as a level: the emergency is on while the state is WORK_MODE or PAUSED -> emergencyButtonPressed, once.
let emergencyLevelPending = false;
let powerOnChecked = false;   // this start passed checkForPowerOn (the emergency button was released)

// Review defect 5: every open page ran a monitor and acted on it (two Homes, two CLEANUPs from two screens).
// Only the kiosk page (the robot's own screen) acts; other pages only display the readings (applyPowerStatus in
// main.js). The kiosk is the page on localhost / 127.0.0.1, or on port 80 (no port in the URL): main.js connects
// such a page to ws://localhost:3000, which works only in a browser on the vision PC itself. A page from another
// machine has an explicit port (:3000, :3001). ponytail: no location (node tests) counts as the kiosk.
export const isKioskPage = () => typeof location === 'undefined' || !location.port ||
    location.hostname === 'localhost' || location.hostname === '127.0.0.1';

async function startPowerMonitor(ws, state, robotName){
    const POLLING_INTERVAL = 1500;
    stopPowerMonitor();   // exactly one monitor
    if (!isKioskPage()) return false;
    needChargeHandled = false;
    emergencyLevelPending = true;

    batteryInterval = setInterval(async () => {
        try {
            
            if (batteryMonitor.timerIsSet()){
                // Battery readings arrive (from the server since P0-1, src/power-monitor.js)
       
                // The shared page state: it also follows the server's own resets (robot-health.js), which the
                // batteryMonitor copy of the state did not see.
                const fsmState = state.pipelineState;
                // Review defect 7: a battery file older than 30 s -> the level rules wait (the pending level check
                // stays armed); the change-based emergency check below still runs.
                const powerStale = batteryMonitor.getStale();

                if (emergencyLevelPending && !powerStale) {
                    emergencyLevelPending = false;
                    // Review round 4 (item 11): also during a start, which must stop too. Round 5 (item 1): in
                    // ACTIVATE_ROBOT only after checkForPowerOn passed: Avvia with the button still pressed is the
                    // designed case ("Premi il pulsante di emergenza per accenderla", then the start goes on).
                    const levelStates = [STATE.STAND_UP, STATE.WORK_MODE, STATE.PAUSED].concat(powerOnChecked ? [STATE.ACTIVATE_ROBOT] : []);
                    if (batteryMonitor.getPowerAlert() && levelStates.includes(fsmState)) {
                        logStartupEvent(newStartupAttemptId(), 'emergency.level', { pipelineState: fsmState, detail: batteryDetail() });
                        emergencyButtonPressed(ws, state, robotName);
                        return;
                    }
                }
                
                if (batteryMonitor.checkNeedChargeTrigger()) {
                    logStartupEvent(newStartupAttemptId(), 'battery.need_charge', {
                        pipelineState: fsmState, detail: `need=${batteryMonitor.getNeedCharge()} ${batteryDetail()}`
                    });
                }
                if (fsmState == STATE.WORK_MODE && !powerStale && batteryMonitor.getNeedCharge() && !needChargeHandled && !homeRunning && !homeFailedRun) {
                    needChargeHandled = true;
                    // Driving home needs navigation: not in the 'static' and 'balance' start modes.
                    const canDriveHome = state.startMode !== 'static' && state.startMode !== 'balance';
                    if (state.homeFailedAck) {
                        logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: 'home_failed_acknowledged' });
                    }
                    else if (!canDriveHome){
                        logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: `mode=${state.startMode}` });
                    }
                    else {
                        // Send Home to Charge
                        batteryMonitor.setShouldAutoRestart(true);
                        await needChargeHome(ws, state, robotName);
                    }
                }

                // charging disabled 2026-12-03 (owner): batteries swapped by hand; re-enable with the block below
                // (end-of-charge auto restart: need_for_charge back to false while DOCKED -> endChargeProcedures;
                // it ran on the change of need_for_charge: use batteryMonitor.checkNeedChargeTrigger() above).
                /*
                if (fsmState == STATE.DOCKED && !batteryMonitor.getNeedCharge() && batteryMonitor.getShouldAutoRestart()){
                    // Triggered when need_for_charge = false

                    endChargeProcedures(ws, state);
                }
                */

                // Always check for Emergency Button Pressed
                if (batteryMonitor.checkPowerAlertTrigger()) {
                    // Detect and handle change in power alert 
                    if (batteryMonitor.getPowerAlert()){
                        // Trigger from False to True
                        
                        console.log("Emergency Button Pressed to remove power");
                        
                        if (fsmState != STATE.INIT &&
                            fsmState != STATE.DOCKED &&
                            fsmState != STATE.RECOVERY_FROM_EMERGENCY){
                            // Emergency Button must deactivate the robot that is working
                            emergencyButtonPressed(ws, state, robotName);
                        }
                        
                    }
                    else {
                        // Trigger from True to False
                        console.log("Emergency Button Pressed to give power");
                        
                    }
                }
            } else {
                // Review defect 3: no readings (3 failed reads clear the timer and the change baselines). An emergency
                // pressed now is no change when readings resume: check the level again on the first new reading.
                emergencyLevelPending = true;
            }

            // Autonomy tour that went home by itself: dock (outside the battery block: works without a battery reading).
            if (AUTONOMY.ENABLED && state.pipelineState == STATE.WORK_MODE) await checkTourHome(ws, state, robotName);

        } catch (error) {
            console.error('Error in global timer:', error);
        }
    }, POLLING_INTERVAL);
}

function stopPowerMonitor(){
    if (batteryInterval) {
        clearInterval(batteryInterval);
        batteryInterval = null;
    }
}

// Page load in WORK_MODE, PAUSED or DOCKED (main.js, P0-1): start the monitor unless this page already runs one.
export function ensurePowerMonitor(ws, state, robotName) {
    if (batteryInterval || !isKioskPage()) return false;
    startPowerMonitor(ws, state, robotName);
    return true;
}

// --------------------- AUTONOMY (vision PC) --------------------------------- //
// All of it is skipped while AUTONOMY.ENABLED is false (default).
const AUTONOMY_SETUP = () => `${ROS_COMMANDS.SETUP_LOCAL} && ${AUTONOMY.ENV}`;
// Shell test: the topic has at least one publisher / subscriber.
// The webapp runs local commands as bash -c '<command>': these strings must not contain a single quote.
const hasPublisher = topic => `rostopic info ${topic} 2>/dev/null | sed -n "/Publishers:/,/Subscribers:/p" | grep -q "^ [*] "`;
const hasSubscriber = topic => `rostopic info ${topic} 2>/dev/null | sed -n "/Subscribers:/,\\$p" | grep -q "^ [*] "`;
// Shell: wait up to 120 s for CHECK, then run CMD, or print what was missing and exit 1 (shows in the startup log).
const waitThen = (check, cmd, what) =>
    `for i in $(seq 120); do ${check} && break; sleep 1; done; if ${check}; then ${cmd}; else echo "${what} NOT started: inputs missing after 120 s"; exit 1; fi`;
const toLog = (name, cmd) => `mkdir -p ${AUTONOMY.LOG} && ${cmd} > ${AUTONOMY.LOG}/${name}-$(date +%Y%m%d-%H%M%S).out 2>&1`;

// Start (full mode) and resume. Not in the static and balance modes: no navigation there, so the tour cannot run.
// head: the head controller runs (HEAD_STACK), so the node also asks for the idle looks and the sorry SAY_NO.
export async function startAutonomy(robotName, attemptId, head = false) {
    if (!AUTONOMY.ENABLED) return;
    const r = `/${robotName}`;
    // Inputs: lidar scan (navigation) and head yaw (qb_manager) for the visitor distance; move_base for the tour;
    // the speech2text node name the autonomy node expects as its bridge (production STT, speech2text_multilang.launch).
    const ready = [hasPublisher(`${r}/scan`), hasPublisher(`${r}/left/meas_neck_shaft`),
        `rosnode list | grep -qx ${r}/speech2text`,
        `timeout 3 rostopic echo -n1 ${r}/move_base/status >/dev/null 2>&1`].join(' && ');
    logStartupEvent(attemptId, 'startup.service', { stage: 'autonomy', outcome: 'dispatched' });
    sendLocalCommand(`${AUTONOMY_SETUP()} && export ROBOT_NAME=${robotName} && ` + waitThen(ready,
        toLog('autonomy', `roslaunch --wait adriano_autonomy autonomy.launch ${AUTONOMY.ARGS} enable_social_events:=${AUTONOMY.WAVE} enable_head_sorry:=${head} enable_head_idle_looks:=${head}`), 'autonomy'),
        { attemptId, stage: 'autonomy' });

    if (!AUTONOMY.WAVE) return;
    // Wave detector: frames (annotated_faces from face_recognition), detections, and the pose endpoint on adriano-desktop.
    const waveReady = [hasPublisher(`${r}/annotated_faces`), hasPublisher(`${r}/detections`),
        `timeout 3 bash -c "</dev/tcp/${AUTONOMY.FRAME_HOST}/${AUTONOMY.FRAME_PORT}" 2>/dev/null`].join(' && ');
    logStartupEvent(attemptId, 'startup.service', { stage: 'wave_detector', outcome: 'dispatched' });
    sendLocalCommand(`${AUTONOMY_SETUP()} && export ROBOT_NAME=${robotName} && ` + waitThen(waveReady,
        toLog('wave_detector', `roslaunch --wait adriano_autonomy wave_detection.launch enable:=true camera_frame:=zed_left_672x376 host:=${AUTONOMY.FRAME_HOST} port:=${AUTONOMY.FRAME_PORT}`), 'wave detector'),
        { attemptId, stage: 'wave_detector' });
}

// Pause, Home, Power Off and emergency: end the tour (its 10 Hz tick sends the move_base cancel), turn engagement off,
// then (unless keepNode) stop the nodes and their roslaunch parents. Safe to call when nothing runs.
// keepNode: Home keeps the node alive until DockStation is sent, because the tour then re-publishes the robot's
// pose on /initialpose (nav2points would otherwise assume the robot stands at Mostra1).
export async function stopAutonomy(robotName, keepNode = false) {
    if (!AUTONOMY.ENABLED) return;
    cancelTourStart();
    const r = `/${robotName}`;
    // The second pkill: a launch still waiting for its inputs (waitThen, up to 120 s) is a bash loop that ignores
    // SIGINT; left alive it would start the node after the pause (found by the sim, 2026-12-01). SIGTERM ends it.
    const kill = keepNode ? '' : `sleep 2; rosnode kill ${AUTONOMY.NODE} ${r}${AUTONOMY.DETECTOR}; pkill -INT -f "[r]oslaunch (--wait )?adriano_autonomy"; ` +
        `pkill -TERM -f "[s]eq 120.*roslaunch (--wait )?adriano_autonomy"; `;   // --wait since 2026-12-02: the old pattern no longer matched
    sendLocalCommand(`${AUTONOMY_SETUP()} && timeout 5 rostopic pub -1 ${r}${AUTONOMY.TOUR_TOPIC} std_msgs/String "data: stop"; ` +
        `timeout 5 rosservice call ${AUTONOMY.NODE}/enable_engagement false; ${kill}true`);
    await new Promise(r => setTimeout(r, keepNode ? 2000 : 4000));
}

// Settings "Start Tour" and the autostart with AUTONOMY.ENABLED: "start" to the autonomy node's tour, never the old tour.
// The tour refuses "start" while move_base runs a goal that is not its own (reason start_refused_another_goal_is_active,
// tour.py nav_status): after a full Start that is the startup drive to Mostra1. Measured 2026-12-01: the drive lasted
// more than the old 60 s retry window, so the autostart gave up. Now one "start" per round (one short command each):
// while that refusal holds, wait up to TOUR_START_WAIT_MS; other refusals or no status: TOUR_START_TRIES rounds, as before.
// The startup drive is never cancelled. The wait ends (no further "start") when keepWaiting() turns false or a tour stop
// bumps tourStartEpoch (Pausa, Torna in base, Power Off, emergency, the Navigazione menu), or a newer start begins.
// onWait runs once, when the wait begins. Returns true when the tour runs, false when it failed, null when cancelled.
const TOUR_STARTED = ['NAVIGATING', 'DWELL', 'RETRY'];
const TOUR_REFUSED_GOAL = 'start_refused_another_goal_is_active';
const TOUR_START_WAIT_MS = 300000;
const TOUR_START_TRIES = 18;
const TOUR_START_POLL_MS = 5000;
let tourStartEpoch = 0;
const cancelTourStart = () => { tourStartEpoch++; };

async function startAutonomyTour(robotName, attemptId, { keepWaiting = () => true, onWait = () => {} } = {}) {
    const epoch = ++tourStartEpoch;   // a newer start ends an older wait: one start loop at a time
    const r = `/${robotName}`;
    stopTour(robotName);   // the two tours must never run together
    const node = await waitForNodes([AUTONOMY.NODE], 180000);   // its launch waits up to 120 s for its inputs
    // A stop during that wait (Home, Navigazione, Pausa, battery) is a cancel, not a failure (no fallback, no popup).
    if (epoch !== tourStartEpoch || !keepWaiting()) {
        logStartupEvent(attemptId, 'tour.check', { stage: 'autonomy_node', outcome: 'cancelled' });
        return null;
    }
    logStartupEvent(attemptId, 'tour.check', { stage: 'autonomy_node', outcome: node.ready ? 'passed' : 'failed' });
    if (!node.ready) return false;
    const topic = `${r}${AUTONOMY.TOUR_TOPIC}`;
    logStartupEvent(attemptId, 'tour.phase', { stage: 'autonomy_tour_start', outcome: 'dispatched' });
    const deadline = Date.now() + TOUR_START_WAIT_MS;
    let st = null, tries = 0, waitingSince = null;
    for (let round = 0; ; round++) {
        if (epoch !== tourStartEpoch || !keepWaiting()) {
            logStartupEvent(attemptId, 'tour.check', { stage: 'autonomy_tour_start', outcome: 'cancelled',
                detail: waitingSince ? `after ${Math.round((Date.now() - waitingSince) / 1000)} s of waiting` : '' });
            return null;   // falsy: not started, but by the operator's choice (no failure popup)
        }
        const subscriber = round ? '' : `for i in $(seq 20); do ${hasSubscriber(topic)} && break; sleep 1; done; `;
        const res = await sendLocalCommand(`${AUTONOMY_SETUP()} && ${subscriber}` +
            `timeout 5 rostopic pub -1 ${topic} std_msgs/String "data: start" >/dev/null 2>&1; sleep 1; ` +
            `timeout 3 rostopic echo -n1 ${r}${AUTONOMY.TOUR_STATUS} 2>/dev/null | sed -n "/^data:/,/^---/p"; true`,
            { attemptId, stage: 'autonomy_tour_start' }, true);
        st = parseTourStatus(res && res.output);
        if (st && TOUR_STARTED.includes(st.state)) break;
        if (st && (st.go_home || st.reason === 'start_refused_going_home')) {   // battery go-home: never "start" again
            logStartupEvent(attemptId, 'tour.check', { stage: 'autonomy_tour_start', outcome: 'cancelled', detail: 'battery go-home' });
            return null;
        }
        if (st && st.reason === TOUR_REFUSED_GOAL && Date.now() < deadline) {
            if (waitingSince === null) {
                waitingSince = Date.now();
                logStartupEvent(attemptId, 'tour.wait', { stage: 'autonomy_tour_start', outcome: 'waiting',
                    detail: `another move_base goal is active (startup drive): up to ${TOUR_START_WAIT_MS / 1000} s` });
                onWait();
            }
            await new Promise(res => setTimeout(res, TOUR_START_POLL_MS));
            continue;
        }
        if (++tries >= TOUR_START_TRIES || (st && st.reason === TOUR_REFUSED_GOAL)) break;   // the second: wait timed out
        await new Promise(res => setTimeout(res, 1000));
    }
    const ok = !!(st && TOUR_STARTED.includes(st.state));
    if (waitingSince !== null) logStartupEvent(attemptId, 'tour.wait', { stage: 'autonomy_tour_start', outcome: ok ? 'ended' : 'timeout',
        detail: `${Math.round((Date.now() - waitingSince) / 1000)} s` });
    logStartupEvent(attemptId, 'tour.check', { stage: 'autonomy_tour_start', outcome: ok ? 'passed' : 'failed',
        detail: (st ? JSON.stringify(st) : 'no tour status').slice(0, 200) });
    return ok;
}

// Settings "Avvia il tour all'avvio" (tourAutostart, default ON): after a full Start or a Riprendi reaches WORK_MODE,
// the same path as Settings "Start Tour". Pure decision: null = start the tour, else the reason to skip.
export function tourAutostartSkip(enabled, setting, state, tourStatus, needCharge = false) {
    if (!enabled) return 'autonomy_off';
    if (setting === false) return 'switch_off';
    if (state.pipelineState != STATE.WORK_MODE) return 'not_work_mode';
    if (state.startMode && state.startMode !== 'full' && state.startMode !== 'tour') return `mode_${state.startMode}`;
    if (tourStatus && TOUR_DRIVING.includes(tourStatus.state)) return `tour_${tourStatus.state}`;
    if (tourStatus && tourStatus.go_home) return 'tour_going_home';   // HOME after a battery return (2026-12-01)
    if (needCharge) return 'need_charge';
    return null;
}

// Never throws (it runs detached). It waits for the startup drive (startAutonomyTour); the wait ends on Pausa, Home,
// Stop, a pipeline state other than WORK_MODE, or the switch turned off.
// Returns true (tour runs), false (it failed) or null (skipped or cancelled).
async function autoStartTour(ws, state, robotName, attemptId) {
    try {
    const st = AUTONOMY.ENABLED ? await readTourStatus(robotName) : null;
    const skip = tourAutostartSkip(AUTONOMY.ENABLED, getSetting('tourAutostart'), state, st, batteryMonitor.getNeedCharge());
    if (skip) {
        if (AUTONOMY.ENABLED) logStartupEvent(attemptId, 'tour.autostart', { outcome: 'skipped', detail: skip });
        return null;
    }
    logStartupEvent(attemptId, 'tour.autostart', { outcome: 'dispatched' });
    const keepWaiting = () => !tourAutostartSkip(true, getSetting('tourAutostart'), state, null, batteryMonitor.getNeedCharge());
    const ok = await startAutonomyTour(robotName, attemptId, { keepWaiting });
    if (ok) setStartMode(ws, state, 'tour');
    logStartupEvent(attemptId, 'tour.autostart', { outcome: ok ? 'passed' : ok === null ? 'cancelled' : 'failed' });
    return ok === null ? null : !!ok;
    } catch (error) {
        logStartupEvent(attemptId, 'tour.autostart', { outcome: 'failed', detail: String(error && error.message).slice(0, 200) });
        return false;
    }
}

// --------------------- NAVIGAZIONE menu (direct targets, base PC) --------------------------------- //
// nav2points handles target_location inside its subscriber callback for the whole drive, so a new target waits
// until the current drive ends. Since 2026-11-30 it stops (no retry) when its move_base goal is PREEMPTED or
// RECALLED. So every command first cancels the move_base goal, waits 2 s (nav2points checks at 1 Hz), then acts.
// With AUTONOMY.ENABLED the autonomy tour gets "stop" first, so the tour and a direct target never drive together.
// No single quotes: the same strings must also survive bash -c '...'.
const NAV_STOP = r => (AUTONOMY.ENABLED ? `timeout 5 rostopic pub -1 ${r}${AUTONOMY.TOUR_TOPIC} std_msgs/String "data: stop"; ` : '') +
    `timeout 5 rostopic pub -1 ${r}/move_base/cancel actionlib_msgs/GoalID "{}"`;
export const navCommands = {
    stop: robotName => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${NAV_STOP(`/${robotName}`)}`,
    go: (robotName, target) => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${NAV_STOP(`/${robotName}`)}; ` +
        `${HANDSHAKE_CLEAR(`/${robotName}`)}; sleep 2; timeout 10 rostopic pub -1 /${robotName}/target_location std_msgs/String "data: ${target}"`,
    // "Sono a <stop>": stop everything, set the AMCL pose to that stop (covariance as nav2points), clear the costmaps.
    // The robot does not move. Stamp 0: AMCL then uses the latest transform.
    relocalize: (robotName, name) => {
        const p = NAVIGATION_POSES[name];
        const cov = Array.from({ length: 36 }, (_, i) => (i % 7 === 0 ? 0.1 : 0)).join(', ');
        return `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${NAV_STOP(`/${robotName}`)}; sleep 1; ` +
            `timeout 5 rostopic pub -1 /initialpose geometry_msgs/PoseWithCovarianceStamped "{header: {frame_id: map}, ` +
            `pose: {pose: {position: {x: ${p.x}, y: ${p.y}, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: ${p.qz}, w: ${p.qw}}}, ` +
            `covariance: [${cov}]}}"; sleep 1; timeout 10 rosservice call /${robotName}/move_base/clear_costmaps`;
    },
    // "Sblocca e riprova": stop, clear the costmaps (obstacles that are gone), then the last target again.
    unstuck: (robotName, target) => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${NAV_STOP(`/${robotName}`)}; ` +
        `${HANDSHAKE_CLEAR(`/${robotName}`)}; ` +
        `timeout 10 rosservice call /${robotName}/move_base/clear_costmaps; sleep 2; ` +
        `timeout 10 rostopic pub -1 /${robotName}/target_location std_msgs/String "data: ${target}"`,
    // Four readings in parallel (each 3 s max, /grep-command allows 5 s), one prefixed line each:
    // MB = last move_base goal (id, status code, text), GR = nav2points goal_reached, TOUR = tour/status (latched;
    // several TOUR lines: rostopic echo wraps the long JSON string, parseTourStatus joins them),
    // AMCL = amcl_pose covariance (AMCL publishes only after it updates, so nothing while the robot stands still).
    status: robotName => `${ROS_COMMANDS.SETUP} && R=/${robotName}; ` +
        `{ timeout 3 rostopic echo -n1 $R/amcl_pose/pose/covariance 2>/dev/null | head -1 | sed "s/^/AMCL /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R/move_base/status 2>/dev/null | grep -E "^      id:|^    status: [0-9]|^    text:" | tail -3 | sed "s/^ */MB /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R/goal_reached 2>/dev/null | grep "^data:" | sed "s/^/GR /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R${AUTONOMY.TOUR_STATUS} 2>/dev/null | sed -n "/^data:/,/^---/p" | grep -v "^---" | sed "s/^/TOUR /"; } & wait`
};

function setNav(ws, state, data) {
    Object.assign(state, data);
    ws.send(JSON.stringify({ type: 'stateUpdate', data }));
}

// Direct target. Only in WORK_MODE after a full or tour start (navigation runs; not static, balance or paused).
export async function navigateTo(ws, state, robotName, target, attemptId = newStartupAttemptId()) {
    if (!NAVIGATION_TARGETS.includes(target)) return false;   // also keeps the shell command to known words
    if (state.pipelineState != STATE.WORK_MODE || (state.startMode && state.startMode !== 'full' && state.startMode !== 'tour')) return false;
    cancelHome();   // only a target that is sent ends a Home's wait
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }   // old tour nodes (harmless if absent)
    cancelTourStart();   // these commands send the tour "stop" (NAV_STOP): no waiting "start" after them
    setNav(ws, state, { navTarget: target, navMode: 'going', navSeq: nextNavSeq(state) });
    logStartupEvent(attemptId, 'nav.target', { outcome: 'dispatched', detail: target });
    return sendCommand(navCommands.go(robotName, target), { attemptId, stage: 'nav_target' });
}

// Pausa and Interrompi both cancel the goal (nav2points has no pause). Pausa keeps the target for Riprova.
export async function stopNavigation(ws, state, robotName, mode, attemptId = newStartupAttemptId()) {
    cancelHome();
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    setNav(ws, state, { navMode: mode, navSeq: nextNavSeq(state) });
    logStartupEvent(attemptId, 'nav.stop', { outcome: 'dispatched', detail: mode });
    return sendCommand(navCommands.stop(robotName), { attemptId, stage: 'nav_stop' });
}

// "Sono a <stop>": manual relocalization. No motion; the tour and any goal stop first.
export async function relocalizeAt(ws, state, robotName, name, attemptId = newStartupAttemptId()) {
    if (!NAVIGATION_POSES[name]) return false;
    if (state.pipelineState != STATE.WORK_MODE && state.pipelineState != STATE.PAUSED) return false;
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    cancelHome();
    setNav(ws, state, { navMode: 'interrupt', navSeq: nextNavSeq(state) });
    logStartupEvent(attemptId, 'nav.relocalize', { outcome: 'dispatched', detail: name });
    return sendCommand(navCommands.relocalize(robotName, name), { attemptId, stage: 'nav_relocalize' });
}

// "Sblocca e riprova": clear the costmaps, then the last target again (same guards as a target).
export async function unstuckNavigation(ws, state, robotName, attemptId = newStartupAttemptId()) {
    const target = state.navTarget;
    if (!NAVIGATION_TARGETS.includes(target)) return false;
    if (state.pipelineState != STATE.WORK_MODE || (state.startMode && state.startMode !== 'full' && state.startMode !== 'tour')) return false;
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    cancelHome();
    setNav(ws, state, { navMode: 'going', navSeq: nextNavSeq(state) });
    logStartupEvent(attemptId, 'nav.unstuck', { outcome: 'dispatched', detail: target });
    return sendCommand(navCommands.unstuck(robotName, target), { attemptId, stage: 'nav_unstuck' });
}

// Riprova: the last target again.
export async function retryNavigation(ws, state, robotName) {
    return state.navTarget ? navigateTo(ws, state, robotName, state.navTarget) : false;
}

// --------------------- PROCEDURES --------------------------------- //
async function stopRobot(ws, attemptId) {

    stopPowerMonitor(); // Need max. 1500 ms to close
    if (AUTONOMY.ENABLED) await stopAutonomy(await getRobotName());
    await stopHead(await getRobotName());   // head to the centre before every node is killed

    // Kill everything
    logStartupEvent(attemptId, 'shutdown.phase', { stage: 'cleanup', outcome: 'dispatched' });
    sendCommand(ROS_COMMANDS.CLEANUP, { attemptId, stage: 'cleanup' });

    // Popup - Wait nodes have been killed
    await showSyncedPopup(ws, {
        title: 'Spegnimento di Adriano',
        text: "Adriano si sta disattivando. Attendi…",
        icon: 'warning',
        showCancelButton: false,
        allowOutsideClick: false,
        allowEscapeKey: false,
        timer: 18000,           // 18 sec. to be sure nodes have been killed
        timerProgressBar: true,
        showConfirmButton: false
    });  

    sendCommand(ROS_COMMANDS.CLEAR_LOG);
}

async function deactivateRobot(ws) {

    stopPowerMonitor(); // Need max. 1500 ms to close

    // Emergency: kill everything at once; no wait for the autonomy stop (CLEANUP's rosnode kill -a ends its nodes too).
    if (AUTONOMY.ENABLED) getRobotName().then(name => stopAutonomy(name));
    sendCommand(ROS_COMMANDS.CLEANUP);
    
    // Popup - Wait nodes have been killed
    await showSyncedPopup(ws, {
        title: 'Spegnimento di Adriano',
        text: "Adriano si sta disattivando. Attendi…",
        icon: 'warning',
        showCancelButton: false,
        allowOutsideClick: false,
        allowEscapeKey: false,
        timer: 18000,           // 18 sec. to be sure nodes have been killed
        timerProgressBar: true,
        showConfirmButton: false
    });  

    sendCommand(ROS_COMMANDS.CLEAR_LOG);
}

// P0-5 (audit 2026-12-03): launches still waiting for a master (roslaunch --wait) survive an emergency or a failed
// Riprendi / Home and joined the next Avvia's master before the IMU check and the warnings. Avvia now ends them first,
// on the base and on the vision PC. Owner's condition: kill only what cannot make the robot move by being killed.
// - Only with no master (its port refuses the connection): a launch waiting for a master has then started no node.
// - roslaunch starts its nodes as its own child processes, each with a "__name:=" argument, and only after the
//   master answers (wait_for_master loop in roslaunch's _launch_master runs before any node is spawned).
//   A matching process is killed only when no descendant of it carries "__name:=": a waiting roslaunch, its
//   bash wrapper, or a waitThen loop (autonomy) that has not launched yet. A roslaunch parent of live nodes, or a
//   wrapper above one, is never touched, also when its master is gone. The whole command line is read from
//   /proc/<pid>/cmdline: "ps -o args=" cuts it at $COLUMNS (80), and a long node line lost its __name:= (review 2026-12-03).
// INT for roslaunch (KeyboardInterrupt), TERM for the bash wrappers (they ignore INT). No single quotes (bash -c '...').
// The master check (review defect 2): a TCP connect to the master's host and port from ROS_MASTER_URI. Connected:
// master_up, nothing killed. No answer within 2 s (exit 124: hung or slow master, slow network): master_unknown,
// nothing killed. Only a connection that fails at once (refused, no route) means "no master" and allows the kill.
export const KILL_WAITING_LAUNCHES = 'hp=${ROS_MASTER_URI#*://}; hp=${hp%%/*}; if [ -z "${hp%%:*}" ]; then rc=124; else timeout 2 bash -c "</dev/tcp/${hp%%:*}/${hp##*:}" 2>/dev/null; rc=$?; fi; ' +
    'if [ $rc -eq 0 ]; then echo waiting_launches=master_up; elif [ $rc -eq 124 ]; then echo waiting_launches=master_unknown; else ' +
    'has_node() { for c in $(pgrep -P $1); do tr "\\0" " " < /proc/$c/cmdline 2>/dev/null | grep -q "__name:=" && return 0; has_node $c && return 0; done; return 1; }; ' +
    'n=0; for p in $(pgrep -f "[r]oslaunch --wait"); do has_node $p || { kill -INT $p 2>/dev/null; kill -TERM $p 2>/dev/null; n=$((n+1)); }; done; ' +
    'echo waiting_launches_killed=$n; fi';

async function killWaitingLaunches(attemptId) {
    let base = 'no_answer';
    try {
        const r = await fetch('/grep-command', { method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ command: `${ROS_COMMANDS.SETUP} && ${KILL_WAITING_LAUNCHES}` }) });
        if (r.ok) base = String((await r.json()).output || '').trim();
    } catch (error) { /* base not reachable: roscore below fails and says so */ }
    const res = await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && ${KILL_WAITING_LAUNCHES}`, { attemptId, stage: 'kill_waiting_launches' }, true);
    const vision = String((res && res.output) || 'no_answer').trim();
    logStartupEvent(attemptId, 'startup.phase', { stage: 'kill_waiting_launches', outcome: 'completed', detail: `base ${base}; vision ${vision}` });
}

async function checkForPowerOn(ws, robotName){

    // Wait for Power Alert Trigger before moving
    const powerIsOn = await waitForPowerAlertTrigger(ws, true);
    if (!powerIsOn) {
        return false;
    }

    return true;
}

export async function activateRobotProcedures(ws, robotName, attemptId, stale = () => false) {
    powerOnChecked = false;
    await killWaitingLaunches(attemptId);
    logStartupEvent(attemptId, 'startup.phase', { stage: 'roscore', outcome: 'dispatched' });
    const roscoreAccepted = await sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.ROSCORE}`,
        { attemptId, stage: 'roscore' });
    if (!roscoreAccepted) return false;
    const masterReady = await waitForNodes(['/rosout'], 15000);
    logStartupEvent(attemptId, 'startup.check', { stage: 'ros_master', outcome: masterReady.ready ? 'passed' : 'failed' });
    if (!masterReady.ready) return false;
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)
    logStartupEvent(attemptId, 'startup.phase', { stage: 'usb_detector', outcome: 'dispatched' });
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.USB_DETECTOR}`,
        { attemptId, stage: 'usb_detector' });
    await new Promise(r => setTimeout(r, 2000));
    sendCommand(ROS_COMMANDS.CLEAR_LOG);
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)
    
    // Initialize IMU
    logStartupEvent(attemptId, 'startup.phase', { stage: 'imu', outcome: 'checking' });
    const imuInitialized = await initializeIMU(ws, robotName, attemptId);
    logStartupEvent(attemptId, 'startup.check', { stage: 'imu_first', outcome: imuInitialized ? 'passed' : 'failed' });
    if (!imuInitialized) {
        sendCommand(ROS_COMMANDS.CLEAR_LOG);
        await new Promise(r => setTimeout(r, 2000));
        
        // Try once again
        const imuInitRetry = await initializeIMU(ws, robotName, attemptId);
        logStartupEvent(attemptId, 'startup.check', { stage: 'imu_retry', outcome: imuInitRetry ? 'passed' : 'failed' });
        if (!imuInitRetry){
            return false;
        }
    }

    // Check For Power ON
    const checkPowerON = await checkForPowerOn(ws, robotName);
    logStartupEvent(attemptId, 'startup.check', { stage: 'power_on', outcome: checkPowerON ? 'passed' : 'failed' });
    if (!checkPowerON) {
        return false;
    }
    powerOnChecked = true;   // from here on an emergency level in ACTIVATE_ROBOT is a real press (power monitor)

    // Docking Backward
    const backwardComplete =  await handleDockingMovement(ws, robotName, "backward", 0.5, attemptId, stale);
    logStartupEvent(attemptId, 'startup.check', { stage: 'docking_backward', outcome: backwardComplete ? 'reported_complete' : 'failed' });
    if (!backwardComplete) {
        return false;
    }

    return true;
}

// Settings > Movimento "Head movements": the face tracker keeps detecting faces but stops moving
// the head while auto_mode_status is false. Latched for 30 s, so a face tracker that starts within
// that time still receives it (it starts with head motion on). Not awaited.
// Settings > Comunicazione sound switches -> /<robot>/sounds/<name>. The speech node re-reads them every 2 s,
// so a toggle works at once and the values set before a speech launch hold from its first beep.
const SOUND_PARAMS = { vadBeep: 'vad_beep', wakeBeep: 'wake_beep', statusSounds: 'status' };
export function soundParamsCmd(robotName) {
    return Object.entries(SOUND_PARAMS).map(([key, name]) =>
        `rosparam set /${robotName}/sounds/${name} ${getSetting(key) === false ? 'false' : 'true'}`).join('; ') + '; ';
}
export function applySounds(robotName) {
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && timeout 20 bash -c '${soundParamsCmd(robotName)}'`);
}

// With the head controller (HEAD_STACK) the same switch arms / disarms its arbiter (the head then holds still).
export function applyHeadMotion(robotName, enabled) {
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ` +
        `(timeout 5 rosservice call /${robotName}/head_attention/arbiter/enable "data: ${enabled}" >/dev/null 2>&1 &) ; ` +
        `timeout 30 rostopic pub -l /${robotName}/face_tracking/auto_mode_status std_msgs/Bool "data: ${enabled}"`);
}

// Settings > Movimento "Movimenti spontanei della testa" (headIdle) with "Head movements" on; never in the static mode.
export const headStackOn = mode => mode !== 'static' && getSetting('headMotion') !== false && getSetting('headIdle') !== false;

// Start / Riprendi: face detection and head motion. A miss is logged, not fatal (as face_tracking before).
// behaviour: the standalone idle-look node, only when the autonomy node (same policy built in) does not run.
async function startHead(robotName, attemptId, mode, behaviour) {
    const local = `${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && `;
    if (!headStackOn(mode)) {
        // Head-motion setting first (latched); the head stays still in the static mode whatever the setting.
        if (mode === 'static' || !getSetting('headMotion')) applyHeadMotion(robotName, false);
        logStartupEvent(attemptId, 'startup.service', { stage: 'face_tracking', outcome: 'dispatched' });
        sendLocalCommand(local + LAUNCH_COMMANDS.FACE_TRACKING, { attemptId, stage: 'face_tracking' });
        await checkOptionalNode(attemptId, 'face_tracking', `/${robotName}/face_tracker`);
        return;
    }
    logStartupEvent(attemptId, 'startup.service', { stage: 'head_stack', outcome: 'dispatched', detail: `behaviour=${behaviour}` });
    sendLocalCommand(local + LAUNCH_COMMANDS.FACE_RECOGNITION_LOG, { attemptId, stage: 'face_recognition' });
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && bash ${HEAD_STACK.SCRIPT} base-start`,
        { attemptId, stage: 'head_base' });
    sendLocalCommand(local + `bash ${HEAD_STACK.SCRIPT} vision-start${behaviour ? ' behaviour' : ''}`, { attemptId, stage: 'head_vision' });
    await checkOptionalNode(attemptId, 'face_recognition', `/${robotName}/face_recognition`);
    for (const n of HEAD_STACK.NODES) await checkOptionalNode(attemptId, 'head_stack', `/${robotName}${n}`);
}

// Pausa / Home: head to the centre, then every head-controller node off. Harmless when it does not run.
// Resolves when the script ends (about 6 s).
export function stopHead(robotName) {
    return sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && bash ${HEAD_STACK.SCRIPT} stop`,
        undefined, true);
}

// Settings > Movimento "Gestures" also covers the breathing rosbag, which moves the body.
function startBreath(robotName, attemptId) {
    if (!getSetting('gestures')) {
        logStartupEvent(attemptId, 'startup.service', { stage: 'breath', outcome: 'skipped', detail: 'gestures=false' });
        return false;
    }
    logStartupEvent(attemptId, 'startup.service', { stage: 'breath', outcome: 'dispatched' });
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.BREATH}`,
        { attemptId, stage: 'breath' });
    return true;
}

export function startBreathNow(robotName) {
    return startBreath(robotName, newStartupAttemptId());
}

// Settings > Comunicazione "Restart speech": stop both speech nodes, launch both, wait until both run.
// WORK_MODE only (audit 2026-12-03, P0-7): in PAUSED it brought back a robot that listens and answers.
export async function restartSpeech(ws, robotName, state) {
    const attemptId = newStartupAttemptId();
    if (!state || state.pipelineState != STATE.WORK_MODE) {
        logStartupEvent(attemptId, 'speech.restart', { outcome: 'refused', pipelineState: state && state.pipelineState });
        return false;
    }
    logStartupEvent(attemptId, 'speech.restart', { outcome: 'dispatched' });
    const stale = beginProcedure(attemptId);   // review defect 11: an emergency stops its launches (they carry attemptId)
    showLoading(true);
    try {
        sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && rosnode kill /${robotName}/speech2text /${robotName}/text2speech`);
        await new Promise(r => setTimeout(r, 3000));
        if (abortedByEmergency(stale, attemptId, ws, state)) return false;
        await startAudio(ws, robotName, attemptId);
        return await ensureSpeechReady(robotName, attemptId);
    } finally {
        showLoading(false);
    }
}

export function stopBreath(robotName) {
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_BREATH}`);
}

function setStartMode(ws, state, mode) {
    state.startMode = mode;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { startMode: mode } }));
}

// Tour nodes only (the robot must already be in WORK_MODE after a full start).
async function launchTourNodes(robotName, attemptId) {
    const [obstacles, navServer, stateMachine] = LAUNCH_COMMANDS.TOUR_NODES.map(n => `/${robotName}${n}`);
    logStartupEvent(attemptId, 'tour.phase', { stage: 'tour_navigation', outcome: 'dispatched' });
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.TOUR_NAVIGATION}`,
        { attemptId, stage: 'tour_navigation' });
    const nav = await waitForNodes([obstacles, navServer], 30000);
    logStartupEvent(attemptId, 'tour.check', { stage: 'tour_navigation', outcome: nav.ready ? 'passed' : 'failed', detail: nav.missing.join(',') });
    if (!nav.ready) return false;
    logStartupEvent(attemptId, 'tour.phase', { stage: 'tour_state_machine', outcome: 'dispatched' });
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.TOUR_STATE_MACHINE}`,
        { attemptId, stage: 'tour_state_machine' });
    const sm = await waitForNodes([stateMachine], 30000);
    logStartupEvent(attemptId, 'tour.check', { stage: 'tour_state_machine', outcome: sm.ready ? 'passed' : 'failed', detail: sm.missing.join(',') });
    return sm.ready;
}

// Pause, Home and the emergency button stop the tour: its state machine drives the robot.
export function stopTour(robotName) {
    const nodes = LAUNCH_COMMANDS.TOUR_NODES.map(n => `/${robotName}${n}`).join(' ');
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill ${nodes}`);
}

// Start Tour: full start first when the robot is off, otherwise only the tour nodes.
export async function startTour(ws, state, robotName, attemptId = newStartupAttemptId()) {
    if (state.pipelineState != STATE.WORK_MODE) {
        const on = await robotPowerOnClick(ws, state, robotName, attemptId, 'full', false);   // its tour start is below
        if (!on) return on;   // null: refused for low battery (popup already shown)
    }
    showLoading(true);
    try {
        if (AUTONOMY.ENABLED) {
            // New tour (autonomy node, started by the full start). The old tour never starts.
            // During the startup drive the start waits (up to 5 min): the button is released when the wait begins,
            // so Pausa and Home stay usable; the result then comes later (startup log, a popup on failure).
            return await new Promise(resolve => {
                let released = false;
                const onWait = () => { released = true; showLoading(false); resolve(true); };
                startAutonomyTour(robotName, attemptId, { keepWaiting: () => state.pipelineState == STATE.WORK_MODE, onWait })
                    .then(ok => {
                        if (ok) setStartMode(ws, state, 'tour');
                        if (released && ok === false && state.pipelineState == STATE.WORK_MODE) showSyncedPopup(ws, { title: 'Start Tour',
                            text: 'The tour did not start. See Settings > Generale > Startup log.', icon: 'error' });
                        resolve(!!ok);
                    }, () => resolve(false));
            });
        }
        const ok = await launchTourNodes(robotName, attemptId);
        if (ok) setStartMode(ws, state, 'tour');
        else stopTour(robotName);
        return ok;
    } finally {
        showLoading(false);
    }
}

// Face tracking and breath are not required for WORK_MODE: log a miss, do not abort.
async function checkOptionalNode(attemptId, stage, node) {
    const check = await waitForNodes([node], 15000);
    logStartupEvent(attemptId, 'startup.check', { stage, outcome: check.ready ? 'passed' : 'failed', detail: node });
}

const SPEECH_SERVICES = [
    { stage: 'tts', node: 'text2speech', launch: 'TTS' },
    { stage: 'stt', node: 'speech2text', launch: 'STT2' }
];

// Wait for TTS and STT; relaunch only the missing ones once. Launches are not awaited:
// /execute-local answers only when roslaunch exits.
export async function ensureSpeechReady(robotName, attemptId) {
    const nodeOf = s => `/${robotName}/${s.node}`;
    const nodes = SPEECH_SERVICES.map(nodeOf);
    let check = await waitForNodes(nodes, 30000);
    if (!check.ready) {
        for (const s of SPEECH_SERVICES.filter(s => check.missing.includes(nodeOf(s)))) {
            logStartupEvent(attemptId, 'startup.service', { stage: s.stage, outcome: 'relaunched' });
            sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${s.launch === 'STT2' ? soundParamsCmd(robotName) : ''}${LAUNCH_COMMANDS[s.launch]}`,
                { attemptId, stage: s.stage });
        }
        check = await waitForNodes(nodes, 30000);
    }
    logStartupEvent(attemptId, 'startup.check', {
        stage: 'speech', outcome: check.ready ? 'passed' : 'failed', detail: check.missing.join(',')
    });
    return check.ready;
}

// "Start without motion": roscore, face tracking, TTS and STT only. No IMU, wheels, body
// activation, backward move, breath or navigation, so the robot can be tested while it must not move.
async function staticProcedures(ws, robotName, attemptId) {
    await killWaitingLaunches(attemptId);
    logStartupEvent(attemptId, 'startup.phase', { stage: 'roscore', outcome: 'dispatched', detail: 'mode=static' });
    const accepted = await sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.ROSCORE}`,
        { attemptId, stage: 'roscore' });
    if (!accepted) return false;
    const master = await waitForNodes(['/rosout'], 15000);
    logStartupEvent(attemptId, 'startup.check', { stage: 'ros_master', outcome: master.ready ? 'passed' : 'failed' });
    if (!master.ready) return false;
    await new Promise(r => setTimeout(r, 5000));
    // Head motion stays off in this mode whatever the setting: the head is a motor too.
    await startHead(robotName, attemptId, 'static', false);
    await startAudio(ws, robotName, attemptId);
    return ensureSpeechReady(robotName, attemptId);
}

// The startup drive to Mostra1. The goal used to be lost: "rostopic pub -1" stays connected ~3 s, and nav2points
// subscribes later than that. Wait (up to 120 s, on the base) until nav2points listens and move_base runs, then publish.
const startupDriveCommand = (robotName, stopFirst = false) => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${stopFirst ? `${NAV_STOP(`/${robotName}`)}; sleep 2; ` : ''}for i in $(seq 120); do rostopic info /${robotName}/target_location 2>/dev/null | sed -n '/Subscribers:/,$p' | grep -q '/' && timeout 3 rostopic echo -n1 /${robotName}/move_base/status >/dev/null 2>&1 && break; sleep 1; done; rostopic pub -1 /${robotName}/target_location std_msgs/String "data: '${LAUNCH_COMMANDS.TARGET_LOC}'"`;
let startupDriveSkipped = false;   // this Start left the drive to Mostra1 to the tour (7b83e8a)

// P0-6 (audit 2026-12-03): since 7b83e8a a Start with the tour autostart sends no drive to Mostra1. When the tour then
// fails to start, the robot stayed 0.5 m from the dock with no message. Now: a popup, then the old startup drive.
// Only after a real failure (false), not after a cancel (null: Pausa, Home, Stop, switch off) or an emergency.
async function startupDriveFallback(ws, state, robotName, attemptId, stale) {
    // Review defect 8: a newer tour start, Pausa, Home or Navigazione (tourStartEpoch changed) also cancels it.
    const epoch = tourStartEpoch;
    const blocked = () => stale() || epoch !== tourStartEpoch || state.pipelineState != STATE.WORK_MODE || homeRunning || batteryMonitor.getNeedCharge();
    if (!startupDriveSkipped || blocked()) return false;
    startupDriveSkipped = false;
    logStartupEvent(attemptId, 'tour.fallback', { stage: 'target_location', outcome: 'dispatched' });
    await showSyncedPopup(ws, {
        title: 'Il tour non è partito',
        text: `Adriano va a ${LAUNCH_COMMANDS.TARGET_LOC} senza il tour. Libera lo spazio. Dettagli: Impostazioni > Generale > Startup log.`,
        icon: 'warning', timer: 8000, timerProgressBar: true, showConfirmButton: false, allowOutsideClick: false, allowEscapeKey: false
    });
    if (blocked()) return false;   // Pausa, Home, low battery or emergency during the popup
    // Review defect 8: stop the tour (it may still start late) and cancel move_base first, as navCommands.go does.
    return sendCommand(startupDriveCommand(robotName, true), { attemptId, stage: 'target_location' });
}

export async function standUpProcedures(ws, robotName, attemptId, { navigation = true } = {}) {

    // Initialize system (activates wheels and arms (activation e movement))
    logStartupEvent(attemptId, 'startup.phase', { stage: 'system', outcome: 'checking' });
    const systemInitialized = await initializeSystem(ws, robotName, attemptId);
    logStartupEvent(attemptId, 'startup.check', { stage: 'system', outcome: systemInitialized ? 'passed' : 'failed' });
    if (!systemInitialized) {
        return false;
    }

    // Activate all remaining additional nodes

    // Start Pilot
    logStartupEvent(attemptId, 'startup.service', { stage: 'pilot', outcome: 'dispatched' });
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.PILOT}`,
        { attemptId, stage: 'pilot' });

    // Start FACE EXPRESSION
    logStartupEvent(attemptId, 'startup.service', { stage: 'face_expression', outcome: 'dispatched' });
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.FACE_EXPRESSION}`,
        { attemptId, stage: 'face_expression' });

    // Face detection and head motion: face_tracking.launch, or the head controller (HEAD_STACK).
    await startHead(robotName, attemptId, navigation ? 'full' : 'balance', !(navigation && AUTONOMY.ENABLED));

    // Start Audio Services
    await startAudio(ws, robotName, attemptId);

    // Start Breath Rosbag
    if (startBreath(robotName, attemptId)) await checkOptionalNode(attemptId, 'breath', `/${robotName}${LAUNCH_COMMANDS.BREATH_NODE}`);

    // STT and TTS must be up before WORK_MODE (11 Nov: WORK_MODE was reported with STT dead).
    if (!(await ensureSpeechReady(robotName, attemptId))) return false;

    // "Balance only" start: the robot stands and balances, no navigation and no drive to the target.
    if (!navigation) {
        logStartupEvent(attemptId, 'startup.service', { stage: 'navigation', outcome: 'skipped', detail: 'mode=balance' });
        return true;
    }

    // Start Navigation
    logStartupEvent(attemptId, 'startup.service', { stage: 'navigation', outcome: 'dispatched' });
    const navigationAccepted = await sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.NAVIGATION}`,
        { attemptId, stage: 'navigation' });
    if (!navigationAccepted) return false;
    const navigationReady = await waitForNodes([
        `/${robotName}/move_base`, `/${robotName}/navigation`
    ], 20000);
    logStartupEvent(attemptId, 'startup.check', {
        stage: 'navigation_node', outcome: navigationReady.ready ? 'passed' : 'failed',
        detail: navigationReady.missing.join(',')
    });
    if (!navigationReady.ready) return false;

    // Send to Target Location. Owner 2026-12-03: with the tour autostart, the drive to Mostra1 is the first station of
    // the tour, not a separate drive before it (the tour refused its start for the whole of that drive). Same
    // conditions as tourAutostartSkip; without the autostart the robot drives to the target as before.
    const tourDrives = AUTONOMY.ENABLED && getSetting('tourAutostart') !== false && !batteryMonitor.getNeedCharge();
    startupDriveSkipped = tourDrives;
    if (tourDrives) {
        logStartupEvent(attemptId, 'startup.service', { stage: 'target_location', outcome: 'skipped', detail: 'tour_autostart' });
    } else {
        logStartupEvent(attemptId, 'startup.service', { stage: 'target_location', outcome: 'dispatched' });
        const targetAccepted = await sendCommand(startupDriveCommand(robotName), { attemptId, stage: 'target_location' });
        if (!targetAccepted) return false;
        await new Promise(r => setTimeout(r, 4000));
    }

    // Autonomy last, full mode only: it waits on the vision for scan, head yaw, speech2text and move_base before it starts.
    lastTourStatus = null; tourHomeDeadline = null; tourHomeDone = false; tourHomeRetry = false;
    await startAutonomy(robotName, attemptId, headStackOn('full'));

    return true;
}


export async function reStartAudio(ws, robotName) {
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.TTS}`);
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${soundParamsCmd(robotName)}${LAUNCH_COMMANDS.STT2}`);
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)

    return true;
}

export async function startAudio(ws, robotName, attemptId) {
    if (attemptId) logStartupEvent(attemptId, 'startup.service', { stage: 'tts', outcome: 'dispatched' });
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.TTS}`,
        { attemptId, stage: 'tts' });
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)
    
    if (attemptId) logStartupEvent(attemptId, 'startup.service', { stage: 'stt', outcome: 'dispatched' });
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${soundParamsCmd(robotName)}${LAUNCH_COMMANDS.STT2}`,
        { attemptId, stage: 'stt' });
    await new Promise(r => setTimeout(r, 5000));  // 2000 -> 5000 ms (2026-11-11: let roscore/IMU/TTS settle)

    
    return true;
}

export async function stopAudio(ws, robotName){
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.KILL_SPEECH}`);
    await new Promise(r => setTimeout(r, 2000));
  
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_TTS}`);
    await new Promise(r => setTimeout(r, 2000));

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_STT}`);
    await new Promise(r => setTimeout(r, 2000));

    return true;
}

export async function stopRobotMovement(ws, robotName){
    // Kill all movement and tracking nodes

    // Stop Pilot
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_PILOT.R_CTRL} /${robotName}${LAUNCH_COMMANDS.STOP_PILOT.L_CTRL} /${robotName}${LAUNCH_COMMANDS.STOP_PILOT.INBOUND} /${robotName}${LAUNCH_COMMANDS.STOP_PILOT.SOCKET}`);
    await new Promise(r => setTimeout(r, 3000));

    // Stop Body Movement
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.R_ARM} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.L_ARM} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.HEAD} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.R_MAIN} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.L_MAIN} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_MOVEMENT.PITCH}`);
    await new Promise(r => setTimeout(r, 3000));

    // Stop Body Activation
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_BODY_ACTIVATION.R_ARM} /${robotName}${LAUNCH_COMMANDS.STOP_BODY_ACTIVATION.L_ARM}`);
    await new Promise(r => setTimeout(r, 3000));
    
    // Stop Breath Rosbag
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_BREATH}`);
    await new Promise(r => setTimeout(r, 3000));

    // Stop Audio Services
    stopAudio(ws, robotName);
    await new Promise(r => setTimeout(r, 3000));

    // Stop Additional Nodes
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_EXPRESSION}`);
    await new Promise(r => setTimeout(r, 3000));
  
    // Stop Navigation
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.AMCL} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.MOVE_BASE} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.MAP_SERVER} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.MAP_SERVER_OBSTACLE} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.LIDAR} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.NAVIGATION} /${robotName}${LAUNCH_COMMANDS.STOP_NAVIGATION.VIS_ROBOT}`);
    await new Promise(r => setTimeout(r, 4000));

    return true;
}

// home: { attemptId, stale } from robotHomeClick (emergency guard, P0-4). Returns false when an emergency came.
export async function goHomeProcedures(ws, robotName, sendDock = true, battery = false, { attemptId, stale = () => false, state, home } = {}) {

    // No drive with the arm out (HANDSHAKE_CLEAR). After sayTiredBeforeHome the status is final: no wait.
    await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && ( ${HANDSHAKE_CLEAR(`/${robotName}`)} )`, { attemptId, stage: 'home_handshake' }, true);
    if (stale()) return false;
    if (battery && AUTONOMY.ENABLED) return batteryHomeDrive(ws, robotName, sendDock, { attemptId, stale, state, home });

    // Send Home
    await stopAutonomy(robotName, true);   // tour stop + engagement off; the node stays for the pose restore

    // Stop Face Tracking and Recognition (to do before adjust docking); the head controller back to the centre and off
    const headStopped = stopHead(robotName);
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_RECOGNITION}`);
    await new Promise(r => setTimeout(r, 3000));
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_TRACKING}`);
    await new Promise(r => setTimeout(r, 3000));
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_STT}`);
    await new Promise(r => setTimeout(r, 3000));
    await headStopped;
    if (stale() || homeCancelled(state, home)) return false;   // emergency or operator's cancel during the stops: no DockStation
    
    // Navigation from current position to home room
    // sendDock false: the autonomy tour already published DockStation (its own return home); never a second one.
    if (sendDock) sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rostopic pub -1 /${robotName}/target_location std_msgs/String "data: '${LAUNCH_COMMANDS.DOCK_STATION}'"`,
        { attemptId, stage: 'home_dock_station' });
    await new Promise(r => setTimeout(r, 4000));
    await stopAutonomy(robotName);   // now the node, the detector and their roslaunch parents (pose restored 0.4 s after DockStation)

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.SAY_MOVE_OVER}`);
    await new Promise(r => setTimeout(r, 1000));

    // Alignment to charging station within fwdDistance distance (in meters)
    if (homeCancelled(state, home)) return false;
    if (!(await homeDriveEnded(ws, robotName, { attemptId, stale, state, home }))) return false;
/*
    var approachActive = true;
    do {
        approachActive = await checkNodeStatus(`/${robotName}${LAUNCH_COMMANDS.ADJUST_DOCKING}`);
        await new Promise(r => setTimeout(r, 2000));
    } while(approachActive);
*/    

    var fwdDistance = 0.0;      // Override previous valutation
    
    return fwdDistance;
}

// P0-3 (audit 2026-12-03): the wait for goal_reached had no end: a drive that never arrived kept the spinner over
// every button, and an emergency did not end it. Now each drive has 10 min, and an emergency ends the wait at once.
// Owner decision B (2026-12-03), every Home path (Torna in base, low-battery home, tour-home docking): after a
// timeout the drive is retried (navCommands.go: tour stop + move_base cancel, then DockStation again). Owner
// 2026-12-03: 2 attempts of 10 min, so the procedure comes after 20 min at most. After the last attempt the goal
// is cancelled, the spinner goes down and homeFailedProcedure starts.
// true = DockStation reached; false = emergency or failure (logged as home.drive).
const HOME_DRIVE_MS = 600000;
const HOME_DRIVE_ATTEMPTS = 2;
// Review round 4 (item 2): a Home cancelled by the operator (Pausa, Navigazione go / Interrompi, Spegni, a new Home,
// an emergency: cancelHome() changes homeEpoch) or a state change ends the wait: no retry, no procedure.
let homeEpoch = 0;
const cancelHome = () => { homeEpoch++; };
// Review round 5 (item 2): the Home's token is taken in robotHomeClick, right after its own cancelHome(), so a cancel
// during its first steps (handshake, stops, ~15 s) counts too. navSeq: a counter in the shared page state that every
// Navigazione command (target, Interrompi / Pausa, Sblocca, Sono a) raises on any page. A higher value than at the
// Home's start means another goal was sent: its goal_reached is never read as this Home's arrival. (A counter, not
// a goal id: an older full-state echo can only carry a lower or equal value, never a false cancel.)
const nextNavSeq = state => (Number(state.navSeq) || 0) + 1;
function homeCancelled(state, home) {
    if (!home) return false;
    return home.epoch !== homeEpoch || (home.navSeq !== undefined && state && (Number(state.navSeq) || 0) > home.navSeq);
}
// homing (review round 4, item 3): the low-battery drive with the autonomy node in "homing". The tour "stop" of
// navCommands.go would end homing (tour.py), so its retry cancels move_base and sends DockStation only.
const homingRetry = robotName => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ` +
    `timeout 5 rostopic pub -1 /${robotName}/move_base/cancel actionlib_msgs/GoalID "{}"; sleep 2; ` +
    `timeout 10 rostopic pub -1 /${robotName}/target_location std_msgs/String "data: ${LAUNCH_COMMANDS.DOCK_STATION}"`;
async function homeDriveEnded(ws, robotName, { attemptId, stale = () => false, state, homing = false, home } = {}) {
    const startState = state && state.pipelineState;
    const token = home || { epoch: homeEpoch };
    const cancelled = () => homeCancelled(state, token) || (state && state.pipelineState !== startState);
    for (let attempt = 1; ; attempt++) {
        const start = Date.now();
        for (;;) {
            if (stale()) {
                logStartupEvent(attemptId, 'home.drive', { outcome: 'emergency' });
                return false;
            }
            if (cancelled()) {
                logStartupEvent(attemptId, 'home.drive', { outcome: 'cancelled', detail: `attempt ${attempt}` });
                showLoading(false);
                return false;
            }
            if (await targetReachedCheck(robotName)) {
                logStartupEvent(attemptId, 'home.drive', { outcome: 'reached', detail: `attempt ${attempt}, ${Math.round((Date.now() - start) / 1000)} s` });
                return !stale();
            }
            if (Date.now() - start >= HOME_DRIVE_MS) break;
            await new Promise(r => setTimeout(r, 2000));
        }
        logStartupEvent(attemptId, 'home.drive', { outcome: 'timeout', detail: `attempt ${attempt}/${HOME_DRIVE_ATTEMPTS}, ${HOME_DRIVE_MS / 1000} s` });
        if (attempt >= HOME_DRIVE_ATTEMPTS || cancelled() || stale()) break;
        sendCommand(homing ? homingRetry(robotName) : navCommands.go(robotName, LAUNCH_COMMANDS.DOCK_STATION), { attemptId, stage: 'home_retry' });
    }
    showLoading(false);
    if (cancelled() || stale()) return false;   // the operator's own command already stopped the drive
    sendCommand(navCommands.stop(robotName), { attemptId, stage: 'home_cancel' });
    if (homing) {
        // Review round 4 (item 7): the low-battery path returns before its own stopAutonomy / stopHead; the
        // autonomy node must not talk to visitors during the procedure.
        await stopAutonomy(robotName);
        await stopHead(robotName);
    }
    if (state) homeFailedProcedure(ws, state, robotName);   // not awaited: it lasts until the operator acts
    return false;
}

// Owner decision B: the third drive failed. A blocking popup with the procedure, and the robot says the same every
// 20 s, until the operator proceeds: taps the popup button (here or on another screen), or presses the emergency
// button (power_alert, or emergencyButtonPressed). state.homeFailed is kept by the server, so a reload resumes it
// (main.js) only while that is still the state (WORK_MODE / PAUSED, no emergency); anything else clears it.
// Speech: the same path the webapp already uses for its own lines (tiredLineCommand): ego_speech to the
// text2speech node, then "(EOS)". The Home steps stop STT, not TTS; if text2speech is gone anyway, it is launched
// once (LAUNCH_COMMANDS.TTS) and waited for. No prepared audio file exists on the robot, so aplay is not an option.
export const HOME_FAILED_LINE = 'Non riesco a tornare in base. Premi il pulsante di emergenza, spegnimi e portami a mano nella mia base.';
const HOME_FAILED_HTML = '<b>Non riesco a tornare in base.</b><ol style="text-align:left">' +
    '<li>Premi il pulsante di emergenza.</li><li>Spegni Adriano.</li><li>Porta Adriano a mano nella posizione della base.</li></ol>';
const HOME_FAILED_REPEAT_MS = 20000;
let homeFailedRun = 0;      // the running procedure (0: none); a new number stops the old repetition
let homeFailedSeq = 0;

function setHomeFailed(ws, state, value) {
    state.homeFailed = value;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { homeFailed: value } }));
}

// Review round 4 (item 4): after the operator acknowledged the procedure, the robot is to be moved by hand. A reload
// or Pausa + Riprendi must not start the automatic low-battery home again: state.homeFailedAck (kept by the
// server in state.json) blocks it until a new start (Avvia) or an emergency clears it.
function setHomeFailedAck(ws, state, value) {
    if (!!state.homeFailedAck === value) return;
    state.homeFailedAck = value;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { homeFailedAck: value } }));
}

// Review round 4 (item 6): a full-state echo sent before the server saw our homeFailed:false still says true; for 2 s
// after a local end it does not start the repetition again.
let homeFailedEndedAt = -Infinity;
const HOME_FAILED_ECHO_MS = 2000;
export function endHomeFailed(ws, state, why) {
    if (!homeFailedRun && !state.homeFailed) return false;
    const was = homeFailedRun;
    homeFailedRun = 0;
    homeFailedEndedAt = Date.now();
    setHomeFailed(ws, state, false);
    if (why === 'operator') setHomeFailedAck(ws, state, true);
    logStartupEvent(newStartupAttemptId(), 'home.failed_end', { detail: why });
    if (was && why !== 'operator' && typeof Swal !== 'undefined' && Swal.isVisible()) Swal.close();
    return true;
}

export async function homeFailedProcedure(ws, state, robotName) {
    const run = ++homeFailedSeq;
    homeFailedRun = run;
    const attemptId = newStartupAttemptId();
    setHomeFailed(ws, state, true);
    logStartupEvent(attemptId, 'home.failed', { pipelineState: state.pipelineState });
    if (isKioskPage()) homeFailedSpeech(ws, state, robotName, run, attemptId);   // one speaker: the kiosk (defect 5)
    // The popup must show: wait until no other popup is up (showSyncedPopup refuses while one is visible).
    while (run === homeFailedRun && typeof Swal !== 'undefined' && Swal.isVisible()) {
        Swal.close();
        await new Promise(r => setTimeout(r, 500));
    }
    if (run !== homeFailedRun) return;
    await showSyncedPopup(ws, { title: 'Non riesco a tornare in base', html: HOME_FAILED_HTML, icon: 'error',
        allowOutsideClick: false, allowEscapeKey: false, confirmButtonText: 'Ho capito, procedo' });
    if (run === homeFailedRun) endHomeFailed(ws, state, 'operator');
}

// main.js: on page load, and when another screen sets homeFailed. Only the kiosk resumes (and speaks); on load the
// whole procedure (popup + speech), on another screen's failure the speech only (its popup is already synced here).
export function resumeHomeFailed(ws, state, robotName, onLoad) {
    if (!state.homeFailed || homeFailedRun || !isKioskPage()) return false;
    if (Date.now() - homeFailedEndedAt < HOME_FAILED_ECHO_MS) return false;   // an echo of the state before our end
    if ((state.pipelineState != STATE.WORK_MODE && state.pipelineState != STATE.PAUSED) || batteryMonitor.getPowerAlert()) {
        endHomeFailed(ws, state, `resume_state_${state.pipelineState}`);
        return false;
    }
    if (onLoad) { homeFailedProcedure(ws, state, robotName); return true; }
    homeFailedRun = ++homeFailedSeq;
    homeFailedSpeech(ws, state, robotName, homeFailedRun, newStartupAttemptId());
    return true;
}

async function homeFailedSpeech(ws, state, robotName, run, attemptId) {
    const r = `/${robotName}`;
    const going = () => {
        if (run !== homeFailedRun) return false;
        if (!state.homeFailed) { homeFailedRun = 0; return false; }   // cleared on another screen
        if (batteryMonitor.getPowerAlert()) { endHomeFailed(ws, state, 'emergency'); return false; }
        if (state.pipelineState != STATE.WORK_MODE && state.pipelineState != STATE.PAUSED) { endHomeFailed(ws, state, `state_${state.pipelineState}`); return false; }
        return true;
    };
    let ttsLaunched = false;
    while (going()) {
        if (!(await waitForNodes([`${r}/text2speech`], 1)).ready && !ttsLaunched && going()) {
            ttsLaunched = true;
            logStartupEvent(attemptId, 'home.failed_say', { outcome: 'tts_launch' });
            sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.TTS}`, { attemptId, stage: 'home_failed_tts' });
            await waitForNodes([`${r}/text2speech`], 30000);
        }
        if (!going()) break;
        await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|${HOME_FAILED_LINE}" >/dev/null 2>&1; ` +
            `timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|(EOS)" >/dev/null 2>&1; true`, { attemptId, stage: 'home_failed_say' }, true);
        // Checked every second: the repetition stops within 1 s of the operator or the emergency.
        for (let waited = 0; waited < HOME_FAILED_REPEAT_MS && run === homeFailedRun && state.homeFailed; waited += 1000) await new Promise(res => setTimeout(res, 1000));
    }
}

// Battery go-home with the autonomy node in "homing" (needChargeHome): the base leaves at once. The autonomy node
// (asks to pass, head straight / face while speaking) and the head stack stay until the dock drive ends; STT is off
// (homingCommand, repeated here for the tour-HOME path). Then the same stops as the Home button, before the docking.
// The manual Home button keeps the old order (owner's rules name the battery go-home only).
async function batteryHomeDrive(ws, robotName, sendDock, { attemptId, stale = () => false, state, home } = {}) {
    const local = `${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && `;
    sendLocalCommand(local + `rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_STT}`);
    if (stale() || homeCancelled(state, home)) return false;
    if (sendDock) sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rostopic pub -1 /${robotName}/target_location std_msgs/String "data: '${LAUNCH_COMMANDS.DOCK_STATION}'"`,
        { attemptId, stage: 'home_dock_station' });
    logStartupEvent(attemptId || newStartupAttemptId(), 'battery.homing_drive', { detail: `send_dock=${sendDock}` });
    if (!(await homeDriveEnded(ws, robotName, { attemptId, stale, state, homing: true, home }))) return false;
    await stopAutonomy(robotName);   // "stop" ends homing, then the node and the detector
    const headStopped = stopHead(robotName);
    sendLocalCommand(local + `rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_RECOGNITION} /${robotName}${LAUNCH_COMMANDS.STOP_FACE_TRACKING}`);
    await headStopped;
    // Owner 2026-12-03 ~17:00: no SAY_MOVE_OVER here; the autonomy node said its tired line and asks to pass itself.
    return 0.0;
}

// --------------------- STATE CHANGE --------------------------------- //

async function stopRobotToPowerOff(ws, state, do_check = true, attemptId) {
    
    // Wait for Power Alert Trigger
    if (do_check && batteryMonitor.timerIsSet()){
        const powerIsOff = await waitForPowerAlertTrigger(ws, false);
        logStartupEvent(attemptId, 'shutdown.check', { stage: 'power_alert', outcome: powerIsOff ? 'passed' : 'failed' });

        /*if (!powerIsOff) {
            // Error on trigger or battery timer or ROS not set
            // Go ahead the same to power off the system        
        }*/
    }
    
    if (state.pipelineState != STATE.RECOVERY_FROM_EMERGENCY){
        stopRobot(ws, attemptId);
    }

    return true;
}

// After a failed start the touch screen offers Retry and Power Off (no keyboard, no reload).
// The value is the failed stage: a retry after a failed stand-up skips activation and its backward move.
function setStartFailed(ws, state, stage) {
    state.startFailed = stage;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { startFailed: stage } }));
}

// mode: 'full' (normal start), 'balance' (stand and balance, no navigation),
// 'static' (no motion: roscore, face tracking, speech). Retry keeps the mode of the failed start.
// Owner decision A: need_for_charge true -> the start is refused (batteries are swapped by hand). Only on a real
// reading (timerIsSet); without one the start waits for it as before. Checked by the Avvia button first (review
// round 4, item 8: before endChargeProcedures and before isPowered is set), by restartAuto, and by
// robotPowerOnClick for every other start path. isPowered is not touched (DOCKED: the robot is still on).
export async function lowBatteryRefusal(ws, attemptId = newStartupAttemptId()) {
    if (!(batteryMonitor.timerIsSet() && batteryMonitor.getNeedCharge())) return false;
    logStartupEvent(attemptId, 'startup.refused', { stage: 'battery', detail: batteryDetail() });
    await showSyncedPopup(ws, { title: 'Batteria scarica', text: 'Batteria scarica: cambiare la batteria prima di avviare Adriano.', icon: 'warning' });
    return true;
}

export async function robotPowerOnClick(ws, state, robotName, attemptId = newStartupAttemptId(), mode, autoTour = true) {

    // Only straight after a failed stand-up (state persists across reloads; INIT means a full start).
    const retryStandUp = state.startFailed === 'stand_up' && state.pipelineState == STATE.STAND_UP;
    mode = retryStandUp ? (state.startMode || 'full') : (mode || 'full');
    logStartupEvent(attemptId, 'startup.begin', { pipelineState: state.pipelineState, isPowered: state.isPowered,
        detail: `mode=${mode}` + (retryStandUp ? ' retry_from=stand_up' : '') });
    // Owner 2026-12-03 (decision A): low battery at Avvia -> no start at all (no roscore, no launch).
    // Returns null (not false): the button handlers then show no "start not completed" popup on top.
    if (await lowBatteryRefusal(ws, attemptId)) return null;
    const stale = beginProcedure(attemptId);
    setHomeFailedAck(ws, state, false);   // a new start: the automatic low-battery home may run again
    setStartFailed(ws, state, false);
    setStartMode(ws, state, mode);
    await loadSettings();
    robotName = await getRobotName();   // Doubled to be sure

    showLoading(true);
    try {
    // Initialize Timer to monitor power issues and battery level (once, also on a retry)
    stopPowerMonitor();
    startPowerMonitor(ws, state, robotName);

    if (!retryStandUp && mode !== 'static') {
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.ACTIVATE_ROBOT);
    logStartupEvent(attemptId, 'startup.state', { stage: 'activate_robot', pipelineState: state.pipelineState });
    
    // Activate Robot Core nodes and moves backward
    const activated = await activateRobotProcedures(ws, robotName, attemptId, stale);
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    if (!activated){
        logStartupEvent(attemptId, 'startup.failed', { stage: 'activate_robot', pipelineState: state.pipelineState });
        setStartFailed(ws, state, 'activate_robot');   // the finally below hides the overlay (John's fix)
        return false;
    }
    }
    
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.STAND_UP);
    logStartupEvent(attemptId, 'startup.state', { stage: 'stand_up', pipelineState: state.pipelineState });
    
    // Activate all the rest of nodes 
    const stoodUp = mode === 'static' ? await staticProcedures(ws, robotName, attemptId)
        : await standUpProcedures(ws, robotName, attemptId, { navigation: mode === 'full' });
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    if (!stoodUp){
        logStartupEvent(attemptId, 'startup.failed', { stage: 'stand_up', pipelineState: state.pipelineState });
        setStartFailed(ws, state, 'stand_up');
        return false;
    }         
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.WORK_MODE);
    logStartupEvent(attemptId, 'startup.complete', { pipelineState: state.pipelineState });

    // Not awaited: Pausa and Torna in base stay usable while "start" is refused (drive to Mostra1). Only logged.
    if (autoTour) autoStartTour(ws, state, robotName, attemptId)
        .then(ok => { if (ok === false) return startupDriveFallback(ws, state, robotName, attemptId, stale); });
    return true;
    } finally {
        showLoading(false);
    }
}

export async function robotPowerOffClick(ws, state, do_check = true, attemptId = newStartupAttemptId()) {
    cancelHome();

    logStartupEvent(attemptId, 'shutdown.begin', { pipelineState: state.pipelineState, doCheck: do_check });
    if (state.startFailed) setStartFailed(ws, state, false);
    // Stop Robot to Power Off
    if (do_check) {
        const stopRobotPowerOff = await stopRobotToPowerOff(ws, state, do_check, attemptId);
        if (!stopRobotPowerOff) {
            logStartupEvent(attemptId, 'shutdown.failed', { stage: 'stop_robot' });
            return false;
        }
    }
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.POWER_OFF_NUCS);
    
    // Power Off the system
    poweroffNUCs(ws, attemptId);            // Power Off everything

    // Notify next workflow state (useless, everything is off)
    updatePipelineState(ws, state, STATE.INIT);

    return true;
}

// Home: the operator's button ("Torna in base"), the low-battery return, and (sendDock false) the docking after
// the autonomy tour's own return home (checkTourHome). The webapp never starts a go-home at the end of a tour:
// with AUTONOMY.ENABLED the final return belongs to the autonomy tour program (owner, 2026-11-30).
// P0-4 (audit 2026-12-03): Home and the docking are in the emergency guard (beginProcedure, as Start / Riprendi /
// Pausa): after a press their commands are refused and DOCKED is never written over RECOVERY_FROM_EMERGENCY.
// lowBattery: started by the low-battery rule (needChargeHome); battery: the autonomy node is "homing";
// tourHome: the docking of a tour return (tourHomeDone set by its trigger).
export async function robotHomeClick(ws, state, robotName, { sendDock = true, battery = false, lowBattery = false, tourHome = false } = {}) {
    const attemptId = newStartupAttemptId();
    const stale = beginProcedure(attemptId);
    const ready = await masterReadyOrReset(ws, state, attemptId, 'home');
    if (!ready) {
        // Review defect 10: the low-battery home was refused as busy (another check was running): it did not run,
        // so the monitor may try again on its next poll. Only on busy: a refused master goes to INIT anyway.
        if (ready === null && lowBattery) needChargeHandled = false;
        // Review round 4 (item 5): a tour return refused as busy did not dock and was never tried again.
        if (ready === null && tourHome) { tourHomeDone = false; tourHomeRetry = true; }
        return false;
    }
    cancelTourStart();   // a waiting tour start sends no further "start"
    cancelHome();        // a new Home ends the wait of an older one
    const home = { epoch: homeEpoch, navSeq: Number(state.navSeq) || 0 };
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }

    showLoading(true);
    homeRunning++;
    try {
    // Send Home
    const fwdDistance = await goHomeProcedures(ws, robotName, sendDock, battery, { attemptId, stale, state, home });
    if (fwdDistance === false || abortedByEmergency(stale, attemptId, ws, state)) return false;

    // Dock to charging station
    return await dockingProcedures(ws, state, fwdDistance, robotName, { attemptId, stale });
    } finally {
        homeRunning--;
        showLoading(false);
    }
}

// Riprendi / Pausa / Torna in base need the ROS master that only Avvia starts. 2026-12-02: after a power cut the
// saved state still said PAUSED, Riprendi launched speech and head with no master and spun for 2 minutes.
// Master refused: nothing is launched, the state goes back to INIT (Avvia) and the operator is told. Unknown
// (null: base booting, network) does not block: the procedure runs as before.
// The check can take up to 6 s (isRosMasterUp timeout): the spinner goes up at once, so the operator sees that the tap
// was taken and a second tap cannot start the same procedure twice (the overlay covers the buttons). Master up or
// unknown: the spinner stays, the procedure keeps it and takes it down at its end. Refused: taken down here.
// preflightRunning: a second check while one is running (another tap that got through) is refused as "busy"
// (returns null; false = master refused).
let preflightRunning = false;
async function masterReadyOrReset(ws, state, attemptId, action) {
    if (preflightRunning) {
        logStartupEvent(attemptId, `${action}.busy`, { stage: 'ros_master', outcome: 'skipped', pipelineState: state.pipelineState });
        return null;
    }
    preflightRunning = true;
    showLoading(true);
    let up;
    try {
        up = await isRosMasterUp();
    } finally {
        preflightRunning = false;
    }
    if (up !== false) return true;
    showLoading(false);
    logStartupEvent(attemptId, `${action}.blocked`, { stage: 'ros_master', outcome: 'failed', pipelineState: state.pipelineState });
    stopPowerMonitor();
    cancelTourStart();
    state.isPowered = false;
    state.isRunning = false;
    state.startFailed = false;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { isPowered: false, isRunning: false, startFailed: false } }));
    updatePipelineState(ws, state, STATE.INIT);
    showSyncedPopup(ws, {
        title: 'Adriano non è attivo',
        text: 'Il sistema di Adriano è spento (per esempio dopo un riavvio). Premi "Avvia" per farlo ripartire.',
        icon: 'warning'
    });
    return false;
}

export async function restartFromPauseProcedures(ws, state, robotName) {
    const attemptId = newStartupAttemptId();
    logStartupEvent(attemptId, 'resume.begin', { pipelineState: state.pipelineState, detail: `mode=${state.startMode}` });
    const stale = beginProcedure(attemptId);
    if (!(await masterReadyOrReset(ws, state, attemptId, 'resume'))) return false;
    await loadSettings();
    const noMotion = state.startMode === 'static';
    const mode = state.startMode || 'full';
    const autonomyRuns = AUTONOMY.ENABLED && (mode === 'full' || mode === 'tour');
    showLoading(true);
    try {
    // Face detection and head motion: face_tracking.launch, or the head controller (HEAD_STACK).
    await startHead(robotName, attemptId, mode, !autonomyRuns);

    // Start Audio Services
    await reStartAudio(ws, robotName);

    // Start Breath Rosbag (not in the no-motion mode)
    if (!noMotion) startBreath(robotName, attemptId);

    const speechReady = await ensureSpeechReady(robotName, attemptId);
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    if (!speechReady) {
        logStartupEvent(attemptId, 'resume.failed', { stage: 'speech', pipelineState: state.pipelineState });
        showSyncedPopup(ws, {
            title: 'Speech not ready',
            text: 'Speech recognition or speech synthesis did not start. The robot stays paused.',
            icon: 'error'
        });
        return false;
    }

    // Autonomy again, full start only (it waits for its inputs on the vision; the tour stays idle until a new "start")
    if (autonomyRuns) {
        lastTourStatus = null; tourHomeDone = false; tourHomeRetry = false;
        await startAutonomy(robotName, attemptId, headStackOn(mode));
        // Spinner until the node (and the wave detector) run. Measured 2026-12-01: the node was up 7 s after dispatch.
        // A miss does not keep the robot paused (speech works); it is logged and shown.
        const nodes = [AUTONOMY.NODE, ...(AUTONOMY.WAVE ? [`/${robotName}${AUTONOMY.DETECTOR}`] : [])];
        const up = await waitForNodes(nodes, RESUME_AUTONOMY_MS);
        logStartupEvent(attemptId, 'resume.check', { stage: 'autonomy', outcome: up.ready ? 'passed' : 'failed', detail: up.missing.join(',') });
        if (!up.ready) showSyncedPopup(ws, { title: 'Autonomia non partita',
            text: `Non attivi dopo ${RESUME_AUTONOMY_MS / 1000} s: ${up.missing.join(', ')}. Il robot parla, ma il tour non partirà.`, icon: 'warning' });
    }

    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.WORK_MODE);
    logStartupEvent(attemptId, 'resume.complete', { pipelineState: state.pipelineState });
    // Pausa killed the autonomy node: the relaunched tour is IDLE, so it runs again (switch on). Not awaited.
    autoStartTour(ws, state, robotName, attemptId);
    return true;
    } finally {
        showLoading(false);
    }
}

// Pausa. Owner 2026-12-01: "when pause it still did the beep". Measured that day: speech2text heard "Adriano"
// 9.4 s after the press and beeped (play_sound); it was killed only 10.6 s after the press, because the speech
// nodes were stopped last and not awaited, and the button handler did not await the pause either.
// Now: speech is stopped first; PAUSED (and the end of the spinner) waits until these nodes are gone from
// rosnode list AND their processes are gone on the vision PC; bounded, with one second kill, then pause.failed.
const PAUSE_GONE_MS = 20000;
const PAUSE_RETRY_MS = 10000;
const RESUME_AUTONOMY_MS = 60000;
// pgrep -f regex on the vision PC; one bracketed letter each (see waitForNodesGone).
// Only node programs (*.py) count: the webapp's own "rostopic echo /<robot>/speech2text" listener matched the old pattern
// and made Pausa fail (owner 2026-12-01 15:23, "Pausa non completata").
const PAUSE_PROCS = '[s]peech2text[^ ]*[.]py|[t]ext2speech[^ ]*[.]py|[a]utonomy_node|[s]ocial_gesture_detector|[r]oslaunch (--wait )?adriano_autonomy';
const pauseNodes = robotName => [`/${robotName}/speech2text`, `/${robotName}/text2speech`,
    ...(AUTONOMY.ENABLED ? [AUTONOMY.NODE, `/${robotName}${AUTONOMY.DETECTOR}`] : [])];

// true = PAUSED and every speech/autonomy node is gone; false = not paused (state unchanged, popup shown).
export async function pauseProcedures(ws, state, robotName) {
    // cancelHome: in stopNavigation below, after the master check (a pause refused as busy cancels nothing).
    const attemptId = newStartupAttemptId();
    logStartupEvent(attemptId, 'pause.begin', { pipelineState: state.pipelineState, detail: `mode=${state.startMode}` });
    // false = not paused; the caller then reads pipelineState (INIT here) and shows Avvia.
    const stale = beginProcedure(attemptId);
    if (!(await masterReadyOrReset(ws, state, attemptId, 'pause'))) return false;
    // Speech first, not awaited, so the autonomy stop below is not delayed: a live speech2text beeps on "Adriano".
    const killSpeech = () => sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.KILL_SPEECH}`,
        { attemptId, stage: 'kill_speech' });
    killSpeech();
    // Audit 2026-12-01 (ANIMA-LIVE-72): the tour "stop" cancels only the tour's own goal. A drive the tour does not
    // own (startup drive to Mostra1, a Navigazione target) went on under the pause. Same stop as Navigazione >
    // Interrompi: tour "stop", move_base cancel (nav2points ends its drive on PREEMPTED). Not awaited, like the speech.
    stopNavigation(ws, state, robotName, 'interrupt', attemptId);

    showLoading(true);
    try {
    // Then autonomy: the tour drives move_base and would keep driving through Pause.
    await stopAutonomy(robotName);
    const headStopped = stopHead(robotName);   // head to the centre, controller off; awaited before PAUSED

    // Stop Face Recognition
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_RECOGNITION}`);
    await new Promise(r => setTimeout(r, 2000));

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_TRACKING}`);
    await new Promise(r => setTimeout(r, 2000));

    // Stop Breath Rosbag
    sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_BREATH}`);

    await headStopped;
    let check = await waitForNodesGone(pauseNodes(robotName), PAUSE_PROCS, PAUSE_GONE_MS);
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    if (!check.gone) {
        logStartupEvent(attemptId, 'pause.check', { stage: 'nodes', outcome: 'retry', detail: check.alive.join(',').slice(0, 200) });
        killSpeech();
        await stopAutonomy(robotName);
        check = await waitForNodesGone(pauseNodes(robotName), PAUSE_PROCS, PAUSE_RETRY_MS);
    }
    if (abortedByEmergency(stale, attemptId, ws, state)) return false;
    if (!check.gone) {
        logStartupEvent(attemptId, 'pause.failed', { stage: 'nodes', pipelineState: state.pipelineState, detail: check.alive.join(',').slice(0, 200) });
        showSyncedPopup(ws, {
            title: 'Pausa non completata',
            text: `Ancora attivi dopo ${(PAUSE_GONE_MS + PAUSE_RETRY_MS) / 1000} s: ${check.alive.join(', ')}. Il robot non è in pausa. Premi di nuovo Pausa, oppure Torna in base.`,
            icon: 'error'
        });
        return false;
    }

    // Notify next workflow state
    updatePipelineState(ws, state, STATE.PAUSED);
    logStartupEvent(attemptId, 'pause.complete', { pipelineState: state.pipelineState });
    return true;
    } finally {
        showLoading(false);
    }
}

export async function dockingProcedures(ws, state, maxLinDistance, robotName, { attemptId, stale = () => false } = {}) {
    
    // Kill all movement
    stopRobotMovement(ws, robotName);

    // Prepare to docking Forward. stale: an emergency's CLEANUP also ends the docking node, which is not "move done".
    const forwardComplete =  await handleDockingMovement(ws, robotName, "forward", maxLinDistance, attemptId, stale);
    if (!forwardComplete || abortedByEmergency(stale, attemptId, ws, state)) {
        return false;
    }

    // Ask for help only if is_docked = TRUE but is_charging = FALSE ?!?
    // TODO: Check is_docked condition when having automatic docking procedure ready
    if (maxLinDistance == 0.0){
        // charging disabled 2026-12-03 (owner): batteries swapped by hand; re-enable with the is_charging wait below
        // (it was already commented out; no webapp code waits for is_charging).
        //while (!batteryMonitor.getIsCharging()){
            await loadSettings();
            // Review 2026-12-03 (blocker): only a fresh real reading counts. Level 0 is the value before any reading;
            // a stale file (older than 30 s) or no reading at all (timer cleared) is not a low battery.
            const level = batteryMonitor.getBatteryLevel();
            const fresh = batteryMonitor.timerIsSet() && !batteryMonitor.getStale();
            if (level < 20 && !(fresh && level > 0)) {
                logStartupEvent(newStartupAttemptId(), 'shutdown.auto_skipped', { detail: `reason=no_fresh_reading ${batteryDetail()}` });
            } else if (level < 20) {
                // Low battery at the dock: the robot says it is tired, then STAYS ON and charges (state DOCKED).
                // 2026-11-30 (John): it used to power off both NUCs 15 s later, with no confirmation (seen on 30/11 at 12:18).
                // Power Off stays available on the Spegni button. The old automatic power-off runs only with the
                // Settings switch "Auto power-off at the dock" on (default OFF).
                const offId = newStartupAttemptId();
                // Owner 2026-12-03 ~15:00: the automatic power-off is back (the rest of the charging logic stays off).
                // Maintenance mode turns it off (MAINTENANCE_OVERRIDES in settings.js).
                const auto = getSetting('autoShutdownOnDock');
                logStartupEvent(offId, auto ? 'shutdown.auto' : 'shutdown.auto_skipped',
                    { detail: `${auto ? 'reason=low_battery_docked' : getSetting('maintenanceMode') ? 'reason=maintenance' : 'setting=off'} ${batteryDetail()}` });
                sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.SAY_TIRED}`);
                if (auto) {
                    const before = state.pipelineState;
                    const pressed = beginProcedure(offId);   // any emergency press from now on
                    await new Promise(r => setTimeout(r, 15000));
                    // Review defect 9: the 15 s are long. An emergency, maintenance mode or the switch turned off,
                    // or another state (Pausa, Avvia, Spegni) in the meantime: no power-off.
                    await loadSettings();
                    // Review round 5 (item 4): the reading again too: still fresh and still under 20 %.
                    const lvl = batteryMonitor.getBatteryLevel();
                    const stillLow = batteryMonitor.timerIsSet() && !batteryMonitor.getStale() && lvl > 0 && lvl < 20;
                    const why = stale() || pressed() ? 'emergency' : !getSetting('autoShutdownOnDock') ? (getSetting('maintenanceMode') ? 'maintenance' : 'setting_off')
                        : state.pipelineState !== before ? `state_${state.pipelineState}` : !stillLow ? 'no_fresh_low_reading' : '';
                    if (why) {
                        logStartupEvent(offId, 'shutdown.auto_skipped', { detail: `reason=${why} after_wait` });
                    } else {
                        // robotPowerOffClick ends in INIT: no DOCKED written over it.
                        await robotPowerOffClick(ws, state, false, offId);
                        return true;
                    }
                }
            }   
            //await new Promise(r => setTimeout(r, 60000));   // 1 minute
        //}
    }

    if (abortedByEmergency(stale, attemptId, ws, state)) return false;   // never DOCKED over RECOVERY_FROM_EMERGENCY
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.DOCKED);

    return true;
}

// ----------- ASYNC ROUTINES WITH STATE CHANGE -------------------- //
export async function endChargeProcedures(ws, state) {
    
    // Stop Robot. Awaited (P0-5): the reload used to come before the CLEANUP was even sent.
    await stopRobot(ws);
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.RESTART_AUTO);

    // Reload the web page and force clear the cache
    window.location.reload(true);

    return true;
}

export function setPoweredOff(ws, state) {
    state.isPowered = false;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { isPowered: false } }));
}

export async function restartAuto(ws, state, robotName) {
    if (await lowBatteryRefusal(ws)) return;   // review round 4, item 8: no "si sposterà indietro", no isPowered

    // Popup - Info to auto restart
    await showSyncedPopup(ws, {
        title: 'Adriano riparte',
        text: "Attenzione! Tra poco Adriano si sposterà indietro e si riattiverà.",
        icon: 'warning',
        showCancelButton: false,
        allowOutsideClick: false,
        allowEscapeKey: false,
        timer: 10000,
        timerProgressBar: true,
        showConfirmButton: false
    });
    
    // Review round 5 (item 5): refused inside (need_for_charge came during the 10 s popup) -> isPowered back to false.
    robotPowerOnClick(ws, state, robotName).then(r => { if (r === null) setPoweredOff(ws, state); });   //Restart
    state.isPowered = true;

    // Notify new state
    ws.send(JSON.stringify({
        type: 'stateUpdate',
        data: { isPowered: state.isPowered }
    }));

    // Update graphics to show both buttons
    updateUI(state);

    return true;
}

// A display-only page (defect 5) does not see the emergency itself: when the kiosk moves the state to
// RECOVERY_FROM_EMERGENCY (main.js), a procedure started on this page stops sending commands too.
export function noteEmergencyElsewhere() {
    cancelHome();
    emergencyCount++;
    cancelTourStart();
    homeFailedRun = 0;
}

export async function emergencyButtonPressed(ws, state, robotName) {
    cancelHome();
    setHomeFailedAck(ws, state, false);   // the operator pressed the emergency as the procedure asks
    emergencyCount++;   // a running Start / Riprendi / Pausa stops (beginProcedure)
    endHomeFailed(ws, state, 'emergency');   // the operator proceeds: no more "Non riesco a tornare in base" (decision B)
    cancelTourStart();   // a waiting tour start sends no further "start"
    // Triggered when power_alert = true

    // Deactivate Robot
    if (state.startMode === 'tour') stopTour(robotName);
    deactivateRobot(ws);

    // Notify next workflow state
    updatePipelineState(ws, state, STATE.RECOVERY_FROM_EMERGENCY);

    // Update graphics to show both buttons
    updateUI(state);

    return true;
}

export async function overrideInitRobotState(ws, state){

    const isRemoteComputerOnline = await pingRemoteComputer();
    if (isRemoteComputerOnline) {
        sendCommand(ROS_COMMANDS.CLEANUP);
        sendCommand(ROS_COMMANDS.CLEAR_LOG);
    }

    await showSyncedPopup(ws, {
        title: 'Avvio',
        text: 'Preparazione in corso. Attendi…',
        icon: 'warning',
        showCancelButton: false,
        allowOutsideClick: false,
        allowEscapeKey: false,
        timer: 5000,
        timerProgressBar: true,
        showConfirmButton: false
    });    

    state.pipelineState = STATE.INIT;
    state.isPowered = false;
        
    ws.send(JSON.stringify({
        type: 'stateUpdate',
        data: { pipelineState: state.pipelineState,
                isPowered: state.isPowered
        }
    })); 
}
