import { sendCommand,sendLocalCommand, getRobotName, initializeIMU, handleDockingMovement, initializeSystem, waitForPowerAlertTrigger, showSyncedPopup, targetReachedCheck, getTopicValue, checkNodeStatus, pingRemoteComputer, waitForNodes, waitForNodesGone, isRosMasterUp} from './api.js';
import { batteryMonitor } from './batterymonitor.js';
import { ROS_COMMANDS, LAUNCH_COMMANDS, STATE, AUTONOMY, HEAD_STACK, NAVIGATION_TARGETS, NAVIGATION_POSES } from './constants.js';
import { showLoading, updateUI } from './utils.js';
import { logStartupEvent, newStartupAttemptId } from './startupLog.js';
import { loadSettings, getSetting } from './settings.js';
import { setBatteryHome } from './activity.js';

var batteryInterval;

// Battery facts for shutdown logs (11 Nov: two automatic power-offs with no level recorded).
function batteryDetail() {
    return `level=${batteryMonitor.getBatteryLevel()} age_ms=${batteryMonitor.getReadingAgeMs()} ` +
        `charging=${batteryMonitor.getIsCharging()} docked=${batteryMonitor.getIsDocked()}`;
}

export function updatePipelineState(ws, state, value){   // exported for tests
    state.pipelineState = value;
            
    ws.send(JSON.stringify({
        type: 'stateUpdate',
        data: { pipelineState: value }
    }));

    batteryMonitor.updateFSMState(state.pipelineState);
    if (value == STATE.WORK_MODE) needChargeHandled = false;   // P0-2 (minimal): Start / Riprendi: checked again
    // K24 (owner 2026-12-10): a normal start, power-off, emergency or docking ends any stored drive, so a robot switched
    // off and started again never resumes an old Torna in base or Riprendi target.
    if ([STATE.INIT, STATE.ACTIVATE_ROBOT, STATE.POWER_OFF_NUCS, STATE.DOCKED, STATE.RECOVERY_FROM_EMERGENCY].includes(value)) {
        homeDrive = null; interruptedDrive = null; cutStation = null; persistDrives(ws, state);   // R3-11: cutStation too
    }
    // the low-battery return screen and the Pausa lock end at the base, in a pause and at power-off
    // 2026-12-10 (F13): also at an emergency stop and at Start; there the LED stop is sent always (after a page reload
    // the flag is false while the blink process may still run).
    const fresh = [STATE.RECOVERY_FROM_EMERGENCY, STATE.ACTIVATE_ROBOT].includes(value);
    if ((fresh || [STATE.DOCKED, STATE.PAUSED, STATE.INIT, STATE.POWER_OFF_NUCS].includes(value)) && (batteryHomeActive || fresh)) {
        batteryHomeActive = false; setBatteryHome(false); sendLocalCommand(BATTERY_LED.STOP);
    }
}

// P0-2 (minimal, 2026-12-04; full version in anima/webapp-controlled-20261203 47882d8): need_for_charge acted only
// on its CHANGE. A change in PAUSED, during Start or before a page reload was used up, and on 2026-12-04 the robot
// never went home and shut down away from the dock at 3 %. Now the LEVEL counts: in WORK_MODE, with a fresh reading
// and need_for_charge true OR the level at or below BATTERY_ALARM.level, the low-battery home runs once per WORK_MODE.
let needChargeHandled = false;
const BATTERY_FRESH_MS = 30000;   // an older BatteryStatus.txt reading is not acted on

// The level of a fresh reading (battery_level of BatteryStatus.txt: the base node's percent, 0 % = 21.5 V,
// 100 % = 24.0 V), or null.
function batteryWantsHome(state) {   // the robot must drive home for the battery (the power monitor and K8)
    const level = freshLevel();
    return state.startMode !== 'static' && state.startMode !== 'balance' && level !== null &&
        (batteryMonitor.getNeedCharge() || level <= BATTERY_ALARM.level);
}
function freshLevel() {
    const age = batteryMonitor.getReadingAgeMs();
    return age !== null && age <= BATTERY_FRESH_MS ? batteryMonitor.getBatteryLevel() : null;
}

// Owner 2026-12-04: below BATTERY_GUARD.level the robot drives only to targets inside this area of the map (the
// left wall, the right pillars and the two column rows; corners in map metres, clockwise). DockStation (0.5, 0.2) is
// just outside and always allowed; Mostra1 (3.17, -3.40) is inside.
export const BATTERY_GUARD = { level: 40, polygon: [[-0.60, -1.05], [8.32, -1.05], [8.80, -8.00], [-0.60, -8.38]] };
// Inside or on the edge of a convex polygon (either winding): every edge cross product has one sign.
export function insidePolygon(p, polygon = BATTERY_GUARD.polygon) {
    if (!p) return false;
    const signs = new Set();
    polygon.forEach(([x1, y1], i) => {
        const [x2, y2] = polygon[(i + 1) % polygon.length];
        const cross = (x2 - x1) * (p.y - y1) - (y2 - y1) * (p.x - x1);
        if (cross) signs.add(cross > 0);
    });
    return signs.size <= 1;
}
// true = the target may be driven to now. DockStation always; no fresh reading: allowed (the file is not trusted
// either way); a target without known coordinates is refused below the guard.
export function navAllowedByBattery(target) {
    const level = freshLevel();
    if (target === 'DockStation' || level === null || level >= BATTERY_GUARD.level) return true;
    return insidePolygon(NAVIGATION_POSES[target]);
}

// Owner 2026-12-04: at or below BATTERY_ALARM.level (fresh reading) the robot goes home (needChargeHome, also without
// need_for_charge) and the screen shows a popup every repeat_ms. The alarm sound and the tired line come from ONE
// speaker, the autonomy node in its homing mode (play_sound 6, it/en every 60 s); without the autonomy node the old
// path says the tired line once (sayTiredBeforeHome). The popup stops above the level, at the webapp's DOCKED state,
// or when the level rose `rise` points above its lowest value (real charging). is_docked and is_charging of the
// battery file are NOT used: on 2026-12-04 both read True 1.9 m from the dock.
export const BATTERY_ALARM = { level: 10, repeat_ms: 60000, rise: 5 };
const alarm = { active: false, min: null, lastAt: -Infinity };
// true = show the popup now.
export function alarmStep(s, level, now, docked) {
    if (level === null) return false;
    if (level > BATTERY_ALARM.level || docked) { s.active = false; s.min = null; return false; }
    if (!s.active) Object.assign(s, { active: true, min: level, lastAt: -Infinity });
    s.min = Math.min(s.min, level);
    if (level >= s.min + BATTERY_ALARM.rise || now - s.lastAt < BATTERY_ALARM.repeat_ms) return false;
    s.lastAt = now;
    return true;
}
// Review defect 5 rule: only the robot's own screen acts (a second open page would double the popup).
export const isKioskPage = loc => !!loc && (['localhost', '127.0.0.1'].includes(loc.hostname) || loc.port === '');
function checkBatteryAlarm(ws, state) {
    if (!isKioskPage(typeof location === 'undefined' ? null : location)) return;
    const level = freshLevel();
    if (!alarmStep(alarm, level, Date.now(), state.pipelineState == STATE.DOCKED)) return;
    logStartupEvent(newStartupAttemptId(), 'battery.alarm', { detail: batteryDetail() });
    showSyncedPopup(ws, { title: 'Batteria quasi scarica', text: `Batteria al ${level} %. Il robot torna alla base. Se non ci arriva, riportarlo alla base e cambiare la batteria.`,
        icon: 'error', timer: BATTERY_ALARM.repeat_ms - 5000 });   // not awaited; closes before the next one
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
function homeAndShow(ws, state, robotName, sendDock = true, battery = false) {
    robotHomeClick(ws, state, robotName, { sendDock, battery });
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
let tourCheckAt = 0, tourCheckBusy = false;

export const tourStatusCommand = robotName =>
    `${ROS_COMMANDS.SETUP} && timeout 3 rostopic echo -n1 /${robotName}${AUTONOMY.TOUR_STATUS} 2>/dev/null | ${TOUR_STATUS_FILTER}`;

// 2026-12-09 (measured): rostopic echo prints the ~130-char status JSON as YAML wrapped over two lines, and
// grep "^data:" kept only the first: every tour read failed ("no tour status", tour=none at every battery return).
// TOUR_STATUS_FILTER parses the whole YAML message and prints it as one JSON line: {"data": "<status json>"}.
export const TOUR_STATUS_FILTER = 'python3 -c "import sys,yaml,json;print(json.dumps(yaml.safe_load(sys.stdin.read().split(chr(45)*3)[0])))"';
export function parseTourStatus(out) {
    try {
        let v = JSON.parse(String(out || '').trim().replace(/^data:\s*/, ''));
        if (v && typeof v === 'object' && typeof v.data === 'string') v = v.data;
        return typeof v === 'string' ? JSON.parse(v) : null;
    } catch (error) { return null; }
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
        if (st && isTourGoHome(st) && !tourHomeDone && (waiting || battery_home || (before && before.state !== 'HOME'))) {
            tourHomeDone = true;
            const battery = waiting || st.go_home === 'tour_go_home_battery';
            tourHomeDeadline = null;
            batteryMonitor.setShouldAutoRestart(battery);
            logStartupEvent(newStartupAttemptId(), 'tour.home', { detail: `reason=${st.go_home} auto_restart=${battery}` });
            homeAndShow(ws, state, robotName, false, battery);
            return true;
        }
        if (waiting && now >= tourHomeDeadline) {
            tourHomeDeadline = null;
            // K23 (measured 2026-12-10 14:42): the tour's HOME was already handled (tour.home at 14:40:56), then this
            // fallback started a second Home; the first was superseded and the docking ran twice.
            if (tourHomeDone) return false;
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
// Owner 2026-12-10: the handshake is never aborted (bag_gesture_manager refuses a stop while it runs). Wait, at most
// GESTURE_WAIT_S, until the gesture manager reports no handshake (and, with gestures, no arm gesture) on its latched
// gesture_status ({"handshake": false, "gesture_active": false, ...}). No status (manager off): no wait.
// K20 (owner 2026-12-10): the wait follows the manager's own report (gesture_status, sent at once since the K6 fix in
// bag_gesture_manager); the cap is only a safety net. Measured handshake: 2.2 s blend + raise ~4 s + 2 s closed + 2 s
// open + lower ~4 s = about 14 s. The blend (not in the production script) is deliberate: the arm never jumps.
const GESTURE_WAIT_S = 25;
const gestureWait = (r, what) => `hs_end=$((SECONDS+${GESTURE_WAIT_S})); while [ $SECONDS -lt $hs_end ]; do ` +
    `hs=$(timeout 2 rostopic echo -n1 ${r}/gesture_status 2>/dev/null | tr -d "[:space:]\\\\"); [ -z "$hs" ] && break; ` +
    `echo "$hs" | grep -Eq "(${what}).?:true" || break; sleep 0.5; done`;
// Measured 2026-12-10: rostopic echo wraps the status JSON over 3 lines (a wrap can split "handshake": true), so all
// whitespace and the YAML escapes are removed first: {"handshake":true,...} on one line.
export const HANDSHAKE_CLEAR = r => gestureWait(r, 'handshake');

// Battery Home by the webapp (owner 2026-12-01): before any node stops, the handshake ends (HANDSHAKE_CLEAR) and the
// robot says TIRED_LINE, then the Home steps run once the voice is done (finished_speaking, or is_speaking True then
// False; 8 s at most after the line is sent). No text2speech node: no line, no wait. The autonomy said its own
// tired sentence in the last 10 min (say_tired_spoken in its metrics): no second one.
export const TIRED_LINE = 'Sono stanco, torno alla mia base.';   // owner 2026-12-09: no charger exists, no charging words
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

// Owner 2026-12-09: the line at the base, before the auto power-off. alterego_say_tired (edge_tts, online) stopped
// after 1 s on 2026-12-09 and said nothing; now the robot's own voice node says it (ego_speech) and the webapp waits
// for the end (BASE_LINE_WAIT_S at most). Not spoken (no voice node, timeout): fallback, the old periodic announcement
// (alterego_adjust_docking say_tired.py: "Ho le batterie quasi scariche...", below 25 %, every 300 s, edge_tts).
export const BASE_LINE = 'Ho le batterie scariche. Adesso mi spegnerò. Se hai ancora bisogno di me, càmbiami le batterie e accendimi di nuovo.';
const BASE_LINE_WAIT_S = 25;
export const baseLineCommand = robotName => {
    const r = `/${robotName}`;
    return `if ! rosnode list 2>/dev/null | grep -qx ${r}/text2speech; then echo base_line=no_tts; ` +
        `else D=$(mktemp -d); ` +
        `{ timeout ${BASE_LINE_WAIT_S + 5} rostopic echo -n1 ${r}/finished_speaking 2>/dev/null | grep -q True && touch $D/end; } >/dev/null 2>&1 & ` +
        `sleep 1; timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|${BASE_LINE}" >/dev/null 2>&1; ` +
        `{ timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|(EOS)" >/dev/null 2>&1 & } ; ` +
        `sp_end=$((SECONDS+${BASE_LINE_WAIT_S})); while [ ! -e $D/end ] && [ $SECONDS -lt $sp_end ]; do sleep 0.25; done; ` +
        `if [ -e $D/end ]; then echo base_line=spoken; else echo base_line=timeout; fi; rm -rf $D; fi`;
};
// Owner 2026-12-14: said when the start is refused as partial (drive_bridge check in standUpProcedures).
export const PARTIAL_START_LINE = 'Avvio parziale rilevato, per favore riavviami.';
export const partialStartLineCommand = robotName => {
    const r = `/${robotName}`;
    return `timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|${PARTIAL_START_LINE}" >/dev/null 2>&1; ` +
        `timeout 5 rostopic pub -1 ${r}/ego_speech std_msgs/String "it-it|NONE|(EOS)" >/dev/null 2>&1; true`;
};

export async function sayBaseLine(robotName) {
    const local = `${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && `;
    const say = async () => {
        const res = await sendLocalCommand(local + `( ${baseLineCommand(robotName)} )`, null, true);
        const m = String((res && res.output) || '').match(/base_line=\S+/);
        return m ? m[0] : 'base_line=no_output';
    };
    let outcome = await say();
    logStartupEvent(newStartupAttemptId(), 'battery.base_line', { detail: outcome });
    // K23 (owner 2026-12-10, measured 14:43 that day): the line found no voice node (base_line=no_tts) because the Home
    // steps had stopped it; the say_tired.py fallback needs edge_tts (online) and a battery message, and the power-off
    // 15 s later ended it: nothing was said. Now, with no voice node: start the robot's own voice node, wait for it
    // (15 s at most) and say the line once. A timeout (the node runs but no end was seen) gets no second line.
    if (outcome === 'base_line=no_tts') {
        sendLocalCommand(local + LAUNCH_COMMANDS.TTS);
        const up = await waitForNodes([`/${robotName}/text2speech`], 15000);
        outcome = up.ready ? await say() : 'base_line=no_tts';
        logStartupEvent(newStartupAttemptId(), 'battery.base_line_fallback', { detail: outcome });
    }
    return outcome;
}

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
// Owner 2026-12-04: on the way home the robot does not interact: STT stopped (no answers; the homing tour makes no
// offers), the head holds still (arbiter disarmed, face_tracking auto mode off: applyHeadMotion's switch) and the
// idle gestures stop (set_idle_gesture false). batteryHomeDrive turns the idle gestures on again after the drive;
// the head stack is stopped there and starts again, armed, at the next Start.
export const HOMING_QUIET = r => `${gestureWait(r, 'handshake|gesture_active')}; ` +   // F10: no idle-off mid-gesture
    `(timeout 5 rosservice call ${r}/head_attention/arbiter/enable "data: false" >/dev/null 2>&1 &) ; ` +
    `(timeout 5 rostopic pub -1 ${r}/face_tracking/auto_mode_status std_msgs/Bool "data: false" >/dev/null 2>&1 &) ; ` +
    `(timeout 5 rosservice call ${r}/set_idle_gesture "data: false" >/dev/null 2>&1 &) ; `;
// Owner 2026-12-09: speech2text_multilang.launch has respawn="true" (the node restarts after a crash, 3 per 3 weeks).
// A deliberate stop must end its roslaunch, never only the node, or roslaunch starts it again in 3 s.
export const STOP_STT_LAUNCH = 'pkill -INT -f "[r]oslaunch (--wait )?alterego_conversation speech2text_multilang"';
// K9/A2 (2026-12-10): the speech node stops FIRST. The tour's battery rule may already drive home, and the robot's
// lines on the way ("Permesso, devo tornare in base", the tired line) must not reach an open microphone while the
// gesture waits below run (up to 2 x GESTURE_WAIT_S).
// R3-6 (2026-12-10): go_home comes right after the speech stop, before the gesture waits. Without the speech bridge the
// tour no longer holds for the robot's speech, and in the waits its DWELL ended and it drove on to the next station.
// In GO_HOME the tour itself holds for a handshake (K6).
export const homingCommand = robotName => `${ROS_COMMANDS.SETUP_LOCAL} && ${STOP_STT_LAUNCH} >/dev/null 2>&1; ` +
    `timeout 5 rostopic pub -1 /${robotName}${AUTONOMY.TOUR_TOPIC} std_msgs/String "data: go_home" >/dev/null 2>&1; ` +
    `( ${HANDSHAKE_CLEAR(`/${robotName}`)} ); ` +
    HOMING_QUIET(`/${robotName}`) + 'true';

// Owner 2026-12-09: from the start of the low-battery return until the base, the lock screen shows it (also when an
// operator had unlocked the screen; a tap unlocks it again) and Pausa/Riprendi is greyed out (lockPauseOnBatteryHome).
let batteryHomeActive = false;
// Owner 2026-12-09: the ReSpeaker ring blinks red during the low-battery return (~/battery_led on the vision PC;
// the speech node is stopped on the way home, so nothing else drives the ring). Stopped with the battery screen.
export const BATTERY_LED = {
    START: 'pkill -f respeaker_battery_blink; (setsid nohup python3 ~/battery_led/respeaker_battery_blink.py >/dev/null 2>&1 &) ; true',
    STOP: 'pkill -f respeaker_battery_blink; true'
};
function showBatteryHome(state) {
    batteryHomeActive = true;
    sendLocalCommand(BATTERY_LED.START);
    setBatteryHome(true);
    const lock = typeof document === 'undefined' ? null : document.getElementById('unlockOverlay');
    if (lock) lock.style.display = 'block';
    updateUI(state);
    logStartupEvent(newStartupAttemptId(), 'battery.home_screen', { detail: batteryDetail() });
}

export async function needChargeHome(ws, state, robotName) {
    showBatteryHome(state);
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
        homeAndShow(ws, state, robotName, false, true);
        return 'tour_home';
    } else if (st && TOUR_DRIVING.includes(st.state)) {
        tourHomeDeadline = Date.now() + TOUR_HOME_TIMEOUT_MS;
        logStartupEvent(newStartupAttemptId(), 'battery.home_by_tour', { detail: `tour=${st.state} wait_s=${TOUR_HOME_TIMEOUT_MS / 1000}` });
        return 'wait_tour';
    } else {
        logStartupEvent(newStartupAttemptId(), 'battery.home_webapp', { detail: `tour=${st ? st.state : 'none'} homing=${!!fresh}` });
        if (!fresh) await sayTiredBeforeHome(robotName);   // homing: the autonomy node says it while the base drives
        homeAndShow(ws, state, robotName, true, !!fresh);
        return 'webapp';
    }
}

export async function startPowerMonitor(ws, state, robotName){   // exported for tests
    const POLLING_INTERVAL = 1500;
    stopPowerMonitor();   // F18: also called after a page reload; never two intervals

    batteryInterval = setInterval(async () => {
        try {
            
            if (batteryMonitor.timerIsSet()){
                // Battery topic is monitored
       
                const fsmState = batteryMonitor.getState(); // Need something that is updated on the background
                //console.log("FSM PIPELINE STATE: " + fsmState);
                
                if (batteryMonitor.checkNeedChargeTrigger()) {
                    logStartupEvent(newStartupAttemptId(), 'battery.need_charge', {
                        pipelineState: fsmState, detail: `need=${batteryMonitor.getNeedCharge()} ${batteryDetail()}`
                    });
                    // Detect and handle change in power alert 
                    // Driving home needs navigation: not in the 'static' and 'balance' start modes.
                    const canDriveHome = state.startMode !== 'static' && state.startMode !== 'balance';
                    if (fsmState == STATE.WORK_MODE && batteryMonitor.getNeedCharge() && !canDriveHome){
                        logStartupEvent(newStartupAttemptId(), 'battery.home_skipped', { detail: `mode=${state.startMode}` });
                    }

                    if (fsmState == STATE.DOCKED && !batteryMonitor.getNeedCharge() && batteryMonitor.getShouldAutoRestart()){
                        // Triggered when need_for_charge = false
    
                        endChargeProcedures(ws, state);
                    }
                }

                // P0-2 (minimal): the level, not only its change (see needChargeHandled); also the critical level.
                if (fsmState == STATE.WORK_MODE && !pauseInProgress && !needChargeHandled && batteryWantsHome(state)) {
                    needChargeHandled = true;
                    logStartupEvent(newStartupAttemptId(), 'battery.home_level', { detail: `need=${batteryMonitor.getNeedCharge()} ${batteryDetail()}` });
                    batteryMonitor.setShouldAutoRestart(true);
                    await needChargeHome(ws, state, robotName);
                }
                checkBatteryAlarm(ws, state);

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
            }       

            // Autonomy tour that went home by itself: dock (outside the battery block: works without a battery reading).
            // R3-7: not while Pausa runs (still WORK_MODE): Pausa's own end check decides (K8).
            if (AUTONOMY.ENABLED && state.pipelineState == STATE.WORK_MODE && !pauseInProgress) await checkTourHome(ws, state, robotName);

        } catch (error) {
            console.error('Error in global timer:', error);
        }
    }, POLLING_INTERVAL);
}

function stopPowerMonitor(){
    if (batteryInterval) {
        clearInterval(batteryInterval);
    }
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
        toLog('autonomy', `roslaunch --wait adriano_autonomy autonomy.launch ${AUTONOMY.ARGS} enable_social_events:=${AUTONOMY.WAVE} enable_head_sorry:=false enable_head_idle_looks:=${head}`), 'autonomy'),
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
// 2026-12-10 09:15 (measured): "start" during a conversation gives PAUSED/conversation, and the tour drove at 10:16 by
// itself. That is a started tour, not a refusal.
export const tourStarted = st => !!st && (TOUR_STARTED.includes(st.state) || (st.state === 'PAUSED' && st.reason === 'conversation'));
// The status line among other stdout lines: TOUR_STATUS_FILTER prints {"data": ...}; the old form was data: "...".
// 2026-12-10: this read still kept only 'data:' lines after 0ad1244, so every autostart ended "no tour status".
export const lastTourStatusLine = out => String(out || '').split('\n').map(l => l.trim())
    .filter(l => l.startsWith('{') || l.startsWith('data:')).pop();
const TOUR_REFUSED_GOAL = 'start_refused_another_goal_is_active';
const TOUR_START_WAIT_MS = 300000;
const TOUR_START_TRIES = 18;
const TOUR_START_POLL_MS = 5000;
let tourStartEpoch = 0;
const cancelTourStart = () => { tourStartEpoch++; };

async function startAutonomyTour(robotName, attemptId, { keepWaiting = () => true, onWait = () => {}, station = null } = {}) {
    const epoch = ++tourStartEpoch;   // a newer start ends an older wait: one start loop at a time
    const r = `/${robotName}`;
    stopTour(robotName);   // the two tours must never run together
    const node = await waitForNodes([AUTONOMY.NODE], 180000);   // its launch waits up to 120 s for its inputs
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
            `timeout 5 rostopic pub -1 ${topic} std_msgs/String "data: start${station ? ' ' + station : ''}" >/dev/null 2>&1; sleep 1; ` +
            `timeout 3 rostopic echo -n1 ${r}${AUTONOMY.TOUR_STATUS} 2>/dev/null | ${TOUR_STATUS_FILTER}; true`,
            { attemptId, stage: 'autonomy_tour_start' }, true);
        st = parseTourStatus(lastTourStatusLine(res && res.output));   // stdout may carry other lines
        if (tourStarted(st)) break;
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
    const ok = tourStarted(st);
    // F6 (2026-12-10): a refused "start" stays pending in the tour and fires after the foreign drive. The webapp gave up
    // and showed a failure, so the tour must not start by itself later: "stop" clears the pending start.
    if (!ok && st && st.reason === TOUR_REFUSED_GOAL) sendLocalCommand(`${AUTONOMY_SETUP()} && timeout 5 rostopic pub -1 ${topic} std_msgs/String "data: stop" >/dev/null 2>&1; true`);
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
// station (P5, Riprendi): continue the tour that Pausa interrupted at that station, also with the switch off.
// station: continue a stopped tour there (forces the start); startAt: where a NEW tour starts (J1), setting still applies.
async function autoStartTour(ws, state, robotName, attemptId, station = null, startAt = null) {
    try {
    const st = AUTONOMY.ENABLED ? await readTourStatus(robotName) : null;
    const setting = () => (station ? true : getSetting('tourAutostart'));
    const skip = tourAutostartSkip(AUTONOMY.ENABLED, setting(), state, st, batteryMonitor.getNeedCharge());
    if (skip) {
        if (AUTONOMY.ENABLED) logStartupEvent(attemptId, 'tour.autostart', { outcome: 'skipped', detail: skip });
        return false;
    }
    const at = station || startAt;
    logStartupEvent(attemptId, 'tour.autostart', { outcome: 'dispatched', detail: at ? `station=${at}` : '' });
    const keepWaiting = () => !tourAutostartSkip(true, setting(), state, null, batteryMonitor.getNeedCharge());
    const ok = await startAutonomyTour(robotName, attemptId, { keepWaiting, station: at });
    if (ok) setStartMode(ws, state, 'tour');
    logStartupEvent(attemptId, 'tour.autostart', { outcome: ok ? 'passed' : ok === null ? 'cancelled' : 'failed' });
    return !!ok;
    } catch (error) {
        logStartupEvent(attemptId, 'tour.autostart', { outcome: 'failed', detail: String(error && error.message).slice(0, 200) });
        return false;
    }
}

// --------------------- NAVIGAZIONE menu (direct targets, base PC) --------------------------------- //
// nav2points handles target_location inside its subscriber callback for the whole drive, so a new target waits
// until the current drive ends. Since 2026-11-30 it stops (no retry) when its move_base goal is PREEMPTED or
// RECALLED. So every command first cancels the move_base goal, waits 2 s (nav2points checks at 1 Hz), then acts.
// With AUTONOMY.ENABLED the autonomy tour also gets "stop", so the tour and a direct target never drive together.
// No single quotes: the same strings must also survive bash -c '...'.
// R3-8: "rostopic pub -1" stays up about 3 s after it publishes, so the cancel runs in the background, before the tour
// stop: a drive the tour did not start (nav2points) stops at once. Without the tour the cancel stays in the
// foreground, so the 2 s wait of "go" starts after it.
const NAV_CANCEL = r => `timeout 5 rostopic pub -1 ${r}/move_base/cancel actionlib_msgs/GoalID "{}"`;
const NAV_STOP = r => (AUTONOMY.ENABLED ? `(${NAV_CANCEL(r)} >/dev/null 2>&1 &) ; ` +
    `timeout 5 rostopic pub -1 ${r}${AUTONOMY.TOUR_TOPIC} std_msgs/String "data: stop"` : NAV_CANCEL(r));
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
    // MB = last move_base goal (id, status code, text), GR = nav2points goal_reached, TOUR = tour/status (latched),
    // AMCL = amcl_pose covariance (AMCL publishes only after it updates, so nothing while the robot stands still).
    status: robotName => `${ROS_COMMANDS.SETUP} && R=/${robotName}; ` +
        `{ timeout 3 rostopic echo -n1 $R/amcl_pose/pose/covariance 2>/dev/null | head -1 | sed "s/^/AMCL /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R/move_base/status 2>/dev/null | grep -E "^      id:|^    status: [0-9]|^    text:" | tail -3 | sed "s/^ */MB /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R/goal_reached 2>/dev/null | grep "^data:" | sed "s/^/GR /"; } & ` +
        `{ timeout 3 rostopic echo -n1 $R${AUTONOMY.TOUR_STATUS} 2>/dev/null | ${TOUR_STATUS_FILTER} | sed "s/^/TOUR /"; } & wait`
};

// Below the battery guard a target outside the polygon is refused, with a message on screen.
function batteryGuardOk(ws, target, attemptId) {
    if (navAllowedByBattery(target)) return true;
    logStartupEvent(attemptId, 'nav.target', { outcome: 'refused', detail: `${target} battery_guard ${batteryDetail()}` });
    showSyncedPopup(ws, { title: 'Batteria bassa', icon: 'warning',
        text: `Sotto il ${BATTERY_GUARD.level} % il robot resta nella zona vicino alla base: ${target} è fuori zona.` });
    return false;
}

function setNav(ws, state, data) {
    Object.assign(state, data);
    ws.send(JSON.stringify({ type: 'stateUpdate', data }));
}

// Direct target. Only in WORK_MODE after a full or tour start (navigation runs; not static, balance or paused).
// J2 (owner 2026-12-10, John): a manual target during the tour pauses the tour; when the robot reaches the target
// (move_base ACTIVE, then SUCCEEDED) the tour continues at the station after the nearest one (nextStation, as K5).
// Ends without a restart on another manual command (navRun), Pausa, Torna in base, emergency or Spegni (homeRun),
// or after NAV_RESUME_MAX_MS. Not for DockStation (Casa).
let navRun = 0;
const NAV_RESUME_MAX_MS = 600000;
export async function continueTourAfterTarget(ws, state, robotName, target, attemptId,
        now = () => Date.now(), sleep = ms => new Promise(r => setTimeout(r, ms))) {
    const run = navRun, home = homeRun, end = now() + NAV_RESUME_MAX_MS;
    const p = NAVIGATION_POSES[target], next = nextStation(p.x, p.y);
    let active = false;
    while (run === navRun && home === homeRun && now() < end) {
        await sleep(2000);
        let st = null;
        try { st = lastGoalStatus(await getTopicValue(`/${robotName}/move_base/status`)); } catch (e) { /* no reading */ }
        if (st === 1) active = true;
        if (active && st === 3) {
            if (run !== navRun || home !== homeRun || state.pipelineState != STATE.WORK_MODE) break;
            logStartupEvent(attemptId, 'nav.tour_continue', { detail: `${target} next=${next}` });
            return autoStartTour(ws, state, robotName, attemptId, next);
        }
    }
    logStartupEvent(attemptId, 'nav.tour_continue', { outcome: 'skipped', detail: `${target} run=${run === navRun} home=${home === homeRun}` });
    return false;
}

export async function navigateTo(ws, state, robotName, target, attemptId = newStartupAttemptId()) {
    if (!NAVIGATION_TARGETS.includes(target)) return false;   // also keeps the shell command to known words
    if (state.pipelineState != STATE.WORK_MODE || (state.startMode && state.startMode !== 'full' && state.startMode !== 'tour')) return false;
    if (!batteryGuardOk(ws, target, attemptId)) return false;
    navRun++;
    const resumeTour = AUTONOMY.ENABLED && state.startMode === 'tour' && target !== 'DockStation';
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }   // old tour nodes (harmless if absent)
    cancelTourStart();   // these commands send the tour "stop" (NAV_STOP): no waiting "start" after them
    setNav(ws, state, { navTarget: target, navMode: 'going' });
    logStartupEvent(attemptId, 'nav.target', { outcome: 'dispatched', detail: target });
    const ok = await sendCommand(navCommands.go(robotName, target), { attemptId, stage: 'nav_target' });
    if (ok && resumeTour) continueTourAfterTarget(ws, state, robotName, target, attemptId);   // not awaited
    return ok;
}

// Pausa and Interrompi both cancel the goal (nav2points has no pause). Pausa keeps the target for Riprova.
export async function stopNavigation(ws, state, robotName, mode, attemptId = newStartupAttemptId()) {
    navRun++;   // J2: no tour restart after an operator stop
    cutStation = null;   // R3-11
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    setNav(ws, state, { navMode: mode });
    logStartupEvent(attemptId, 'nav.stop', { outcome: 'dispatched', detail: mode });
    return sendCommand(navCommands.stop(robotName), { attemptId, stage: 'nav_stop' });
}

// "Sono a <stop>": manual relocalization. No motion; the tour and any goal stop first.
export async function relocalizeAt(ws, state, robotName, name, attemptId = newStartupAttemptId()) {
    if (!NAVIGATION_POSES[name]) return false;
    if (state.pipelineState != STATE.WORK_MODE && state.pipelineState != STATE.PAUSED) return false;
    navRun++;   // J2
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    setNav(ws, state, { navMode: 'interrupt' });
    logStartupEvent(attemptId, 'nav.relocalize', { outcome: 'dispatched', detail: name });
    return sendCommand(navCommands.relocalize(robotName, name), { attemptId, stage: 'nav_relocalize' });
}

// "Sblocca e riprova": clear the costmaps, then the last target again (same guards as a target).
export async function unstuckNavigation(ws, state, robotName, attemptId = newStartupAttemptId()) {
    const target = state.navTarget;
    if (!NAVIGATION_TARGETS.includes(target)) return false;
    if (state.pipelineState != STATE.WORK_MODE || (state.startMode && state.startMode !== 'full' && state.startMode !== 'tour')) return false;
    if (!batteryGuardOk(ws, target, attemptId)) return false;
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }
    cancelTourStart();
    setNav(ws, state, { navMode: 'going' });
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

async function checkForPowerOn(ws, robotName){

    // Wait for Power Alert Trigger before moving
    const powerIsOn = await waitForPowerAlertTrigger(ws, true);
    if (!powerIsOn) {
        return false;
    }

    return true;
}

export async function activateRobotProcedures(ws, robotName, attemptId) {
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

    // Docking Backward
    const backwardComplete =  await handleDockingMovement(ws, robotName, "backward", 0.5, attemptId);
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
export async function restartSpeech(ws, robotName, state) {
    const attemptId = newStartupAttemptId();
    // Owner 2026-12-10 (P4): only while working, never on the low-battery return (STT is off on purpose then).
    if (state && (state.pipelineState != STATE.WORK_MODE || batteryHomeActive)) {
        logStartupEvent(attemptId, 'speech.restart', { outcome: 'skipped', detail: `state=${state.pipelineState} battery_home=${batteryHomeActive}` });
        return false;
    }
    logStartupEvent(attemptId, 'speech.restart', { outcome: 'dispatched' });
    showLoading(true);
    try {
        sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && ${STOP_STT_LAUNCH}; rosnode kill /${robotName}/text2speech`);
        await new Promise(r => setTimeout(r, 3000));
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
        if (!(await robotPowerOnClick(ws, state, robotName, attemptId, 'full', false))) return false;   // its tour start is below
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

    // Owner 2026-12-14: a Start that reused a running roscore launched pilot.launch a second time; both inbound_data
    // nodes (the cmd_vel -> wheels bridge) exited, move_base planned, the wheels never moved and the start hung at the
    // dock. A partial start is refused here, before any drive, and the robot asks to be restarted.
    const bridge = await waitForNodes([`/${robotName}/inbound_data`], 10000);
    logStartupEvent(attemptId, 'startup.check', {
        stage: 'drive_bridge', outcome: bridge.ready ? 'passed' : 'failed', detail: bridge.missing.join(',')
    });
    if (!bridge.ready) {
        await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ( ${partialStartLineCommand(robotName)} )`,
            { attemptId, stage: 'drive_bridge' }, true);
        return false;
    }

    // Send to Target Location
    logStartupEvent(attemptId, 'startup.service', { stage: 'target_location', outcome: 'dispatched' });
    // The goal used to be lost: "rostopic pub -1" stays connected ~3 s, and nav2points subscribes later than that.
    // Wait (up to 120 s, on the base) until nav2points listens and move_base runs, then publish.
    const targetAccepted = await sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && for i in $(seq 120); do rostopic info /${robotName}/target_location 2>/dev/null | sed -n '/Subscribers:/,$p' | grep -q '/' && timeout 3 rostopic echo -n1 /${robotName}/move_base/status >/dev/null 2>&1 && break; sleep 1; done; rostopic pub -1 /${robotName}/target_location std_msgs/String "data: '${LAUNCH_COMMANDS.TARGET_LOC}'"`,
        { attemptId, stage: 'target_location' });
    if (!targetAccepted) return false;
    await new Promise(r => setTimeout(r, 4000));

    // Autonomy last, full mode only: it waits on the vision for scan, head yaw, speech2text and move_base before it starts.
    lastTourStatus = null; tourHomeDeadline = null; tourHomeDone = false;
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

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${STOP_STT_LAUNCH}`);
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

export const dockCommand = robotName => `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && rostopic pub -1 /${robotName}/target_location std_msgs/String "data: '${LAUNCH_COMMANDS.DOCK_STATION}'"`;

// Owner 2026-12-10 (P11): "the robot should eventually reach home, so no one-off solutions". Until goal_reached is True,
// a move_base goal that ended ABORTED, REJECTED, RECALLED or LOST, and stays so for HOME_RESEND_MS (nav2points may
// retry by itself first), gets DockStation again. SUCCEEDED (3) never does: the docking alignment runs after it.
// The wait ends only when a later Home, Pausa, Power Off or emergency bumps homeRun. The operator is told once,
// after HOME_ALERT_AFTER resends; the robot keeps trying.
export const HOME_RESEND_MS = 15000;
export const HOME_ALERT_AFTER = 3;
// K4 (owner 2026-12-10): SUCCEEDED (3) but no goal_reached for HOME_SUCCEEDED_MS: DockStation again (the docking
// alignment did not end at the base). The operator is told once, HOME_SUCCEEDED_ALERT_MS after the first SUCCEEDED.
export const HOME_SUCCEEDED_MS = 30000;
export const HOME_SUCCEEDED_ALERT_MS = 90000;
const GOAL_FAILED = [2, 4, 5, 8, 9];   // R3-7: PREEMPTED (2) too: the newest goal was cancelled and no newer one runs
// A finished goal drops out of status_list after a while: an empty list keeps the last status seen. Nothing seen yet
// counts as failed (DockStation never became a goal). After SUCCEEDED (the docking alignment) nothing is resent.
// The status of the newest goal in a "rostopic echo move_base/status" print: the last "status: N" of status_list.
// ponytail: last listed = newest (actionlib appends); compare goal_id stamps if that ever proves wrong.
export function lastGoalStatus(out) {
    const m = [...String(out || '').matchAll(/^\s*status:\s*(\d+)\s*$/gm)];
    return m.length ? Number(m[m.length - 1][1]) : null;
}
export async function waitHome(ws, robotName, run, now = () => Date.now(), sleep = ms => new Promise(r => setTimeout(r, ms))) {
    let failedSince = null, resends = 0, seen = null, succeededSince = null, succeededFirst = null, succeededAlert = false;
    while (run === homeRun) {
        if (await targetReachedCheck(robotName)) return true;
        let status = null;
        try { status = lastGoalStatus(await getTopicValue(`/${robotName}/move_base/status`)); } catch (e) { /* no reading */ }
        if (status !== null) seen = status;
        failedSince = seen === null || GOAL_FAILED.includes(seen) ? (failedSince === null ? now() : failedSince) : null;
        succeededSince = seen === 3 ? (succeededSince === null ? now() : succeededSince) : null;
        if (seen === 3 && succeededFirst === null) succeededFirst = now();
        if (succeededSince !== null && now() - succeededSince >= HOME_SUCCEEDED_MS && run === homeRun) {
            resends++; succeededSince = null; seen = null;   // the new goal's status replaces the old SUCCEEDED
            logStartupEvent(newStartupAttemptId(), 'home.resend', { detail: `status=3_no_goal_reached n=${resends}` });
            sendCommand(dockCommand(robotName));
        }
        if (succeededFirst !== null && !succeededAlert && now() - succeededFirst >= HOME_SUCCEEDED_ALERT_MS && run === homeRun) {
            succeededAlert = true;
            showSyncedPopup(ws, { title: 'Ritorno alla base difficile',
                text: 'Il robot è vicino alla base ma non riesce ad agganciarsi. Riprova da solo: controlla che la base sia libera.', icon: 'warning' });
        }
        if (failedSince !== null && now() - failedSince >= HOME_RESEND_MS && run === homeRun) {
            resends++; failedSince = null;
            logStartupEvent(newStartupAttemptId(), 'home.resend', { detail: `status=${status} n=${resends}` });
            sendCommand(dockCommand(robotName));
            if (resends === HOME_ALERT_AFTER) showSyncedPopup(ws, { title: 'Ritorno alla base difficile',
                text: `La navigazione ha fallito ${resends} volte. Il robot riprova da solo: controlla che la strada sia libera.`, icon: 'warning' });
        }
        await sleep(2000);
    }
    logStartupEvent(newStartupAttemptId(), 'home.wait_ended', { detail: `run=${run} newest=${homeRun} resends=${resends}` });
    return false;
}

export async function goHomeProcedures(ws, robotName, sendDock = true, battery = false, run = homeRun) {

    // No drive with the arm out (HANDSHAKE_CLEAR). After sayTiredBeforeHome the status is final: no wait.
    await sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && ( ${HANDSHAKE_CLEAR(`/${robotName}`)} )`, null, true);
    if (battery && AUTONOMY.ENABLED) return batteryHomeDrive(ws, robotName, sendDock, run);

    // Send Home
    await stopAutonomy(robotName, true);   // tour stop + engagement off; the node stays for the pose restore

    // Stop Face Tracking and Recognition (to do before adjust docking); the head controller back to the centre and off
    const headStopped = stopHead(robotName);
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_RECOGNITION}`);
    await new Promise(r => setTimeout(r, 3000));
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_TRACKING}`);
    await new Promise(r => setTimeout(r, 3000));
    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${STOP_STT_LAUNCH}`);
    await new Promise(r => setTimeout(r, 3000));
    await headStopped;
    
    // Navigation from current position to home room
    // sendDock false: the autonomy tour already published DockStation (its own return home); never a second one.
    if (sendDock) sendCommand(dockCommand(robotName));  // Doubled to be sure
    await new Promise(r => setTimeout(r, 4000));
    await stopAutonomy(robotName);   // now the node, the detector and their roslaunch parents (pose restored 0.4 s after DockStation)

    sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.SAY_MOVE_OVER}`);
    await new Promise(r => setTimeout(r, 1000));

    // Until the base is reached (P11: DockStation again after a failed drive; ends on Pausa, Power Off, emergency)
    await waitHome(ws, robotName, run);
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

// Battery go-home with the autonomy node in "homing" (needChargeHome): the base leaves at once. The autonomy node
// (asks to pass, head straight / face while speaking) and the head stack stay until the dock drive ends; STT is off
// (homingCommand, repeated here for the tour-HOME path). Then the same stops as the Home button, before the docking.
// The manual Home button keeps the old order (owner's rules name the battery go-home only).
async function batteryHomeDrive(ws, robotName, sendDock, run) {
    const local = `${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && `;
    sendLocalCommand(local + STOP_STT_LAUNCH);
    if (sendDock) sendCommand(dockCommand(robotName));
    logStartupEvent(newStartupAttemptId(), 'battery.homing_drive', { detail: `send_dock=${sendDock}` });
    if (!(await waitHome(ws, robotName, run))) return 0.0;   // superseded: the newer routine (or Pausa/Power Off) owns it
    await stopAutonomy(robotName);   // "stop" ends homing, then the node and the detector
    const headStopped = stopHead(robotName);
    sendLocalCommand(local + `rosnode kill /${robotName}${LAUNCH_COMMANDS.STOP_FACE_RECOGNITION} /${robotName}${LAUNCH_COMMANDS.STOP_FACE_TRACKING}`);
    await headStopped;
    sendLocalCommand(local + `timeout 5 rosservice call /${robotName}/set_idle_gesture "data: true"; true`);   // off since homingCommand
    // 2026-12-09: no SAY_MOVE_OVER here. It was launched after arrival, missed goal_reached and asked for space at
    // the base; during the drive the autonomy homing mode asks to pass itself.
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
export async function robotPowerOnClick(ws, state, robotName, attemptId = newStartupAttemptId(), mode, autoTour = true) {

    // Only straight after a failed stand-up (state persists across reloads; INIT means a full start).
    const retryStandUp = state.startFailed === 'stand_up' && state.pipelineState == STATE.STAND_UP;
    mode = retryStandUp ? (state.startMode || 'full') : (mode || 'full');
    logStartupEvent(attemptId, 'startup.begin', { pipelineState: state.pipelineState, isPowered: state.isPowered,
        detail: `mode=${mode}` + (retryStandUp ? ' retry_from=stand_up' : '') });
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
    if (!(await activateRobotProcedures(ws, robotName, attemptId))){
        logStartupEvent(attemptId, 'startup.failed', { stage: 'activate_robot', pipelineState: state.pipelineState });
        setStartFailed(ws, state, 'activate_robot');   // the finally below hides the overlay (John's fix)
        return false;
    }
    }
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.STAND_UP);
    logStartupEvent(attemptId, 'startup.state', { stage: 'stand_up', pipelineState: state.pipelineState });
    
    // Activate all the rest of nodes 
    const stoodUp = mode === 'static' ? await staticProcedures(ws, robotName, attemptId)
        : await standUpProcedures(ws, robotName, attemptId, { navigation: mode === 'full' });
    if (!stoodUp){
        logStartupEvent(attemptId, 'startup.failed', { stage: 'stand_up', pipelineState: state.pipelineState });
        setStartFailed(ws, state, 'stand_up');
        return false;
    }         
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.WORK_MODE);
    logStartupEvent(attemptId, 'startup.complete', { pipelineState: state.pipelineState });

    // Not awaited: Pausa and Torna in base stay usable while "start" is refused (drive to Mostra1). Only logged.
    // J1 (owner 2026-12-10, John): the startup drive already went to TARGET_LOC (Mostra1): the tour starts at the next one.
    if (autoTour) autoStartTour(ws, state, robotName, attemptId, null, routeAfter(LAUNCH_COMMANDS.TARGET_LOC));
    return true;
    } finally {
        showLoading(false);
    }
}

export async function robotPowerOffClick(ws, state, do_check = true, attemptId = newStartupAttemptId()) {

    logStartupEvent(attemptId, 'shutdown.begin', { pipelineState: state.pipelineState, doCheck: do_check });
    homeRun++; homeDrive = null;   // P11: a Home routine still waiting stops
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
let homeRun = 0;   // counts the Home routines started; a stuck one is replaced by the next Torna in base
let homeDrive = null;   // P5: the Home routine now driving ({run, battery}), for Pausa / Riprendi
let interruptedDrive = null;   // P5: what Pausa stopped: null | {kind: 'home', battery} | {kind: 'tour', station}
// R3-11 (owner 2026-12-10): the station the tour was driving to when Pausa cut the drive. Riprendi (and K7) continue
// there; the K5 station (interruptedDrive) only when the tour was not driving to a station. Owner: this must not
// survive a webapp restart, so it is kept in memory only (never in persistDrives / state.json) and cleared when used,
// on Interrompi and at the pipeline-state resets that clear homeDrive.
let cutStation = null;
const takeCutStation = () => { const s = cutStation; cutStation = null; return s; };
// K24 (owner 2026-12-10): both are also kept in the server's page state (state.json), so a page reload neither loses a
// Torna in base in progress nor the Riprendi target. updatePipelineState clears them at a normal start or stop.
function persistDrives(ws, state) {
    const data = { homeDrive: homeDrive ? { battery: homeDrive.battery } : null, interruptedDrive };
    if (state) Object.assign(state, data);
    try { ws.send(JSON.stringify({ type: 'stateUpdate', data })); } catch (e) { /* no socket (tests) */ }
}
// After a page reload (main.js): a non-battery Torna in base in WORK_MODE waits and docks again (no new DockStation:
// waitHome resends it if no goal runs); a battery one is restarted by the power monitor. PAUSED: Riprendi's target.
// R3-4: only the robot's own screen resumes (a second open page would start a second Home routine), and only with the
// ROS master answering. Not known (base still booting after a power cut) or down: the stored Home is dropped, so the
// kiosk is never locked under the spinner in an endless Home (K24).
export async function resumeDrivesAfterReload(ws, state, robotName) {
    if (state.pipelineState == STATE.PAUSED && state.interruptedDrive && !interruptedDrive) interruptedDrive = state.interruptedDrive;
    if (state.pipelineState == STATE.WORK_MODE && state.homeDrive && !state.homeDrive.battery && !homeDrive) {
        if (!isKioskPage(typeof location === 'undefined' ? null : location)) return;
        if ((await isRosMasterUp()) !== true) {
            logStartupEvent(newStartupAttemptId(), 'home.resume_after_reload', { outcome: 'skipped', detail: 'ros_master' });
            persistDrives(ws, state);   // homeDrive is null here: the stored one is cleared
            return;
        }
        logStartupEvent(newStartupAttemptId(), 'home.resume_after_reload', {});
        robotHomeClick(ws, state, robotName, { sendDock: false });
    }
}
// K5 (owner 2026-12-10): the Riprendi station comes from localization: the station after the nearest one in the tour
// route (NAVIGATION_TARGETS order, as tour.py WAYPOINTS). Paused at a station, the tour continues to the next one.
export function routeAfter(name) {   // J1: the station after `name` in the tour route; null if not a station
    const route = NAVIGATION_TARGETS.filter(t => t !== 'DockStation');
    const i = route.indexOf(name);
    return i < 0 ? null : route[(i + 1) % route.length];
}
export function nextStation(x, y) {
    const route = NAVIGATION_TARGETS.filter(t => t !== 'DockStation');
    let best = 0, bestD = Infinity;
    route.forEach((name, i) => { const p = NAVIGATION_POSES[name]; const d = (p.x - x) ** 2 + (p.y - y) ** 2; if (d < bestD) { bestD = d; best = i; } });
    return route[(best + 1) % route.length];
}
export const poseXY = out => {   // "rostopic echo -n1 amcl_pose" (latched): the first position x, y
    const m = String(out || '').match(/position:\s*x:\s*(-?[\d.eE+-]+)\s*y:\s*(-?[\d.eE+-]+)/);
    return m ? [Number(m[1]), Number(m[2])] : null;
};
async function stationFromPose(robotName) {
    let xy = null;
    try { xy = poseXY(await getTopicValue(`/${robotName}/amcl_pose`)); } catch (e) { /* no pose */ }
    return xy ? nextStation(xy[0], xy[1]) : null;
}
let pauseInProgress = false;   // K8: the power monitor leaves a battery return to Pausa's own end check
export async function robotHomeClick(ws, state, robotName, { sendDock = true, battery = false } = {}) {
    if (!(await masterReadyOrReset(ws, state, newStartupAttemptId(), 'home'))) return false;
    const run = ++homeRun;
    homeDrive = { run, battery }; persistDrives(ws, state);
    cancelTourStart();   // a waiting tour start sends no further "start"
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }

    // Battery return (2026-12-09): no spinner, it would cover the battery lock screen and Torna in base.
    showLoading(!batteryHomeActive);

    // Send Home
    const fwdDistance = await goHomeProcedures(ws, robotName, sendDock, battery, run);
    if (homeDrive && homeDrive.run === run) { homeDrive = null; persistDrives(ws, state); }   // arrived (or stopped)
    if (run !== homeRun) {   // a later Torna in base took over (this one was stuck): only the newest one docks
        logStartupEvent(newStartupAttemptId(), 'home.superseded', { detail: `run=${run} newest=${homeRun}` });
        return false;
    }

    // Dock to charging station
    const dockProc= await dockingProcedures(ws, state, fwdDistance, robotName);

    showLoading(false);

}

// Riprendi / Pausa / Torna in base need the ROS master that only Avvia starts. 2026-12-02: after a power cut the
// saved state still said PAUSED, Riprendi launched speech and head with no master and spun for 2 minutes.
// Master refused: nothing is launched, the state goes back to INIT (Avvia) and the operator is told. Unknown
// (null: base booting, network) does not block: the procedure runs as before.
// The check can take up to 6 s (isRosMasterUp timeout): the spinner goes up at once, so the operator sees that the tap
// was taken and a second tap cannot start the same procedure twice (the overlay covers the buttons). Master up or
// unknown: the spinner stays, the procedure keeps it and takes it down at its end. Refused: taken down here.
// preflightRunning: a second check while one is running (another tap that got through) is refused as "busy".
let preflightRunning = false;
async function masterReadyOrReset(ws, state, attemptId, action) {
    if (preflightRunning) {
        logStartupEvent(attemptId, `${action}.busy`, { stage: 'ros_master', outcome: 'skipped', pipelineState: state.pipelineState });
        return false;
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
        text: 'Il sistema di Adriano è spento (per esempio dopo un riavvio). Premi "Accendi Adriano" per farlo ripartire.',
        icon: 'warning'
    });
    return false;
}

export async function restartFromPauseProcedures(ws, state, robotName) {
    const attemptId = newStartupAttemptId();
    logStartupEvent(attemptId, 'resume.begin', { pipelineState: state.pipelineState, detail: `mode=${state.startMode}` });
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

    if (!(await ensureSpeechReady(robotName, attemptId))) {
        logStartupEvent(attemptId, 'resume.failed', { stage: 'speech', pipelineState: state.pipelineState });
        showSyncedPopup(ws, {
            title: 'Voce non pronta',
            text: 'Il riconoscimento vocale o la sintesi vocale non sono partiti. Il robot resta in pausa.',
            icon: 'error'
        });
        return false;
    }

    // Autonomy again, full start only (it waits for its inputs on the vision; the tour stays idle until a new "start")
    if (autonomyRuns) {
        lastTourStatus = null; tourHomeDone = false;
        await startAutonomy(robotName, attemptId, headStackOn(mode));
        // Spinner until the node (and the wave detector) run. Measured 2026-12-01: the node was up 7 s after dispatch.
        // A miss does not keep the robot paused (speech works); it is logged and shown.
        const nodes = [AUTONOMY.NODE, ...(AUTONOMY.WAVE ? [`/${robotName}${AUTONOMY.DETECTOR}`] : [])];
        const up = await waitForNodes(nodes, RESUME_AUTONOMY_MS);
        logStartupEvent(attemptId, 'resume.check', { stage: 'autonomy', outcome: up.ready ? 'passed' : 'failed', detail: up.missing.join(',') });
        if (!up.ready) showSyncedPopup(ws, { title: 'Autonomia non partita',
            text: `Non attivi dopo ${RESUME_AUTONOMY_MS / 1000} s: ${up.missing.join(', ')}. Il robot parla, ma il tour non partirà.`, icon: 'warning' });
    }

    // Notify next workflow state
    updatePipelineState(ws, state, STATE.WORK_MODE);
    logStartupEvent(attemptId, 'resume.complete', { pipelineState: state.pipelineState });
    // P5: continue the drive Pausa interrupted. Not awaited.
    const drive = interruptedDrive; interruptedDrive = null; persistDrives(ws, state);
    logStartupEvent(attemptId, 'resume.drive', { detail: JSON.stringify(drive) });
    if (drive && drive.kind === 'home') { if (!drive.battery) homeAndShow(ws, state, robotName); }
    else autoStartTour(ws, state, robotName, attemptId, takeCutStation() || (drive && drive.station));   // IDLE after the relaunch; R3-11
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
    const attemptId = newStartupAttemptId();
    logStartupEvent(attemptId, 'pause.begin', { pipelineState: state.pipelineState, detail: `mode=${state.startMode}` });
    // false = not paused; the caller then reads pipelineState (INIT here) and shows Avvia.
    if (!(await masterReadyOrReset(ws, state, attemptId, 'pause'))) return false;
    pauseInProgress = true;   // K8; cleared in the finally below
    try {
    // Speech first, not awaited, so the autonomy stop below is not delayed: a live speech2text beeps on "Adriano".
    const killSpeech = () => sendLocalCommand(`${ROS_COMMANDS.SETUP_LOCAL} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.KILL_SPEECH}`,
        { attemptId, stage: 'kill_speech' });
    killSpeech();
    cancelTourStart();   // a waiting tour start sends no further "start"
    // Owner 2026-12-10 (P5): Pausa stops every drive and remembers it; Riprendi continues it. A Home drive: home again
    // (the low-battery one is restarted by the power monitor in WORK_MODE). A tour: the same station. Nothing else
    // (the startup drive): the autostart, which starts at Mostra1.
    // K5 (owner 2026-12-10): the base stops FIRST, then the station is read (localization, see nextStation).
    const wasTour = AUTONOMY.ENABLED && !homeDrive && state.startMode === 'tour';
    interruptedDrive = homeDrive ? { kind: 'home', battery: homeDrive.battery } : null;
    // R3-11: the station the tour was driving to, from the last tour/status read (in memory: no delay before the stop;
    // after the stop the tour says STOPPED). Not in DWELL (at the station: K5 gives the next one) or GO_HOME.
    const lt = lastTourStatus;
    cutStation = wasTour && lt && ['NAVIGATING', 'PAUSED', 'RETRY'].includes(lt.state) && routeAfter(lt.station) ? lt.station : null;
    homeRun++; homeDrive = null;   // P11: a Home routine still waiting stops
    sendCommand(navCommands.stop(robotName), { attemptId, stage: 'nav_stop' });   // tour stop + move_base cancel
    if (wasTour) { const station = await stationFromPose(robotName); if (station) interruptedDrive = { kind: 'tour', station }; }
    persistDrives(ws, state);
    logStartupEvent(attemptId, 'pause.drive', { detail: `${JSON.stringify(interruptedDrive)} cut=${cutStation}` });
    if (state.startMode === 'tour') { stopTour(robotName); setStartMode(ws, state, 'full'); }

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
    if (!check.gone) {
        logStartupEvent(attemptId, 'pause.check', { stage: 'nodes', outcome: 'retry', detail: check.alive.join(',').slice(0, 200) });
        killSpeech();
        await stopAutonomy(robotName);
        check = await waitForNodesGone(pauseNodes(robotName), PAUSE_PROCS, PAUSE_RETRY_MS);
    }
    // K8 (owner 2026-12-10): a battery return that came due during Pausa wins: Pausa ends as a battery return (screen,
    // LED, Pausa locked, state WORK_MODE). The speech and autonomy nodes are already stopped: the webapp drives home.
    if (batteryWantsHome(state)) {
        needChargeHandled = true; interruptedDrive = null; cutStation = null; persistDrives(ws, state);
        lastTourStatus = null;   // the autonomy node is gone: its last status must not send needChargeHome to wait for it
        batteryMonitor.setShouldAutoRestart(true);
        logStartupEvent(attemptId, 'pause.battery_wins', { detail: batteryDetail() });
        await needChargeHome(ws, state, robotName);
        return true;   // the button handler sets isRunning = false, as a battery return does
    }
    if (!check.gone) {
        logStartupEvent(attemptId, 'pause.failed', { stage: 'nodes', pipelineState: state.pipelineState, detail: check.alive.join(',').slice(0, 200) });
        // K7 (owner 2026-12-10): the robot stays in WORK_MODE, so it goes on with the drive Pausa cancelled.
        const drive = interruptedDrive; interruptedDrive = null; persistDrives(ws, state);
        logStartupEvent(attemptId, 'pause.failed_drive_restart', { detail: JSON.stringify(drive) });
        if (drive && drive.kind === 'home') { if (drive.battery) needChargeHandled = false; else homeAndShow(ws, state, robotName); }
        // R3-3 (owner 2026-12-10): no navigateTo when the tour start fails or is cancelled. Its NAV_STOP, minutes later,
        // cancelled a Torna in base pressed after the failure popup. A Torna in base also ends this start (cancelTourStart).
        // R3-11: the station the tour was driving to, else the K5 one.
        else if ((drive && drive.kind === 'tour') || cutStation) autoStartTour(ws, state, robotName, attemptId, takeCutStation() || drive.station);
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
    } finally {
        pauseInProgress = false;
    }
}

// Low battery at the base: the base line, then (Settings "Auto power-off at the dock", default ON since 2026-12-09:
// no charger, the battery is changed by hand) the power-off 15 s later. 2026-11-30 (John): off = the robot stays on.
async function lowBatteryAtBase(ws, state, robotName) {
    await loadSettings();
    if (batteryMonitor.getBatteryLevel() >= 20) return;
    const attemptId = newStartupAttemptId();
    const auto = getSetting('autoShutdownOnDock');
    logStartupEvent(attemptId, auto ? 'shutdown.auto' : 'shutdown.auto_skipped',
        { detail: `${auto ? 'reason=low_battery_docked' : 'setting=off'} ${batteryDetail()}` });
    if (auto) {
        await new Promise(r => setTimeout(r, 15000));
        robotPowerOffClick(ws, state, false, attemptId);
    }
}

export async function dockingProcedures(ws, state, maxLinDistance, robotName) {
    // Owner 2026-12-10 (P6, F11): the base line BEFORE stopRobotMovement, whose stopAudio kills text2speech ~12 s later.
    const low = maxLinDistance == 0.0 && batteryMonitor.getBatteryLevel() < 20;
    if (low) await sayBaseLine(robotName);

    // Kill all movement
    stopRobotMovement(ws, robotName);

    // Prepare to docking Forward
    const forwardComplete =  await handleDockingMovement(ws, robotName, "forward", maxLinDistance);
    // 2026-12-09 16:05: the forward docking failed (two Home routines collided) and the routine returned here, so the
    // robot at the base with 12 % battery never said the base line nor powered off. The low-battery block runs anyway.
    if (!forwardComplete) logStartupEvent(newStartupAttemptId(), 'docking.forward_failed', { detail: batteryDetail() });
    if (low) await lowBatteryAtBase(ws, state, robotName);
    if (!forwardComplete) return false;

    // Notify next workflow state
    updatePipelineState(ws, state, STATE.DOCKED);

    return true;
}

// ----------- ASYNC ROUTINES WITH STATE CHANGE -------------------- //
export async function endChargeProcedures(ws, state) {
    
    // Stop Robot
    stopRobot(ws);
    
    // Notify next workflow state
    updatePipelineState(ws, state, STATE.RESTART_AUTO);

    // Reload the web page and force clear the cache
    window.location.reload(true);

    return true;
}

export async function restartAuto(ws, state, robotName) {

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
    
    robotPowerOnClick(ws, state, robotName);   //Restart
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

export async function emergencyButtonPressed(ws, state, robotName) {
    cancelTourStart();   // a waiting tour start sends no further "start"
    homeRun++; homeDrive = null;   // P11: a Home routine still waiting stops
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
