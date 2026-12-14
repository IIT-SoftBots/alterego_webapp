// Settings and Status panels (Admin Menu). Touch screen only: big buttons, no typed input.
import { batteryMonitor } from './batterymonitor.js';
import { ROS_COMMANDS, STATE, NAVIGATION_TARGETS, NAVIGATION_POSES, GESTURE_MANAGER } from './constants.js';
import { showSyncedPopup } from './api.js';
import { loadSettings, saveSetting } from './settings.js';
import { applySounds, applyHeadMotion, stopBreath, startBreathNow, restartSpeech, parseTourStatus, navCommands, navigateTo, stopNavigation, robotPowerOffClick, retryNavigation, relocalizeAt, unstuckNavigation } from './workflow.js';
import { handleStartMode } from './handlerButtonClick/handleMainButtonClick.js';
import { closeAdminMenu } from './utils.js';
import { newStartupAttemptId, logStartupEvent } from './startupLog.js';

const NODE_GROUPS = [
    ['Core', ['/rosout']],
    ['Speech', ['/text2speech', '/speech2text']],
    ['Perception', ['/face_tracker', '/face_recognition']],
    ['Head controller', ['/head_command_arbiter', '/head_attention']],
    ['Body', GESTURE_MANAGER.ENABLED ? ['/bag_gesture_manager_node', '/gesture_manager_node'] : ['/rosbag_play']],
    ['Navigation', ['/move_base', '/navigation']],
    ['Tour', ['/obstacle_manager', '/navigation_server', '/top_level_state_machine_node']]
];
const STATE_NAMES = Object.keys(STATE).reduce((m, k) => { m[STATE[k]] = k; return m; }, {});

let ctx;            // { getWs, state, robotName }
let statusTimer = null;

const $ = (sel) => document.querySelector(sel);
const robotIsUp = () => ctx.state.pipelineState == STATE.WORK_MODE || ctx.state.pipelineState == STATE.PAUSED;

function renderToggles(settings) {
    document.querySelectorAll('#settingsPanel [data-setting]').forEach(btn => {
        const on = settings[btn.dataset.setting] === true;
        btn.classList.toggle('on', on);
        btn.textContent = on ? 'ON' : 'OFF';
    });
}

async function toggleSetting(key) {
    const current = (await loadSettings())[key];
    const settings = await saveSetting(key, !current);
    renderToggles(settings);
    const { state, robotName } = ctx;
    // Apply at once where it is safe; otherwise the value is used at the next start or resume.
    if (key === 'headMotion' && robotIsUp() && !(settings.headMotion && state.startMode === 'static')) {
        applyHeadMotion(robotName, settings.headMotion);
    }
    if (['vadBeep', 'wakeBeep', 'statusSounds'].includes(key) && robotIsUp()) applySounds(robotName);
    if (key === 'gestures' && state.pipelineState == STATE.WORK_MODE) {
        if (!settings.gestures) stopBreath(robotName);
        else if (state.startMode !== 'static') startBreathNow(robotName);
    }
}

async function refreshLog() {
    try {
        const rows = await (await fetch('/api/startup-log/recent')).json();
        $('#sgLog').textContent = rows.length ? rows.map(r =>
            `${(r.serverTime || '').slice(11, 19)} ${r.event}${r.stage ? ' ' + r.stage : ''}` +
            `${r.outcome ? ' ' + r.outcome : ''}${r.detail ? ' (' + r.detail + ')' : ''}`).join('\n') : 'No events since the webapp started.';
    } catch (error) {
        $('#sgLog').textContent = 'Log not available: ' + error.message;
    }
}

function tile(label, ok, text) {
    const cls = ok === null ? 'na' : (ok ? 'ok' : 'bad');
    return `<div class="sg-tile ${cls}"><b>${label}</b>${text || (ok === null ? 'n/a' : (ok ? 'OK' : 'missing'))}</div>`;
}

async function refreshStatus() {
    const { state, robotName } = ctx;
    let status = null, nodes = null;
    try { status = await (await fetch('/api/status')).json(); } catch (error) { /* shown as n/a */ }
    try {
        const r = await fetch('/grep-command', {
            method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ command: `${ROS_COMMANDS.SETUP} && rosnode list` })
        });
        const out = r.ok ? ((await r.json()).output || '') : null;
        // /grep-command returns stdout only: with the master down, rosnode list prints nothing.
        const listed = out === null ? null : new Set(out.split(/\r?\n/).map(s => s.trim()));
        nodes = listed && listed.has('/rosout') ? listed : null;
    } catch (error) { /* shown as n/a */ }
    const age = batteryMonitor.getReadingAgeMs();
    const fresh = age !== null && age < 10000;
    let html = '<div class="sg-group">Robot</div><div class="sg-tiles">' +
        tile('State', true, `${STATE_NAMES[state.pipelineState] || state.pipelineState}${state.startMode ? ' · ' + state.startMode : ''}`) +
        tile('Battery', age === null ? null : fresh, age === null ? 'no reading' :
            `${batteryMonitor.getBatteryLevel()} % · ${Math.round(age / 1000)} s ago${batteryMonitor.getIsCharging() ? ' · charging' : ''}${batteryMonitor.getIsDocked() ? ' · docked' : ''}`) +
        '</div><div class="sg-group">PCs</div><div class="sg-tiles">' +
        tile('Base PC', status ? status.base.reachable : null, status && status.base.reachable ? `up ${Math.round(status.base.uptimeS / 60)} min` : 'not reachable') +
        tile('Vision PC', status ? true : null, status ? `up ${Math.round(status.vision.uptimeS / 60)} min · disk ${status.vision.diskFree} free` : '') +
        '</div><div class="sg-group">Speech servers</div><div class="sg-tiles">' +
        (status ? status.backends.map(b => tile(b.name.toUpperCase(), b.ok, b.ok ? 'answers' : 'no answer')).join('') : tile('Backends', null)) +
        '</div>';
    html += `<div class="sg-group">ROS ${nodes ? '' : '(master not running or base not reachable)'}</div>`;
    for (const [group, names] of NODE_GROUPS) {
        html += `<div class="sg-note">${group}</div><div class="sg-tiles">` + names.map(n => {
            const full = n === '/rosout' ? n : `/${robotName}${n}`;
            return tile(n.slice(1), nodes ? nodes.has(full) : null);
        }).join('') + '</div>';
    }
    if (status) html += `<div class="sg-note">Webapp ${status.webapp.branch} @ ${status.webapp.commit}</div>`;
    $('#sgStatus').innerHTML = html;
}

async function onRestartSpeech() {
    const { state, robotName } = ctx;
    const ws = ctx.getWs();
    if (!robotIsUp()) {
        await showSyncedPopup(ws, { title: 'Restart speech', text: 'Start the robot first.', icon: 'info' });
        return;
    }
    const ok = await showSyncedPopup(ws, {
        title: 'Restart speech', text: 'Speech recognition and synthesis will restart (about 1 minute). Continue?',
        icon: 'warning', showCancelButton: true, confirmButtonText: 'OK'
    });
    if (!ok) return;
    const ready = await restartSpeech(ws, robotName, state);
    await showSyncedPopup(ws, ready
        ? { title: 'Voce pronta', text: 'Riconoscimento e sintesi vocale attivi.', icon: 'success', timer: 3000, showConfirmButton: false }
        : { title: 'Voce non pronta', text: 'Vedi Impostazioni > Generale > Startup log.', icon: 'error' });
}

// Owner 2026-12-14: power off where the robot stands, from any state (Spegni on the main screen is offered only at
// the base or before a start). Every node stops, the balance controller too: a person must hold the robot.
async function onShutdownHere() {
    const { state, robotName } = ctx;
    const ws = ctx.getWs();
    const ok = await showSyncedPopup(ws, {
        title: 'Spegni qui', icon: 'warning', showCancelButton: true, cancelButtonText: 'Annulla',
        confirmButtonText: 'Sì, spegni qui', allowOutsideClick: false, allowEscapeKey: false,
        text: 'Adriano si ferma qui, senza tornare in base, e i computer si spengono. Il robot perde l\'equilibrio: una persona deve tenerlo. Continuare?'
    });
    const id = newStartupAttemptId();
    logStartupEvent(id, 'shutdown.here', { outcome: ok ? 'accepted' : 'cancelled', pipelineState: state.pipelineState });
    if (!ok) return;
    closePanels();
    if (robotIsUp()) await stopNavigation(ws, state, robotName, 'interrupt', id);   // no drive while the nodes stop
    robotPowerOffClick(ws, state, true, id);
    state.isPowered = false;
    ws.send(JSON.stringify({ type: 'stateUpdate', data: { isPowered: false } }));
}

// ---------------- Navigazione ----------------
const GOAL_STATUS = ['in attesa', 'in corso', 'annullato', 'arrivato', 'fallito', 'rifiutato',
    'annullamento…', 'annullamento…', 'annullato', 'perso'];
const NAV_MODE = { going: 'in viaggio', pause: 'in pausa', interrupt: 'interrotto' };
const navAllowed = () => ctx.state.pipelineState == STATE.WORK_MODE &&
    (!ctx.state.startMode || ctx.state.startMode === 'full' || ctx.state.startMode === 'tour');

async function refreshNav() {
    const { state, robotName } = ctx;
    let out = null;
    try {
        const r = await fetch('/grep-command', {
            method: 'POST', headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ command: navCommands.status(robotName) })
        });
        out = r.ok ? ((await r.json()).output || '') : null;
    } catch (error) { /* shown as n/a */ }
    const lines = out === null ? [] : out.split(/\r?\n/);
    const pick = (prefix) => lines.filter(l => l.startsWith(prefix)).map(l => l.slice(prefix.length));
    const mb = pick('MB ');
    const code = (mb.find(l => l.startsWith('status:')) || '').replace('status:', '').trim();
    const goalId = (mb.find(l => l.startsWith('id:')) || '').replace(/^id:\s*"?/, '').replace(/"$/, '');
    const text = (mb.find(l => l.startsWith('text:')) || '').replace(/^text:\s*"?/, '').replace(/"$/, '');
    const owner = /adriano_autonomy/.test(goalId) ? 'tour' : (/navigation/.test(goalId) ? 'nav2points' : (goalId ? 'altro' : ''));
    const gr = (pick('GR ')[0] || '').replace('data:', '').trim();
    const tour = parseTourStatus(pick('TOUR ')[0]);
    // AMCL: x and y variance (covariance[0], [7]) and yaw variance ([35]) -> standard deviations.
    let loc = null;
    try {
        const c = JSON.parse((pick('AMCL ')[0] || '').trim());
        if (Array.isArray(c) && c.length === 36) loc = { xy: Math.sqrt(Math.max(c[0], c[7])), yaw: Math.sqrt(c[35]) * 180 / Math.PI };
    } catch (error) { loc = null; }
    const locOk = loc ? (loc.xy < 0.5 && loc.yaw < 20 ? true : false) : null;
    const locText = loc ? `${loc.xy < 0.5 && loc.yaw < 20 ? 'buona' : (loc.xy < 1.5 ? 'incerta' : 'persa')} · ±${loc.xy.toFixed(2)} m ±${Math.round(loc.yaw)}°`
        : 'nessun aggiornamento (robot fermo?)';
    const mbOk = out === null ? null : (code === '' ? true : ['0', '1', '3'].includes(code));
    $('#navState').innerHTML =
        tile('Obiettivo', state.navTarget ? true : null, state.navTarget ? `${state.navTarget} · ${NAV_MODE[state.navMode] || ''}` : 'nessuno') +
        tile('move_base', mbOk, out === null ? 'non raggiungibile' : (code === '' ? 'nessun obiettivo' :
            `${GOAL_STATUS[Number(code)] || code}${owner ? ' · ' + owner : ''}${text ? ' · ' + text : ''}`)) +
        tile('Localizzazione', locOk, locText) +
        tile('nav2points', gr === '' ? null : gr === 'True', gr === '' ? 'fermo' : (gr === 'True' ? 'arrivato' : 'in viaggio')) +
        tile('Tour', tour ? !['NAVIGATING', 'RETRY', 'DWELL', 'PAUSED'].includes(tour.state) : null,
            tour ? `${tour.state}${tour.station ? ' · ' + tour.station : ''}` : 'non attivo') +
        (navAllowed() ? '' : '<div class="sg-note">Comandi disponibili solo con il robot al lavoro (avvio completo).</div>');
}

// Also used by the quick "Navigazione" button under the status (js/navigation.js): one path for every goal.
export async function onNavTarget(target) {
    const ws = ctx.getWs();
    if (!navAllowed()) {
        await showSyncedPopup(ws, { title: 'Navigazione', text: 'Accendi prima Adriano (avvio completo).', icon: 'info' });
        return;
    }
    const ok = await showSyncedPopup(ws, {
        title: `Vai a ${target}`, text: 'Il robot si muove da solo. Libera lo spazio. Continuare?',
        icon: 'warning', showCancelButton: true, confirmButtonText: 'OK', cancelButtonText: 'Annulla'
    });
    if (ok) await navigateTo(ws, ctx.state, ctx.robotName, target);
    refreshNav();
}

async function onNavCommand(cmd) {
    const ws = ctx.getWs();
    // Stop commands always go out (also when the state is unclear): they only cancel goals.
    if (cmd === 'unstuck') {
        if (!navAllowed() || !ctx.state.navTarget) {
            await showSyncedPopup(ws, { title: 'Sblocca e riprova', text: ctx.state.navTarget ? 'Accendi prima Adriano (avvio completo).' : 'Nessun obiettivo da ripetere.', icon: 'info' });
            return;
        }
        const ok = await showSyncedPopup(ws, { title: 'Sblocca e riprova', text: `Il robot riparte verso ${ctx.state.navTarget}. Libera lo spazio. Continuare?`,
            icon: 'warning', showCancelButton: true, confirmButtonText: 'OK', cancelButtonText: 'Annulla' });
        if (ok) await unstuckNavigation(ws, ctx.state, ctx.robotName);
        refreshNav();
        return;
    }
    if (cmd === 'retry') {
        if (!navAllowed() || !ctx.state.navTarget) {
            await showSyncedPopup(ws, { title: 'Riprova', text: ctx.state.navTarget ? 'Accendi prima Adriano (avvio completo).' : 'Nessun obiettivo da ripetere.', icon: 'info' });
            return;
        }
        await retryNavigation(ws, ctx.state, ctx.robotName);
    } else {
        await stopNavigation(ws, ctx.state, ctx.robotName, cmd);
    }
    refreshNav();
}

async function onRelocalize(name) {
    const ws = ctx.getWs();
    if (ctx.state.pipelineState != STATE.WORK_MODE && ctx.state.pipelineState != STATE.PAUSED) {
        await showSyncedPopup(ws, { title: 'Localizzazione', text: 'Accendi prima Adriano.', icon: 'info' });
        return;
    }
    const ok = await showSyncedPopup(ws, { title: `Sono a ${name}`, text: `Il robot è davvero su ${name}, girato come al solito? Il robot si ferma e la sua posizione viene reimpostata.`,
        icon: 'warning', showCancelButton: true, confirmButtonText: 'Sì', cancelButtonText: 'Annulla' });
    if (ok) await relocalizeAt(ws, ctx.state, ctx.robotName, name);
    refreshNav();
}

export function openNavPanel() {
    openPanel('#navPanel');
    refreshNav();
    statusTimer = setInterval(refreshNav, 2000);
}

function openPanel(id) {
    closeAdminMenu();
    $(id).classList.add('open');
}

function closePanels() {
    document.querySelectorAll('.sg-panel').forEach(p => p.classList.remove('open'));
    clearInterval(statusTimer);
    statusTimer = null;
}

export async function openSettingsPanel() {
    openPanel('#settingsPanel');
    renderToggles(await loadSettings());
    refreshLog();
}

export function openStatusPanel() {
    openPanel('#statusPanel');
    refreshStatus();
    statusTimer = setInterval(refreshStatus, 5000);
}

export function initSettingsPanel(context) {
    ctx = context;
    document.querySelectorAll('.sg-panel [data-close]').forEach(b => b.addEventListener('click', closePanels));
    document.querySelectorAll('#settingsPanel .sg-tab').forEach(tab => tab.addEventListener('click', () => {
        document.querySelectorAll('#settingsPanel .sg-tab').forEach(t => t.classList.toggle('active', t === tab));
        document.querySelectorAll('#settingsPanel .sg-section').forEach(s => s.classList.toggle('active', s.dataset.section === tab.dataset.tab));
    }));
    document.querySelectorAll('#settingsPanel [data-setting]').forEach(b =>
        b.addEventListener('click', () => toggleSetting(b.dataset.setting)));
    document.querySelectorAll('#settingsPanel [data-start]').forEach(b => b.addEventListener('click', () => {
        closePanels();
        handleStartMode(ctx.getWs(), ctx.state, ctx.robotName, b.dataset.start);
    }));
    $('#navTargets').innerHTML = NAVIGATION_TARGETS.map(t => `<button class="sg-action" data-target="${t}">${t}</button>`).join('');
    document.querySelectorAll('#navTargets [data-target]').forEach(b => b.addEventListener('click', () => onNavTarget(b.dataset.target)));
    $('#navLocTargets').innerHTML = Object.keys(NAVIGATION_POSES).map(t => `<button class="sg-action" data-loc="${t}">Sono a ${t}</button>`).join('');
    document.querySelectorAll('#navLocTargets [data-loc]').forEach(b => b.addEventListener('click', () => onRelocalize(b.dataset.loc)));
    document.querySelectorAll('#navPanel [data-nav]').forEach(b => b.addEventListener('click', () => onNavCommand(b.dataset.nav)));
    $('#settingsPanel [data-action="refreshLog"]').addEventListener('click', refreshLog);
    $('#settingsPanel [data-action="restartSpeech"]').addEventListener('click', onRestartSpeech);
    $('#settingsPanel [data-action="shutdownHere"]').addEventListener('click', onShutdownHere);
}
