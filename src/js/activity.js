// What the robot is doing right now, in simple words (John, 2026-12-01).
// Shown big on the lock screen and as "Adesso" in the "Stato del robot" panel.
// Data: GET /api/activity (activity-routes.js) + the webapp's own state (pipelineState, docked).
import { STATE } from './constants.js';
import { face } from './robotFace.js';
import { fitOneLine } from './fitText.js';

const POLL_MS = 2000;

let pipelineState = STATE.INIT;
let docked = false;
let batteryHome = false;    // low-battery return home running (owner 2026-12-09): own lock screen, Pausa locked
let last = null;            // last /api/activity answer
let failed = false;

export function getRobotState() {
    return { pipelineState, docked, batteryHome };
}

// workflow.js: true when the low-battery return home starts, false at DOCKED / power-off / INIT
export function setBatteryHome(on) {
    batteryHome = !!on;
    draw();
}

// Low-battery return home: wins over everything else, also over "Sto parlando" (the robot repeats its
// "make space" line during the drive). The tone-battery icon blinks.
export const BATTERY_HOME_SCREEN = { icon: 'fa-battery-quarter', text: 'Batteria scarica: torno alla base',
    sub: 'Lasciatemi passare, per favore', tone: 'battery', face: 'move' };

// Called by updateUI / the battery monitor
export function setRobotState(newPipelineState, isDocked) {
    if (newPipelineState !== undefined && newPipelineState !== null) pipelineState = newPipelineState;
    if (isDocked !== undefined) docked = !!isDocked;
    draw();
}

function station(name) {
    // "Mostra1" -> "Mostra 1"
    return String(name || '').replace(/^([A-Za-z]+)(\d+)$/, '$1 $2');
}

function minutes(seconds) {
    const m = Math.ceil(seconds / 60);
    return m <= 1 ? 'meno di un minuto' : `${m} minuti`;
}

// returns { icon, text, sub, tone }
export function describe(a, state, isDocked, onBatteryHome = false) {
    if (onBatteryHome && state !== STATE.DOCKED) return Object.assign({}, BATTERY_HOME_SCREEN);
    const tour = a && a.tour;
    let base = null;

    if (tour) {
        const s = station(tour.station);
        switch (tour.state) {
            case 'NAVIGATING': base = { icon: 'fa-person-walking', text: `Sto andando a ${s}`, tone: 'move' }; break;
            case 'DWELL':      base = { icon: 'fa-location-dot', text: `Sono arrivato a ${s}`, tone: 'ok',
                                        sub: tour.dwell_left ? `Riparto tra ${minutes(tour.dwell_left)}` : '' }; break;
            case 'PAUSED':     base = tour.reason === 'conversation'
                                        ? { icon: 'fa-comments', text: 'Mi sono fermato a parlare', sub: `Poi vado a ${s}`, tone: 'talk' }
                                        : { icon: 'fa-pause', text: 'Giro in pausa', sub: `Prossima tappa: ${s}`, tone: 'wait' }; break;
            case 'RETRY':      base = { icon: 'fa-rotate', text: `Riprovo ad andare a ${s}`, tone: 'wait' }; break;
            // GO_HOME: the tour is ending (low battery, end of the tour) and is about to drive home (2026-12-02)
            case 'GO_HOME':    base = { icon: 'fa-house', text: 'Sto tornando a casa', tone: 'move' }; break;
            case 'HOME':       base = isDocked
                                        ? { icon: 'fa-bed', text: 'Sono a casa', sub: 'Mi sto riposando', tone: 'ok' }
                                        : { icon: 'fa-house', text: 'Sto tornando a casa', tone: 'move' }; break;
            case 'STOPPED':    base = tour.reason === 'tour_complete'
                                        ? { icon: 'fa-flag-checkered', text: 'Ho finito il giro', tone: 'ok' }
                                        : { icon: 'fa-hand', text: 'Mi sono fermato', tone: 'wait' }; break;
            default: base = null;  // IDLE: fall back to the webapp state
        }
    }

    // A nav2points drive that is not the tour's own (Navigazione, Torna in base, the drive after Start) wins over
    // a tour state that is only left over: STOPPED (the "stop" sent before a direct goal), HOME, or no tour at all.
    const drive = a && a.drive;
    const tourIdle = !tour || ['STOPPED', 'IDLE', 'HOME'].indexOf(tour.state) !== -1;
    if (drive && tourIdle && !isDocked && state !== STATE.DOCKED) {
        const home = drive.target === 'DockStation';
        if (drive.active) base = home ? { icon: 'fa-house', text: 'Sto tornando a casa', tone: 'move' }
                                      : { icon: 'fa-person-walking', text: `Sto andando a ${station(drive.target)}`, tone: 'move' };
        else if (drive.ended && home) base = { icon: 'fa-house', text: 'Sono davanti alla base', tone: 'wait' };
    }

    if (!base) {
        // docked only says "a casa" when nothing else is going on: starting up, a start without motion
        // (Settings, the robot works on the dock) or a pause keep their own words (2026-12-02)
        if (state === STATE.DOCKED || (isDocked && (state === STATE.INIT || state === undefined || state === null)))
            base = { icon: 'fa-bed', text: 'Sono a casa', sub: 'Mi sto riposando', tone: 'ok' };
        else switch (state) {
            case STATE.WORK_MODE:               base = { icon: 'fa-face-smile', text: 'Sono pronto', tone: 'ok' }; break;
            case STATE.ACTIVATE_ROBOT:
            case STATE.STAND_UP:                base = { icon: 'fa-power-off', text: 'Mi sto accendendo', tone: 'wait' }; break;
            case STATE.PAUSED:                  base = { icon: 'fa-pause', text: 'Sono in pausa', tone: 'wait' }; break;
            case STATE.RECOVERY_FROM_EMERGENCY: base = { icon: 'fa-triangle-exclamation', text: 'Mi sto riprendendo', tone: 'wait' }; break;
            case STATE.POWER_OFF_NUCS:          base = { icon: 'fa-power-off', text: 'Mi sto spegnendo', tone: 'off' }; break;
            case STATE.RESTART_AUTO:            base = { icon: 'fa-rotate', text: 'Mi sto riavviando', tone: 'wait' }; break;
            default:                            base = { icon: 'fa-moon', text: 'Sono spento', tone: 'off' };
        }
    }

    // talking comes first; what the tour is doing goes underneath
    if (a && a.speaking)  return { icon: 'fa-comment-dots', text: 'Sto parlando', sub: base.text, tone: 'talk', face: 'talk' };
    if (a && a.thinking)  return { icon: 'fa-lightbulb', text: 'Sto pensando…', sub: base.text, tone: 'think', face: 'think' };
    return Object.assign({ face: faceFor(base) }, base);
}

// expression of Adriano's face for a situation without talking/thinking
function faceFor(d) {
    if (d.icon === 'fa-bed') return 'home';
    if (d.icon === 'fa-moon' || d.tone === 'off') return 'sleep';
    if (d.tone === 'move') return 'move';
    if (d.tone === 'talk') return 'talk';
    if (d.tone === 'wait') return 'wait';
    return 'happy';
}

function draw() {
    const d = describe(failed ? null : last, pipelineState, docked, batteryHome);
    document.querySelectorAll('[data-activity]').forEach(box => {
        box.className = box.className.replace(/\btone-\w+/g, '').trim() + ' tone-' + d.tone;
        const icon = box.querySelector('.act-icon');
        const text = box.querySelector('.act-text');
        const sub = box.querySelector('.act-sub');
        if (icon) icon.className = 'act-icon fas ' + d.icon;
        if (text) text.textContent = d.text;
        if (sub) { sub.textContent = d.sub || ''; sub.style.display = d.sub ? '' : 'none'; }
        const f = box.querySelector('.act-face');
        if (f && f.dataset.face !== d.face) { f.innerHTML = face(d.face, f.hasAttribute('data-body')); f.dataset.face = d.face; }
    });
    fitOneLine(document, '[data-activity] .act-text', 16);
    fitOneLine(document, '[data-activity] .act-sub', 12);
}

async function poll() {
    try {
        const res = await fetch('/api/activity', { cache: 'no-store' });
        if (!res.ok) throw new Error(res.status);
        last = await res.json();
        failed = false;
    } catch (e) {
        failed = true;
    }
    draw();
}

export function initActivity() {
    draw();
    window.addEventListener('resize', draw);
    poll();
    setInterval(poll, POLL_MS);
}
