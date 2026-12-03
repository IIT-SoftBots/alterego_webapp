// Battery and emergency status read by the server (P0-1 / P0-2, owner 2026-12-03: "server reads, page acts").
// Every 2 s the server reads BatteryStatus.txt on the base (the file battery_monitor.sh / battery_status.py writes;
// the page used to read it itself, once per tab, and nothing read it between a reload and the next Avvia).
// The status is kept as `power` in the page state and sent to every page; the pages act on it (workflow.js).
// This module only READS: it never sends a command to the robot.
//
// power = { ok, level, needForCharge, powerAlert, isCharging, isDocked, fileAgeS, stale, readAt, error }
//   ok false: the read or the parse failed (the other fields are absent).
//   fileAgeS: age of the file by the BASE clock (no clock skew). battery_status.py rewrites the file even when no
//   reading succeeded, so a young file does not prove a fresh reading; stale (> 30 s) is shown only, never acted on.
// GET /api/power returns it.
//
// Node 10 on the vision PC: no ?. or ??.
const POLL_MS = 2000;
const STALE_S = 30;
const FILE = '$HOME/catkin_ws/src/AlterEGO_Adriano/utils/alterego_battery_status/BatteryStatus.txt';   // as src/js/api.js
const READ = 'f=' + FILE + '; echo "file_age_s=$(( $(date +%s) - $(stat -c %Y "$f") ))"; cat "$f"';

// Same fields and patterns as the page's old reader (src/js/api.js startBatteryCheck). null: not parsable.
function parsePower(text) {
    const flag = function (name) {
        const m = String(text).match(new RegExp(name + ':\\s*(True|False)', 'i'));
        return m ? m[1].toLowerCase() === 'true' : null;
    };
    const level = String(text).match(/battery_level:\s*([-]?\d*\.?\d*)/);
    const age = String(text).match(/file_age_s=(-?\d+)/);
    const p = { powerAlert: flag('power_alert'), isCharging: flag('is_charging'), isDocked: flag('is_docked'),
        needForCharge: flag('need_for_charge'), level: level ? parseFloat(level[1]) : NaN };
    if (p.powerAlert === null || p.isCharging === null || p.isDocked === null || p.needForCharge === null || isNaN(p.level)) return null;
    p.fileAgeS = age ? Number(age[1]) : null;
    p.stale = p.fileAgeS === null || p.fileAgeS > STALE_S;
    return p;
}

// deps: { app, runOnBase(cmd, ms), getState(), setPower(power), log(entry) }
function setupPowerMonitor(deps) {
    let power = null;
    let running = false;

    function logChange(prev, next) {
        // The journal keeps every emergency / need_for_charge change, also when no page is open.
        ['powerAlert', 'needForCharge'].forEach(function (k) {
            if (prev && prev.ok && next.ok && prev[k] !== next[k]) {
                deps.log({ serverTime: new Date().toISOString(), attemptId: 'power', event: 'power.' + (k === 'powerAlert' ? 'power_alert' : 'need_for_charge'),
                    detail: next[k] + ' level=' + next.level + ' state=' + deps.getState().pipelineState });
            }
        });
    }

    async function read() {
        if (running) return;
        running = true;
        let next;
        try {
            const p = parsePower(await deps.runOnBase(READ, 3000));
            next = p ? Object.assign({ ok: true }, p) : { ok: false, error: 'parse' };
        } catch (e) {
            next = { ok: false, error: (e && (e.code || e.message)) || 'read' };
        } finally {
            running = false;
        }
        next.readAt = new Date().toISOString();
        logChange(power, next);
        power = next;
        deps.setPower(power);
    }

    deps.app.get('/api/power', function (_req, res) { res.json(power); });
    const ready = read();
    const timer = setInterval(read, POLL_MS);
    if (timer.unref) timer.unref();
    return { read: read, get: function () { return power; }, ready: ready };
}

module.exports = { setupPowerMonitor, parsePower, READ };
