// Keeps the saved robot state true to the real robot (2026-12-02 incident: after a power cut the screen showed
// "Sono in pausa / Riprendi" while nothing ran, and Riprendi spun for 2 minutes without a ROS master).
//
//  1. Reboot: the Linux boot_id of the vision and of the base is kept in state.json. When one changes, every ROS
//     process of the old boot is gone: the saved state goes back to INIT (Avvia), whatever it was.
//  2. Master gone: the master on the base refuses connections (ECONNREFUSED, with the base reachable over SSH)
//     for about 50 s (5 checks in a row) while the state says WORK_MODE or PAUSED: back to INIT too. 50 s, not less:
//     Spegni and the end of charging kill the master first and keep WORK_MODE/PAUSED during their 18 s popup. A timeout or an unreachable base
//     proves nothing (Wi-Fi blip, base booting): then nothing changes, so a running robot is never reset by mistake.
//  GET /api/ros-master: { up: true | false | null } for the buttons' preflight (false only on ECONNREFUSED).
//
// Node 10 on the vision PC: no ?. or ??.
const fs = require('fs');
const http = require('http');

const CHECK_MS = 10000;
const MASTER_DOWN_CHECKS = 5;
const MASTER_PORT = 11311;
const STATE = { INIT: 0, WORK_MODE: 3, PAUSED: 4 };
// Only states in which the master must run (start-up stages, docking and recovery may run without it for a while).
const NEED_MASTER = [STATE.WORK_MODE, STATE.PAUSED];

function readLocalBootId() {
    try { return fs.readFileSync('/proc/sys/kernel/random/boot_id', 'utf8').trim(); } catch (e) { return null; }
}

// true: the master answered; false: connection refused (host up, nothing on 11311); null: unknown (timeout, no route).
function probeMaster(host, timeoutMs) {
    return new Promise(function (resolve) {
        const body = '<?xml version="1.0"?><methodCall><methodName>getPid</methodName><params>' +
            '<param><value><string>/webapp_health</string></value></param></params></methodCall>';
        let settled = false;
        const done = function (v) { if (!settled) { settled = true; resolve(v); } };
        const req = http.request({ host: host, port: MASTER_PORT, path: '/', method: 'POST', timeout: timeoutMs,
            headers: { 'Content-Type': 'text/xml', 'Content-Length': Buffer.byteLength(body) } }, function (res) {
            res.resume();
            done(res.statusCode === 200);
        });
        req.on('timeout', function () { req.destroy(); done(null); });
        req.on('error', function (err) { done(err && err.code === 'ECONNREFUSED' ? false : null); });
        req.end(body);
    });
}

// deps: { app, getBaseIp(), runOnBase(cmd, ms), getState(), resetToInit(reason, popup), setBootIds(ids), log(entry) }
function setupRobotHealth(deps) {
    const health = { master: null, baseBootId: null, visionBootId: readLocalBootId(), checkedAt: null };
    let masterMisses = 0;
    let running = false;

    async function masterState() {
        const up = await probeMaster(deps.getBaseIp(), 1500);
        if (up !== false) return up;
        // Refused: trust it only when the base itself answers (otherwise the refusal may come from elsewhere).
        try { await deps.runOnBase('true', 3000); return false; } catch (e) { return null; }
    }

    function resetFor(reason, popup) {
        deps.log({ serverTime: new Date().toISOString(), attemptId: 'health', event: 'state.reset', detail: reason });
        deps.resetToInit(reason, popup);
    }

    async function check() {
        if (running) return;
        running = true;
        try {
            const state = deps.getState();
            const saved = state.bootIds || {};
            let baseBootId = null;
            try { baseBootId = (await deps.runOnBase('cat /proc/sys/kernel/random/boot_id', 3000)).trim() || null; } catch (e) { baseBootId = null; }
            health.baseBootId = baseBootId;

            const visionRebooted = !!(saved.vision && health.visionBootId && saved.vision !== health.visionBootId);
            const baseRebooted = !!(saved.base && baseBootId && saved.base !== baseBootId);
            const notInit = state.pipelineState !== STATE.INIT || state.isPowered;
            if ((visionRebooted || baseRebooted) && notInit) {
                resetFor(visionRebooted ? 'reboot_vision' : 'reboot_base', {
                    title: 'Adriano è stato riacceso',
                    text: 'I computer di Adriano si sono riavviati. Premi "Avvia" per farlo ripartire.',
                    icon: 'info'
                });
            }
            // Store the ids we know (a base still booting keeps its previous id until it answers).
            const ids = { vision: health.visionBootId || saved.vision || null, base: baseBootId || saved.base || null };
            if (ids.vision !== saved.vision || ids.base !== saved.base) deps.setBootIds(ids);

            health.master = await masterState();
            masterMisses = health.master === false ? masterMisses + 1 : 0;
            const now = deps.getState();
            if (masterMisses >= MASTER_DOWN_CHECKS && NEED_MASTER.indexOf(now.pipelineState) !== -1) {
                masterMisses = 0;
                resetFor('master_down', {
                    title: 'Adriano non è attivo',
                    text: 'Il sistema di Adriano si è fermato. Premi "Avvia" per farlo ripartire.',
                    icon: 'warning'
                });
            }
            health.checkedAt = new Date().toISOString();
        } catch (e) {
            console.error('robot health check failed:', e && e.message);
        } finally {
            running = false;
        }
    }

    deps.app.get('/api/ros-master', async function (_req, res) {
        const up = await masterState();
        health.master = up;
        res.json({ up: up });
    });
    deps.app.get('/api/health', function (_req, res) { res.json(health); });

    const ready = check();
    const timer = setInterval(check, CHECK_MS);
    if (timer.unref) timer.unref();   // the HTTP server keeps the process alive, not this check
    return { check: check, health: health, ready: ready };
}

module.exports = { setupRobotHealth, probeMaster };
