// Robot settings shown on the touch screen, stored in settings.json next to state.json (moved here from webapp.js
// so it can be tested). Only these keys, only booleans; anything else is refused (400) as before.
// maintenanceMode (owner 2026-12-03): switched on by an operator in Settings; it switches itself off at the end of
// the server's local day. The server is the authority: settings.json keeps the local date it was switched on
// (maintenanceSince), and every read, the timer in webapp.js and the first read after a restart switch it off when
// the date differs. Node 10 compatible.
const fs = require('fs');

const SETTINGS_DEFAULTS = { autoShutdownOnDock: false, headMotion: true, headIdle: true, gestures: true, tourAutostart: true,
    vadBeep: true, wakeBeep: true, statusSounds: true, maintenanceMode: false };

const pad = n => (n < 10 ? '0' : '') + n;
const localDate = d => `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}`;

function createSettingsStore({ file, now = () => new Date(), log = () => {}, onMaintenance = () => {} }) {
    const entry = (event, detail) => log({ serverTime: new Date().toISOString(), attemptId: 'settings', event, detail });

    function load() {
        try { return JSON.parse(fs.readFileSync(file, 'utf8')); } catch (error) { return {}; }
    }
    function save(obj) {
        fs.writeFileSync(file + '.tmp', JSON.stringify(obj, null, 2));
        fs.renameSync(file + '.tmp', file);
    }

    function read() {
        const saved = load();
        const out = Object.assign({}, SETTINGS_DEFAULTS);
        Object.keys(SETTINGS_DEFAULTS).forEach(k => { if (typeof saved[k] === 'boolean') out[k] = saved[k]; });
        if (out.maintenanceMode) out.maintenanceSince = typeof saved.maintenanceSince === 'string' ? saved.maintenanceSince : '';
        if (out.maintenanceMode && out.maintenanceSince !== localDate(now())) {
            const since = out.maintenanceSince;
            out.maintenanceMode = false;
            delete out.maintenanceSince;
            save(out);
            entry('maintenance.off', `reason=end_of_day since=${since || 'unknown'}`);
            onMaintenance(false);
        }
        return out;
    }

    // null: refused (unknown key or not a boolean).
    function write(body) {
        body = body || {};
        const keys = Object.keys(body);
        if (!keys.length || keys.some(k => !(k in SETTINGS_DEFAULTS) || typeof body[k] !== 'boolean')) return null;
        const prev = read();
        const next = Object.assign({}, prev, body);
        if (next.maintenanceMode && !prev.maintenanceMode) next.maintenanceSince = localDate(now());
        if (!next.maintenanceMode) delete next.maintenanceSince;
        save(next);
        entry('settings.changed', keys.map(k => `${k}=${body[k]}`).join(' '));
        if (next.maintenanceMode !== prev.maintenanceMode) {
            entry(next.maintenanceMode ? 'maintenance.on' : 'maintenance.off', 'reason=operator');
            onMaintenance(next.maintenanceMode);
        }
        return next;
    }

    return { read, write };
}

module.exports = { createSettingsStore, SETTINGS_DEFAULTS, localDate };
