// Robot settings from the touch-screen Settings page, stored by the server (/api/settings).
// The workflow reloads them at each start, resume and docking, so every screen acts on the latest values.
let current = { autoShutdownOnDock: false, headMotion: true, headIdle: true, gestures: true, tourAutostart: true, vadBeep: true, wakeBeep: true, statusSounds: true, maintenanceMode: false };

// Special settings that apply only in maintenance mode (owner 2026-12-03): key -> value while maintenanceMode is on.
// A second one is one more line here.
export const MAINTENANCE_OVERRIDES = {
    autoShutdownOnDock: false,   // no automatic power-off at the dock during maintenance
};

export async function loadSettings() {
    try {
        const response = await fetch('/api/settings');
        if (response.ok) current = await response.json();
    } catch (error) {
        // Keep the last known values; the defaults are the behaviour before settings existed.
    }
    return current;
}

export function getSetting(key) {
    if (current.maintenanceMode === true && key in MAINTENANCE_OVERRIDES) return MAINTENANCE_OVERRIDES[key];
    return current[key];
}

export async function saveSetting(key, value) {
    const response = await fetch('/api/settings', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ [key]: value })
    });
    if (!response.ok) throw new Error(`Settings not saved (${response.status})`);
    current = await response.json();
    return current;
}
