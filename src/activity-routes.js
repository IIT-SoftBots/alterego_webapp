// What the robot is doing right now, for the lock screen and the "Stato del robot" panel (John, 2026-12-01).
//  - GET /api/activity : read-only, { rosUp, tour, speaking, thinking, time }
// One "rostopic echo -p" per topic runs on this computer (vision), with the same ROS environment as
// troubleshoot-routes.js. A watcher that stops (ROS not started yet, robot switched off) is started again
// every RESTART_MS. Nothing is ever published: the webapp only listens.
// Node 10 compatible.

'use strict';
const childProcess = require('child_process');
const troubleshoot = require('./troubleshoot-routes');

const ROBOT_NAME = 'robot_adriano';
const RESTART_MS = 5000;
const SPEAKING_FRESH_MS = 2000;     // is_speaking is published at 20 Hz: older than this = the voice node is gone
const THINKING_MAX_MS = 30000;      // no answer after this long: stop showing "Sto pensando"
const ANSWER_MAX_MS = 60000;        // an answer without finished_speaking: stop showing "Sto parlando" after this
const TOUR_FRESH_MS = 10000;        // tour/status is latched and re-published at every tick of the tour node
const DRIVE_MAX_MS = 360000;        // a drive with no move_base result after this long: stop showing it
const ARRIVED_SHOW_MS = 600000;     // "Sono davanti alla base" after a DockStation drive, for this long

const activity = {
    tour: null, tourAt: 0,                 // last tour/status (JSON from the tour node)
    speaking: false, speakingAt: 0,        // last is_speaking
    heardAt: 0,                            // last sentence understood from a visitor (speech2text)
    answeredAt: 0,                         // last answer sent to the voice (ego_speech)
    finishedAt: 0,                         // last finished_speaking (the voice installed on the robot publishes this, not is_speaking)
    target: null, targetAt: 0,             // last goal name sent to nav2points (target_location): Navigazione, Torna in base, start
    resultAt: 0,                           // last move_base result (goal reached, cancelled or failed)
    rosAt: 0                               // last line received from any topic
};

const WATCH = [
    { topic: 'tour/status', onValue: function (v, now) {
        try { activity.tour = JSON.parse(v); activity.tourAt = now; } catch (e) {}
    } },
    { topic: 'is_speaking', onValue: function (v, now) {
        activity.speaking = /^true$/i.test(v.trim()); activity.speakingAt = now;
    } },
    { topic: 'speech2text', onValue: function (v, now) {
        if (v.trim()) activity.heardAt = now;
    } },
    { topic: 'ego_speech', onValue: function (v, now) {
        activity.answeredAt = now;
    } },
    { topic: 'finished_speaking', onValue: function (v, now) {
        if (/^true$/i.test(v.trim())) activity.finishedAt = now;
    } },
    // 2026-12-02: drives that are not the tour (Menu tecnico > Navigazione, the quick Navigazione button, Torna in base,
    // the drive to Mostra1 after Start) showed "Sono pronto" or a stale tour state ("Mi sono fermato") while moving.
    { topic: 'target_location', onValue: function (v, now) {
        const name = v.trim().replace(/^['"]|['"]$/g, '');
        if (name) { activity.target = name; activity.targetAt = now; }
    } },
    { topic: 'move_base/result', onValue: function (v, now) {
        activity.resultAt = now;
    } }
];

// "rostopic echo -p" prints a header line, then "<time>,<value>" per message
function startWatcher(w) {
    const env = troubleshoot.rosEnvVision();
    const cmd = env + '; exec rostopic echo -p /' + ROBOT_NAME + '/' + w.topic;
    let child;
    try {
        child = childProcess.spawn('/bin/bash', ['-c', cmd], { stdio: ['ignore', 'pipe', 'ignore'] });
    } catch (e) {
        return setTimeout(function () { startWatcher(w); }, RESTART_MS);
    }
    let rest = '';
    child.stdout.on('data', function (chunk) {
        const lines = (rest + chunk.toString()).split('\n');
        rest = lines.pop();
        const now = Date.now();
        lines.forEach(function (line) {
            if (!line || line.charAt(0) === '%') return;        // header
            const comma = line.indexOf(',');
            if (comma < 0) return;
            activity.rosAt = now;
            w.onValue(line.slice(comma + 1), now);
        });
    });
    child.on('error', function () {});
    child.on('exit', function () { setTimeout(function () { startWatcher(w); }, RESTART_MS); });
}

function snapshot() {
    const now = Date.now();
    // speaking: is_speaking when a voice node publishes it, otherwise from the answer (ego_speech) until finished_speaking
    const speaking = (activity.speaking && now - activity.speakingAt < SPEAKING_FRESH_MS) ||
                     (activity.answeredAt > activity.finishedAt && now - activity.answeredAt < ANSWER_MAX_MS);
    // thinking: a visitor said something and no answer has started yet
    const thinking = !speaking && activity.heardAt > activity.answeredAt && now - activity.heardAt < THINKING_MAX_MS;
    return {
        rosUp: now - activity.rosAt < 15000,
        tour: (activity.tour && now - activity.tourAt < TOUR_FRESH_MS) ? activity.tour : null,
        speaking: speaking,
        thinking: thinking,
        // drive: the last nav2points goal; active while no move_base result came after it
        drive: activity.target && now - activity.targetAt < Math.max(DRIVE_MAX_MS, ARRIVED_SHOW_MS) ? {
            target: activity.target,
            active: activity.resultAt < activity.targetAt && now - activity.targetAt < DRIVE_MAX_MS,
            ended: activity.resultAt >= activity.targetAt
        } : null,
        time: new Date(now).toISOString()
    };
}

module.exports = function mountActivity(app) {
    // start after the webapp listens, so the robot addresses can be read from /api/config
    setTimeout(function () {
        troubleshoot.ensureConfig();
        setTimeout(function () { WATCH.forEach(startWatcher); }, 1000);
    }, 3000);

    app.get('/api/activity', function (req, res) {
        res.json(snapshot());
    });
};
