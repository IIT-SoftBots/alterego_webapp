// "Navigazione" button: pick where Adriano goes - Mostra 1, 2, 3 or Casa (John, 2026-12-01).
// Mostra*: stop the tour, cancel the current move_base goal, then target_location (nav2points).
//   nav2points knows Mostra2/3 only with alterego_navigation >= 2026-12-01 (points.yaml).
// Casa: the normal "Torna in base" procedure (same as the big blue button), with its docking.
import { sendCommand } from './api.js';
import { ROS_COMMANDS, STATE } from './constants.js';
import { getRobotState } from './activity.js';
import { fitOneLine } from './fitText.js';

const ROBOT = 'robot_adriano';
const PLACES = [
    { id: 'Mostra1', label: 'Mostra 1', icon: 'fa-location-dot' },
    { id: 'Mostra2', label: 'Mostra 2', icon: 'fa-location-dot' },
    { id: 'Mostra3', label: 'Mostra 3', icon: 'fa-location-dot' },
    { id: 'DockStation', label: 'Casa', icon: 'fa-house', home: true }
];

function goTo(place) {
    // no single quote may be added here: the YAML string below is the only quoted part
    const cmd = `${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${ROBOT} && ` +
        `(timeout 5 rostopic pub -1 /${ROBOT}/tour/command std_msgs/String "data: 'stop'" ; ` +
        `timeout 5 rostopic pub -1 /${ROBOT}/move_base/cancel actionlib_msgs/GoalID "{}" ; sleep 2 ; ` +
        `rostopic pub -1 /${ROBOT}/target_location std_msgs/String "data: '${place.id}'")`;
    sendCommand(cmd);
}

async function choose() {
    const st = getRobotState();
    if (st.pipelineState !== STATE.WORK_MODE) {
        return Swal.fire({ title: 'Navigazione', icon: 'info', confirmButtonText: 'Ok', confirmButtonColor: '#4f6e90',
            text: st.docked || st.pipelineState === STATE.DOCKED
                ? 'Adriano è a casa. Accendilo con "Riprendi" e poi scegli dove andare.'
                : 'Adriano deve essere acceso e in piedi per spostarsi.' });
    }
    let picked = null;
    await Swal.fire({
        title: 'Dove vado?',
        html: '<div class="nav-grid">' + PLACES.map((p, i) =>
            `<button type="button" class="nav-place${p.home ? ' home' : ''}" data-i="${i}"><i class="fas ${p.icon}"></i><span>${p.label}</span></button>`).join('') + '</div>',
        showConfirmButton: false, showCancelButton: true, cancelButtonText: 'Chiudi',
        customClass: { popup: 'nav-popup' },
        didOpen: el => el.querySelectorAll('.nav-place').forEach(b => b.onclick = () => { picked = PLACES[+b.dataset.i]; Swal.close(); })
    });
    if (!picked) return;

    if (picked.home) {   // the normal go-home procedure asks its own confirmation
        const home = document.getElementById('secondBtn');
        if (home && !home.disabled) home.click();
        return;
    }
    const ok = await Swal.fire({
        title: `Vado a ${picked.label}?`, icon: 'question',
        text: 'Se Adriano sta facendo il giro, il giro si ferma.',
        showCancelButton: true, confirmButtonText: 'Sì, vai', cancelButtonText: 'Annulla',
        confirmButtonColor: '#1484b8', reverseButtons: true
    });
    if (!ok.isConfirmed) return;
    goTo(picked);
    Swal.fire({ title: `Sto andando a ${picked.label}`, icon: 'success', timer: 3000, showConfirmButton: false });
}

export function initNavigation() {
    const btn = document.getElementById('navQuickBtn');   // navBtn is the Menu tecnico button (full Navigazione panel)
    if (btn) btn.addEventListener('click', choose);
    // "Controlla" and "Navigazione" on one line, shrinking if the screen is narrow
    const fit = () => fitOneLine(document, '.panel-actions .debug-button span', 13);
    fit();
    window.addEventListener('resize', fit);
}
