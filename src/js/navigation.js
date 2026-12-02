// "Navigazione" button under "Stato di Adriano": pick where Adriano goes (John, 2026-12-01).
// The places and the goal go through the same code as the Menu tecnico > Navigazione panel (Emanuele):
// onNavTarget() checks the state and the start mode, asks to free the space, then navigateTo() stops a waiting
// tour start, records the target (Riprova, Sblocca e riprova, live status) and logs it (2026-12-02).
// Places = NAVIGATION_TARGETS (constants.js): only names nav2points knows in points.yaml on the base.
//   Mostra2 / Mostra3 appear here by themselves once they are added there (and in NAVIGATION_POSES).
// Casa: the normal "Torna in base" procedure (same as the big blue button), with its docking.
import { NAVIGATION_TARGETS, STATE } from './constants.js';
import { getRobotState } from './activity.js';
import { fitOneLine } from './fitText.js';
import { onNavTarget } from './settingsPanel.js';

const HOME = 'DockStation';
const label = id => String(id).replace(/^([A-Za-z]+)(\d+)$/, '$1 $2');   // "Mostra1" -> "Mostra 1"
const places = () => [
    ...NAVIGATION_TARGETS.filter(t => t !== HOME).map(id => ({ id, label: label(id), icon: 'fa-location-dot' })),
    { id: HOME, label: 'Casa', icon: 'fa-house', home: true }
];

async function choose() {
    const st = getRobotState();
    if (st.pipelineState !== STATE.WORK_MODE) {
        return Swal.fire({ title: 'Navigazione', icon: 'info', confirmButtonText: 'Ok', confirmButtonColor: '#4f6e90',
            text: st.docked || st.pipelineState === STATE.DOCKED
                ? 'Adriano è a casa. Premi "Accendi Adriano" e poi scegli dove andare.'
                : 'Adriano deve essere acceso e in piedi per spostarsi.' });
    }
    const list = places();
    let picked = null;
    await Swal.fire({
        title: 'Dove vado?',
        html: '<div class="nav-grid">' + list.map((p, i) =>
            `<button type="button" class="nav-place${p.home ? ' home' : ''}" data-i="${i}"><i class="fas ${p.icon}"></i><span>${p.label}</span></button>`).join('') + '</div>',
        showConfirmButton: false, showCancelButton: true, cancelButtonText: 'Chiudi',
        customClass: { popup: 'nav-popup' },
        didOpen: el => el.querySelectorAll('.nav-place').forEach(b => b.onclick = () => { picked = list[+b.dataset.i]; Swal.close(); })
    });
    if (!picked) return;
    // The next popups (Torna in base, the goal confirmation) go through showSyncedPopup, which does nothing while
    // another popup is visible, and "Dove vado?" is still fading out here: wait for it, or the choice would be lost.
    for (let i = 0; i < 40 && Swal.isVisible(); i++) await new Promise(r => setTimeout(r, 50));

    if (picked.home) {   // the normal go-home procedure asks its own confirmation
        // Only when the second button really is "Torna in base": after a start without motion or balance only
        // it is "Spegni" (utils.js updateSecondBtn), and Casa must never open the power-off dialog (2026-12-02).
        const home = document.getElementById('secondBtn');
        if (home && !home.disabled && home.classList.contains('home')) return home.click();
        return Swal.fire({ title: 'Casa', icon: 'info', confirmButtonText: 'Ok', confirmButtonColor: '#4f6e90',
            text: 'Adriano non si sta muovendo da solo (avvio senza movimento): non può tornare a casa da qui.' });
    }
    await onNavTarget(picked.id);   // same checks, confirmation and command as the Navigazione panel
}

export function initNavigation() {
    // navBtn is the Menu tecnico button (full Navigazione panel); this one is the quick chooser
    const btn = document.getElementById('navQuickBtn');
    if (btn) btn.addEventListener('click', choose);
    // "Controlla" and "Navigazione" on one line, shrinking if the screen is narrow
    const fit = () => fitOneLine(document, '.panel-actions .debug-button span', 13);
    fit();
    window.addEventListener('resize', fit);
}
