import { showSyncedPopup } from '../api.js';
import { batteryMonitor } from '../batterymonitor.js';
import { STATE } from '../constants.js';
import { updateUI } from '../utils.js';
import { robotHomeClick, robotPowerOffClick } from '../workflow.js';
import { logStartupEvent, newStartupAttemptId } from '../startupLog.js';
import { getRobotState } from '../activity.js';
/**
 * Gestisce il click sul pulsante Home
 * Avvia il movimento verso la posizione home
 */
export async function handleSecondButtonClick(ws, state, robotName) {

    const secondBtn = document.getElementById('secondBtn');
    secondBtn.disabled = true;

    try {
     
        if (state.pipelineState == STATE.INIT ||
            state.pipelineState == STATE.DOCKED ||
            state.pipelineState == STATE.RECOVERY_FROM_EMERGENCY ||
            state.startFailed ||
            // No navigation in these modes, so Home cannot drive to the dock: offer Power Off.
            state.startMode === 'static' || state.startMode === 'balance'){

            // First popup - Global warning
            const warnAnsw = await showSyncedPopup(ws, {
                title: 'Spegni Adriano',
                text: "Adriano verrà disattivato e i computer si spegneranno. Vuoi continuare?",
                icon: 'warning',
                showCancelButton: true, cancelButtonText: 'Annulla',
                allowOutsideClick: false,
                allowEscapeKey: false,
                confirmButtonText: 'Sì, spegni'
            });
            
            const shutdownId = newStartupAttemptId();
            logStartupEvent(shutdownId, 'shutdown.confirm', { outcome: warnAnsw ? 'accepted' : 'cancelled', pipelineState: state.pipelineState });
            if (!warnAnsw) return;

            // Switch Everything Off
            robotPowerOffClick(ws, state, true, shutdownId);
            state.isPowered = false;
            
            ws.send(JSON.stringify({
                type: 'stateUpdate',
                data: { isPowered: false }
            }));
        }
        else if (getRobotState().batteryHome) {
            // K17 (owner 2026-12-10): during the low-battery return a second Torna in base is ignored; it used to switch
            // the quiet battery return to the manual Home path (lines to the visitors, wrong battery flag).
            logStartupEvent(newStartupAttemptId(), 'home.ignored_battery', { pipelineState: state.pipelineState });
            showSyncedPopup(ws, { title: 'Torna in base', text: 'Adriano sta già tornando alla base (batteria scarica).', icon: 'info' });
        }
        else {
            // Clicked to Go Home
            const warnAnsw = await showSyncedPopup(ws, {
                title: 'Torna in base',
                text: "Adriano andrà da solo verso la base. Vuoi continuare?",
                icon: 'warning',
                showCancelButton: true, cancelButtonText: 'Annulla',
                allowOutsideClick: false,
                allowEscapeKey: false,
                confirmButtonText: 'Sì, torna in base'
            });
            
            if (!warnAnsw) return;

            // Homing
            batteryMonitor.setShouldAutoRestart(false);
            robotHomeClick(ws, state, robotName);
            state.isRunning = false;

            ws.send(JSON.stringify({
                type: 'stateUpdate',
                data: { isRunning: false }
            }));
        }

    } catch (error) {
        console.error('Second button error:', error);
        // No need to restore state, since change happens after procedures
        Swal.fire('Error', error.message, 'error');
    }  
    finally {

        updateUI(state);

        secondBtn.disabled = false;
    }    
}