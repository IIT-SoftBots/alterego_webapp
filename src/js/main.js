// Importa le costanti e le funzioni utilities necessarie
import { handleMainButtonClick } from './handlerButtonClick/handleMainButtonClick.js';
import { ClickMonitor, clickMonitorClose, UnlockClickMonitor } from './handlerButtonClick/handleAdminMenuButtonClick.js';
import { handleSecondButtonClick } from './handlerButtonClick/handleSecondButtonClick.js';

// Importa le costanti e le funzioni utilities necessarie
import { updateUI, loadComponent, closeAdminMenu, setVolume, closeVolumeMenu, showMaintenanceMode } from './utils.js';
import { initSettingsPanel, openSettingsPanel, openStatusPanel, openNavPanel } from './settingsPanel.js';
import { getRobotName, isBaseReady, sendCommand, showSyncedPopup, applyPowerStatus, ownPopupAgeMs, liveSocket } from './api.js';
import { batteryMonitor } from './batterymonitor.js';
import { LAUNCH_COMMANDS, ROS_COMMANDS, STATE , initializeConfig } from './constants.js';
import { overrideInitRobotState, restartAuto, ensurePowerMonitor, resumeHomeFailed, isKioskPage, noteEmergencyElsewhere } from './workflow.js';
import { initActivity } from './activity.js';
import { initNavigation } from './navigation.js';
import { initTroubleshoot } from './troubleshoot.js';   // TEST COPY

// Stato globale dell'applicazione
// Mantiene lo stato di accensione, esecuzione e UI
let state = {
    isPowered: false,    // Stato di accensione del sistema
    isRunning: false,    // Stato di esecuzione del sistema
    pipelineState: 0,    // Workflow State
    uiState: {
        activePopup: null,     // Popup attualmente visualizzato
        notifications: []      // Coda delle notifiche (max 10)
    }
};

// Connessione WebSocket globale
let ws;
const liveWs = liveSocket(() => ws);   // review defect 6: what every procedure and monitor gets

// Nome del robot nel file .bashrc
let robotName;
let pageReady = false;   // the load-time resume has run (decision B)

// TEST COPY: resolved when the server sends the saved state (first stateUpdate)
let gotInitialState;
const initialStateReady = new Promise(resolve => { gotInitialState = resolve; });

/**
 * Inizializza la connessione WebSocket
 * Gestisce gli aggiornamenti di stato e la riconnessione automatica
 */
// Resolves on the first server state: initApp reads pipelineState (RESTART_AUTO) only after it.
let resolveFirstState;
const firstState = new Promise(resolve => { resolveFirstState = resolve; });

function initWebSocket() {
    // Kiosk (page on port 80, no port in the URL): ws://localhost:3000 as in f250d9e. Page opened on an explicit
    // port (John's test copy on 3001, or :3000): the same host and port as the page.
    ws = new WebSocket(location.port ? `ws://${location.host}` : 'ws://localhost:3000');
    ws.onopen = () => {
        console.log('WebSocket connected');
        ws.send(JSON.stringify({ type: 'requestInitialState' }));
    };
   
    // Handler per i messaggi in arrivo
    ws.onmessage = (event) => {
        const message = JSON.parse(event.data);
        if (message.type === 'stateUpdate') {
            // Aggiorna lo stato locale con i nuovi dati
            const newState = message.data;
            // Battery / emergency status read by the server every 2 s (power-monitor.js, P0-1/P0-2).
            if ('power' in newState) applyPowerStatus(newState.power, robotName);
            // Server-owned values sent alone (power reading, maintenance mode): no popup handling (it would close a
            // local popup, e.g. the docking spinner).
            if (Object.keys(newState).every(k => k === 'power' || k === 'maintenanceMode')) {
                Object.assign(state, newState);
                if ('maintenanceMode' in newState) showMaintenanceMode(newState.maintenanceMode === true);
                return;
            }
            const wasEmergency = state.pipelineState === STATE.RECOVERY_FROM_EMERGENCY;
            Object.assign(state, newState, {
                uiState: { ...state.uiState, ...(newState.uiState || {}) }
            });
            
            // Review defect 5: only the kiosk acts. It starts its monitor also when another screen started the robot;
            // another screen stops its own running procedure when the kiosk saw the emergency.
            if (pageReady && [STATE.WORK_MODE, STATE.PAUSED, STATE.DOCKED].includes(state.pipelineState)) ensurePowerMonitor(liveWs, state, robotName);
            // Only on the change to RECOVERY_FROM_EMERGENCY: a full-state echo while already there is no new press.
            if (newState.pipelineState === STATE.RECOVERY_FROM_EMERGENCY && !wasEmergency && !isKioskPage()) noteEmergencyElsewhere();
            // Another screen's drive home failed: the kiosk says the procedure (decision B, review defect 5).
            if (newState.homeFailed && pageReady) resumeHomeFailed(liveWs, state, robotName, false);

            // Aggiorna l'interfaccia utente
            updateUI(state);
            gotInitialState();   // John: restoreStateWithoutCleanup waits on it
            resolveFirstState();
            
            // Gestione sincronizzata dei popup
            // ponytail: 1.5 s grace for our own new popup; a real remote close inside that window is missed (rare).
            if (!state.uiState.activePopup && Swal.isVisible() && ownPopupAgeMs() > 1500) {
                Swal.close();  // Chiudi popup se non più attivo
            }
            else if (state.uiState.activePopup) {
                showSyncedPopup(liveWs, state.uiState.activePopup);
            }
        }
    };
    
    // Gestione riconnessione automatica
    ws.onclose = () => {
        setTimeout(initWebSocket, 5000);  // Riprova ogni 5 secondi
    };
}


/**
 * TEST COPY: on page load keep the robot as it is.
 * - waits for the state saved by the server (max 3 s)
 * - if ROS is off but the saved state says the robot is on, the saved state is old: go back to Init
 * No command is sent to the robot.
 */
async function restoreStateWithoutCleanup() {
    await Promise.race([initialStateReady, new Promise(r => setTimeout(r, 3000))]);
    let masterUp = null;
    try {
        const ctrl = new AbortController();
        const t = setTimeout(() => ctrl.abort(), 5000);   // base off or booting: don't keep the page hidden
        const res = await fetch('/api/check', { signal: ctrl.signal });
        clearTimeout(t);
        const data = await res.json();
        if (data.ok) masterUp = data.masterUp;
    } catch (e) { console.warn('Robot check not available', e); }

    if (masterUp === false && (state.pipelineState !== STATE.INIT || state.isPowered)) {
        state.pipelineState = STATE.INIT;
        state.isPowered = false;
        if (ws && ws.readyState === WebSocket.OPEN) {
            ws.send(JSON.stringify({ type: 'stateUpdate', data: { pipelineState: state.pipelineState, isPowered: state.isPowered } }));
        }
    }
    console.log('Page loaded without cleanup. ROS running:', masterUp, 'state:', state.pipelineState);
}

/**
 * Inizializza l'applicazione
 * Carica i componenti e configura gli event listener
 */
async function initApp() {
    // Initialize config first
    await initializeConfig();
    console.log('Config initialized');

    // Carica i componenti UI
    const resLoad = await loadComponent('button-grid', 'components/button-grid.html');
    const resComp = await loadComponent('status-panel', 'components/status-panel.html');
    initTroubleshoot();   // John: "Controlla Adriano" button
    initActivity();       // John: what Adriano is doing: lock screen + status panel
    initNavigation();     // John: Navigazione button, Mostra 1-3 or Casa
    await loadComponent('settings-panel', 'components/settings-panel.html');

    // Connect after the controls exist: the server sends state immediately on connect.
    initWebSocket();

    // Configura i pulsanti
    const mainBtn = document.getElementById('mainBtn');
    const secondBtn = document.getElementById('secondBtn');
    const settingsBtn = document.getElementById('settingsBtn');
    const volumeBtn = document.getElementById('volumeBtn');
    const closeBtn = document.getElementById('closeBtn');
    const logoBtn = document.getElementById('alterEgoLogo');
    const unlockOverlay = document.getElementById('unlockOverlay');
    
    // Configura monitor per clicks e batteria
    const monitor = new ClickMonitor(liveWs, logoBtn);
    const unlockMonitor = new UnlockClickMonitor(liveWs, unlockOverlay);

    // Get Robot Name
    robotName = "robot_adriano"; //await getRobotName();

    // Aggiungi event listener
    mainBtn.addEventListener('click', () => handleMainButtonClick(liveWs, state, robotName));   
    secondBtn.addEventListener('click',  () => handleSecondButtonClick(liveWs, state, robotName));
    settingsBtn.addEventListener('click',  () => openSettingsPanel());
    document.getElementById('statusBtn').addEventListener('click', () => openStatusPanel());
    document.getElementById('navBtn').addEventListener('click', () => openNavPanel());
    initSettingsPanel({ getWs: () => liveWs, state, robotName });
    volumeBtn.addEventListener('click',  () => setVolume());
    closeBtn.addEventListener('click',  () => clickMonitorClose(monitor, unlockMonitor));

    // TEST COPY: maintenance mode. Only changes the shared page state; no command goes to the robot.
    new ClickMonitor(liveWs, document.getElementById('maintenanceOverlay'));   // 3 quick taps on the sign open the technical menu
    document.getElementById('maintenanceBtn').addEventListener('click', () => {
        const maintenance = !(state.uiState && state.uiState.maintenance);
        ws.send(JSON.stringify({ type: 'stateUpdate', data: { uiState: { maintenance } } }));
        closeAdminMenu();
    });

    // Gestione del click fuori dal popup per chiuderlo
    document.getElementById('popupOverlay').addEventListener('click', function(e) {
        if (e.target === this) {
            closeAdminMenu();
            closeVolumeMenu();
        }
    });

    // Rimuovi classe loading
    document.querySelectorAll('.loading').forEach(el => {
        el.classList.add('loaded');
    });
    
    // Wait for the server state (max 5 s), or a reload after charging never sees RESTART_AUTO.
    await Promise.race([firstState, new Promise(r => setTimeout(r, 5000))]);

    if (state.pipelineState == STATE.RESTART_AUTO){
        restartAuto(liveWs, state, robotName);

        state.pipelineState = STATE.INIT;
            
        ws.send(JSON.stringify({
            type: 'stateUpdate',
            data: { pipelineState: state.pipelineState }
        }));    
    }
    else {
        // TEST COPY: the original called overrideInitRobotState(), which sends
        // "rosnode kill -a && killall -9 rosmaster" on EVERY page load (it switched the robot off).
        // Here the page only reads the saved state and does not send any command.
        await restoreStateWithoutCleanup();
    }

    // Aggiorna l'interfaccia utente 
    updateUI(state);

    // P0-1: after a reload nothing watched the emergency button, low battery or the tour return (the monitor
    // started only in Avvia). One monitor; it acts on the server's battery status (levels, not only changes).
    if ([STATE.WORK_MODE, STATE.PAUSED, STATE.DOCKED].includes(state.pipelineState)) ensurePowerMonitor(liveWs, state, robotName);
    // Decision B: a failed drive home is resumed after a reload only while it is still the state (kiosk only).
    resumeHomeFailed(liveWs, state, robotName, true);
    pageReady = true;

    // Probe the base over SSH every 2 s while in INIT; updateUI keeps Start disabled until it answers.
    let batteryStarted = false;
    for (;;) {
        if (state.pipelineState == STATE.INIT || !state.baseReady) {
            const ready = await isBaseReady();
            if (ready !== state.baseReady) {
                state.baseReady = ready;
                updateUI(state);
            }
        }
        if (state.baseReady && !batteryStarted) {
            batteryStarted = true;
            // Start battery monitor script
            sendCommand(`${ROS_COMMANDS.SETUP} && export ROBOT_NAME=${robotName} && ${LAUNCH_COMMANDS.BATTERY_MONITOR.START}`);
            await new Promise(r => setTimeout(r, 1000));
            console.log("Start Battery Monitoring");
            batteryMonitor.start(liveWs, state.pipelineState);
            // The readings come from the server (stateUpdate power), not from this page's own read.
        }
        await new Promise(r => setTimeout(r, 2000));
    }
}

// Avvia l'applicazione quando il DOM è pronto
document.addEventListener('DOMContentLoaded', initApp);
