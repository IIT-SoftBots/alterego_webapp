import { sendLocalCommand } from './api.js';
import { batteryMonitor } from './batterymonitor.js';
import { STATE, UI_STATES } from './constants.js';
import { setRobotState, getRobotState } from './activity.js';
import { getSetting } from './settings.js';

// Salva lo stato dei pulsanti nel localStorage
export function saveButtonState(buttonId, state) {
    localStorage.setItem(buttonId, state);
}

// Carica lo stato dei pulsanti dal localStorage
export function loadButtonState(buttonId) {
    return localStorage.getItem(buttonId) === 'true';
}

// Aggiorna l'interfaccia utente in base allo stato
export function updateUI(state) {    

    const mainBtn = document.getElementById('mainBtn');
    const secondBtn = document.getElementById('secondBtn');
    const powerStatus = document.getElementById('powerStatus');
    const systemStatus = document.getElementById('systemStatus');

    // TEST COPY: maintenance mode (shared server state, visual only)
    const maintenance = !!(state.uiState && state.uiState.maintenance);
    const maintenanceOverlay = document.getElementById('maintenanceOverlay');
    const maintenanceBtn = document.getElementById('maintenanceBtn');
    if (maintenanceOverlay) maintenanceOverlay.style.display = maintenance ? 'flex' : 'none';
    if (maintenanceBtn) {
        maintenanceBtn.classList.toggle('on', maintenance);
        maintenanceBtn.querySelector('span').textContent = maintenance ? 'Fine manutenzione' : 'Manutenzione';
    }

    // what the robot is doing (lock screen + status panel)
    setRobotState(state.pipelineState);

    // Aggiorna stato power
    if (state.isPowered && !batteryMonitor.getPowerAlert()) {
        powerStatus.style.backgroundColor = UI_STATES.POWER_ON.color;
        document.querySelector('#powerStatus + span').textContent = UI_STATES.POWER_ON.text;
    } else {
        powerStatus.style.backgroundColor = UI_STATES.POWER_OFF.color;
        document.querySelector('#powerStatus + span').textContent = UI_STATES.POWER_OFF.text;
    }

    // Aggiorna stato sistema
    if (state.isRunning) {
        systemStatus.style.backgroundColor = UI_STATES.SYSTEM_RUNNING.color;
        document.querySelector('#systemStatus + span').textContent = UI_STATES.SYSTEM_RUNNING.text;
    } else {
        systemStatus.style.backgroundColor = UI_STATES.SYSTEM_READY.color;
        document.querySelector('#systemStatus + span').textContent = UI_STATES.SYSTEM_READY.text;
    }
    
    // Aggiorna stato dei pulsanti
    switch(state.pipelineState){
        case STATE.INIT:
            mainBtn.disabled = !state.baseReady;
            if (!state.baseReady) document.querySelector('#systemStatus + span').textContent = 'In attesa del computer base';
            secondBtn.disabled = false;        
            updateMainBtn('start_robot');
            updateSecondBtn('power_off');
            break;
        case STATE.ACTIVATE_ROBOT:
        case STATE.STAND_UP:
            // Disabled while starting; Retry and Power Off after a failed start.
            mainBtn.disabled = !state.startFailed;
            secondBtn.disabled = !state.startFailed;
            if (state.startFailed) {
                mainBtn.innerHTML = '<i class="fas fa-rotate-right"></i><span>Riprova</span>';
                updateSecondBtn('power_off');
            }
            break;
        case STATE.WORK_MODE:
            mainBtn.disabled = pauseLockedByBattery();
            secondBtn.disabled = false;        
            updateMainBtn('pause');
            if (mainBtn.disabled) mainBtn.innerHTML = '<i class="fas fa-pause"></i><span>Pausa</span>' +
                '<small class="btn-sub">Batteria scarica: il robot va a ricaricarsi</small>';   // owner 2026-12-10
            const second = state.startMode === 'static' || state.startMode === 'balance' ? 'power_off' : 'home';
            updateSecondBtn(second);
            if (mainBtn.disabled && second === 'home') secondBtn.innerHTML +=
                '<small class="btn-sub">Il robot va a ricaricarsi</small>';
            break;
        case STATE.PAUSED:
            mainBtn.disabled = false;        
            secondBtn.disabled = false;        
            updateMainBtn('play');
            if (state.startMode === 'static' || state.startMode === 'balance') updateSecondBtn('power_off');
            break;
        case STATE.DOCKED:
            mainBtn.disabled = false;        
            secondBtn.disabled = false;        
            updateMainBtn('start_robot');
            updateSecondBtn('power_off');
            break;    
        case STATE.RECOVERY_FROM_EMERGENCY:
            mainBtn.disabled = false;        
            secondBtn.disabled = false;        
            updateMainBtn('start_robot');
            updateSecondBtn('power_off');
            break;
        default:
            break;
    }
}

// Owner 2026-12-09: during the low-battery return home Pausa/Riprendi is greyed out (setting lockPauseOnBatteryHome,
// default on). Torna in base stays usable: it starts the same return again if the first one crashed.
export function pauseLockedByBattery() {
    return getRobotState().batteryHome && getSetting('lockPauseOnBatteryHome') !== false;
}

function updateMainBtn(show){

    const mainBtn = document.getElementById('mainBtn');

    if (show == 'start_robot'){
        mainBtn.innerHTML = '<i class="fas fa-circle-play"></i><span>Accendi Adriano</span>';        
        mainBtn.classList.remove('play');
        mainBtn.classList.remove('pause');
    }
    else if (show == 'pause'){
        mainBtn.innerHTML = '<i class="fas fa-pause"></i><span>Pausa</span>';
        mainBtn.classList.add('play'); 
        mainBtn.classList.remove('pause');       
    }
    else if (show == 'play'){
        mainBtn.innerHTML = '<i class="fas fa-play"></i><span>Riprendi</span>';
        mainBtn.classList.add('pause');
        mainBtn.classList.remove('play');
    }
}

function updateSecondBtn(show){

    const secondBtn = document.getElementById('secondBtn');

    if (show == 'power_off'){
        secondBtn.innerHTML = '<i class="fas fa-power-off"></i><span>Spegni</span>';  
        secondBtn.classList.remove('home');      
    }
    else if (show == 'home'){
        secondBtn.innerHTML = '<i class="fas fa-home"></i><span>Torna in base</span>';
        secondBtn.classList.add('home');        
    }
}

// Carica i componenti HTML
export async function loadComponent(elementId, componentPath) {
    try {
        const response = await fetch(componentPath);
        const html = await response.text();
        document.getElementById(elementId).innerHTML = html;
    } catch (error) {
        console.error(`Error loading component ${componentPath}:`, error);
    }
}

export function updateBatteryGraphics(powerAlert, isCharging, isDocked, batteryLevel){
    const batteryIcon = document.getElementById('batteryIcon');
    const batteryStatus = document.getElementById('batteryStatus');
    const dockingStation = document.getElementById('dockingStation');
    const dockingIcon = document.getElementById('dockingIcon');

    batteryIcon.innerHTML = "";

    if (powerAlert) {
        batteryStatus.style.backgroundColor = UI_STATES.BATTERY_ALERT.color;
        batteryIcon.innerHTML += "<span style=\"color:rgb(250, 155, 30)\"><i class=\"fa fa-triangle-exclamation blink\"></i></span>";
        dockingIcon.innerHTML = "<span style=\"color:rgb(250, 155, 30)\"><i class=\"fas fa-charging-station blink\"></i></span>";
    } else {
        batteryStatus.style.backgroundColor = UI_STATES.BATTERY_OK.color;
        dockingIcon.innerHTML = "<i class=\"fas fa-charging-station\"></i>";

        if (batteryLevel > 75){          //75-100%
            batteryIcon.innerHTML += "<i class=\"fa fa-battery-full\"></i>";
        }
        else {
            if (batteryLevel > 50){      //50-75%
                batteryIcon.innerHTML += "<i class=\"fa fa-battery-three-quarters\"></i>";
            }
            else {
                if (batteryLevel > 25){  //25-50%
                    batteryIcon.innerHTML += "<i class=\"fa fa-battery-half\"></i>";
                }
                else {                  //0-25%
                    batteryIcon.innerHTML += "<i class=\"fa fa-battery-quarter\"></i>";
                }
            }   
        }
    }

    if (!powerAlert && batteryLevel > 0) {
        batteryIcon.innerHTML += ` ${Math.round(batteryLevel)}%`;
    }

    if (isCharging){
        batteryIcon.innerHTML += " <i class=\"fa fa-bolt blink\"></i>";
    }    

    dockingStation.style.display = (isDocked == true)?'block':'none';
    setRobotState(undefined, isDocked == true);

}

export function openPopup() {
    document.getElementById('popupOverlay').style.display = 'block';
    document.getElementById('popup').style.display = 'block';
}

function handleVolumeChange (e) {
    const volume = e.target.value;
    
    // Aggiorna il volume del sistema
    setVolumeLevel(volume);
}

// Funzione per ottenere il volume corrente
async function getInitialVolume() {
    try {
        const command = "pactl list sinks | grep \"Volume:\" | head -n 1";
        const volumeString = await sendLocalCommand(command, undefined, true);  // needs the output
        // Extract the percentage value (e.g. 75%)
        let pactlVolume = parseInt(volumeString.output.split('%')[0].split('/').pop().trim());
        // Limits to 150 and map on the slider
        if (isNaN(pactlVolume)) pactlVolume = 50;
        if (pactlVolume > 150) pactlVolume = 150;
        return pactlVolume;
    } catch (error){
        return 50;      //Default in case of error
    }
}

function setVolumeLevel(level){
    // Limits the level between 0 and 150
    let pactlLevel = Math.max(0, Math.min(150, parseInt(level)));
    // Use of pactl to control output volume (accepts also >100%)
    sendLocalCommand(`pactl set-sink-volume @DEFAULT_SINK@ ${pactlLevel}%`);
}

export async function setVolume() {
    document.getElementById('popupOverlay').style.display = 'block';
    document.getElementById('popupVolume').style.display = 'block';

    const volumeSlider = document.getElementById('volumeSlider');
    volumeSlider.value = await getInitialVolume();
    volumeSlider.addEventListener('input', handleVolumeChange);
    setTimeout(() => {
        closeVolumeMenu();
    }, 10000);      // Close after 10 seconds
}

export function closeAdminMenu() {
    document.getElementById('popupOverlay').style.display = 'none';
    document.getElementById('popup').style.display = 'none';
}

export function closeVolumeMenu() {
    document.getElementById('popupOverlay').style.display = 'none';
    document.getElementById('popupVolume').style.display = 'none';
    document.getElementById('volumeSlider').removeEventListener('input', handleVolumeChange);    
}

export function showLoading(val) {
    const overlay = document.getElementById('loadingOverlay');
    overlay.style.display = (val)?'flex':'none';
}
