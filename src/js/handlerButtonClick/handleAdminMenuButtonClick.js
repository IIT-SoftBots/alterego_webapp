import { sendCommand, showSyncedPopup, stopBatteryCheck } from '../api.js';
import { LAUNCH_COMMANDS } from '../constants.js';
import { openPopup } from '../utils.js';
import { logStartupEvent } from '../startupLog.js';

// Screen lock: relock RELOCK_MS after the LAST touch (was: 30 s after the unlock, also in the middle of a pause or
// a popup; owner 2026-12-01 "screen unlock was required twice"). Never relock while the spinner or a popup shows.
const RELOCK_MS = 30000;
const busyOnScreen = () => {
    const loading = document.getElementById('loadingOverlay');
    return !!((loading && loading.style.display === 'flex') || document.querySelector('.swal2-popup.swal2-show'));
};

export function clickMonitorClose(monitor, unlockMonitor){
    
    monitor.executeCloseFunction();
    unlockMonitor.executeCloseFunction();
}

export class ClickMonitor {
    constructor(websocket, imageElement, maxClicks = 3, timeWindow = 1000) {
        this.websocket = websocket;
        this.imageElement = imageElement;
        this.maxClicks = maxClicks;
        this.timeWindow = timeWindow; // millisecondi
        this.clickTimestamps = [];
        this.init();
    }

    init() {
        // Aggiungi event listener per i click
        this.imageElement.addEventListener('click', this.handleClick.bind(this));
    }

    handleClick(event) {
        const currentTime = Date.now();
        
        // Filtra i timestamp più vecchi del timeWindow
        this.clickTimestamps = this.clickTimestamps.filter(timestamp => 
            currentTime - timestamp <= this.timeWindow
        );
        
        // Aggiungi il nuovo timestamp
        this.clickTimestamps.push(currentTime);
        
        // Controlla se abbiamo raggiunto il numero massimo di click
        if (this.clickTimestamps.length >= this.maxClicks) {
            openPopup();
        }
    }

    async executeCloseFunction() {
        // Implementa qui la logica per chiudere l'applicazione
        console.log('Closing Application...');
               
        // Stop Battery Monitor
        sendCommand(`${LAUNCH_COMMANDS.BATTERY_MONITOR.STOP}`);
        await new Promise(r => setTimeout(r, 1000));
        console.log("Stop Battery Monitoring");

        // Stop checking battery
        stopBatteryCheck();        

        this.websocket.send(JSON.stringify({ type: 'closeApp' })); // Invia un messaggio di chiusura al server
    
        // Esempio per browser:
        //window.close();
        
        // Rimuovi l'event listener
        this.imageElement.removeEventListener('click', this.handleClick.bind(this));

    }
}

export class UnlockClickMonitor {
    constructor(websocket, unlockElement, maxClicks = 3, timeWindow = 1000) {
        this.websocket = websocket;
        this.unlockElement = unlockElement;
        this.maxClicks = maxClicks;
        this.timeWindow = timeWindow; // millisecondi
        this.clickTimestamps = [];
        this.init();
    }

    init() {
        // Aggiungi event listener per i click
        this.unlockElement.addEventListener('click', this.handleClick.bind(this));
        this.unlockElement.style.display = 'block';
        logStartupEvent('ui', 'ui.locked', { outcome: 'page_load' });   // every reload (kiosk restart) locks again
        // Any touch while unlocked restarts the relock timer (capture: also touches on buttons that stop propagation).
        document.addEventListener('pointerdown', () => { if (this.relockTimer) this.armRelock(); }, true);
    }

    armRelock() {
        clearTimeout(this.relockTimer);
        this.relockTimer = setTimeout(() => {
            if (busyOnScreen()) { this.armRelock(); return; }
            this.relockTimer = null;
            this.unlockElement.style.display = 'block';
            logStartupEvent('ui', 'ui.relock', { outcome: 'idle' });
        }, RELOCK_MS);
    }

    setLocked(val){
        this.guiLocked = val;
    }

    async handleClick(event) {
        const currentTime = Date.now();
        
        // Filtra i timestamp più vecchi del timeWindow
        this.clickTimestamps = this.clickTimestamps.filter(timestamp => 
            currentTime - timestamp <= this.timeWindow
        );
        
        // Aggiungi il nuovo timestamp
        this.clickTimestamps.push(currentTime);
        
        // Controlla se abbiamo raggiunto il numero massimo di click
        if (this.clickTimestamps.length >= this.maxClicks) {

             // First popup - Global warning
            const warnAnsw = await showSyncedPopup(this.websocket, {
                title: 'Sblocca lo schermo',
                text: "Vuoi sbloccare lo schermo?",
                icon: 'warning',
                showCancelButton: true, cancelButtonText: 'Annulla',
                allowOutsideClick: false,
                allowEscapeKey: false,
                confirmButtonText: 'Sì'
            });
            
            if (!warnAnsw) return false;

            this.unlockElement.style.display = 'none';
            logStartupEvent('ui', 'ui.unlock', { outcome: 'confirmed' });
            this.armRelock();
        }
    }

    executeCloseFunction() {
        
        // Rimuovi l'event listener
        this.unlockElement.removeEventListener('click', this.handleClick.bind(this));
    }
}
