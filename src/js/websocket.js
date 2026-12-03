// websocket.js
const WebSocket = require('ws');
const fs = require('fs');
const path = require('path');
const { exec } = require('child_process'); // Importa exec

// In-memory state storage con aggiunta di UI state
let pageState = {
    isPowered: false,
    isRunning: false,
    pipelineState: 0,
    uiState: {
        activePopup: null,
        notifications: []
    }
};

const stateFile = path.join(__dirname, 'state.json');
console.log("📁 Stato salvato in:", stateFile);
if (fs.existsSync(stateFile)) {
    try {
        pageState = JSON.parse(fs.readFileSync(stateFile, 'utf-8'));
    }
    catch (error) {
        console.error("❌ Error parsing state file:", error);
    }
}
delete pageState.power;   // a battery reading from before a restart is not a reading (power-monitor.js)
pageState.navSeq = Number(pageState.navSeq) || 0;   // review round 8: every broadcast carries navSeq (server-owned)

const wss = new WebSocket.Server({ noServer: true });

wss.on('connection', (ws) => {
    console.log("🔗 Nuovo client connesso");
    
    if (ws.readyState === WebSocket.OPEN) {
        ws.send(JSON.stringify({ 
            type: 'stateUpdate', 
            data: pageState 
        }));
    }

    ws.on('message', (message) => {
        try {
            const data = JSON.parse(message);
            
            switch(data.type) {
                case 'requestInitialState':
                    // Invia immediatamente lo stato corrente al nuovo client
                    ws.send(JSON.stringify({ 
                        type: 'stateUpdate', 
                        data: pageState 
                    }));
                    break;
                    
                case 'stateUpdate':
                    if (data.data) {
                        // Review round 7 (item 1): the server owns navSeq. A page's own copy can lag (lower or equal);
                        // any navigation update moves the counter forward, so the kiosk's Home sees it as a cancel.
                        const upd = Object.assign({}, data.data);
                        if ('navSeq' in upd) upd.navSeq = (Number(pageState.navSeq) || 0) + 1;
                        pageState = { 
                            ...pageState, 
                            ...upd,
                            uiState: {
                                ...pageState.uiState,
                                ...(upd.uiState || {})
                            }
                        };
                    }
                    break;
                    
                case 'popup':
                    if (data.data) {
                        pageState = {
                            ...pageState,
                            uiState: {
                                ...pageState.uiState,
                                activePopup: data.data
                            }
                        };
                    }
                    break;
                    
                case 'notification':
                    if (data.data) {
                        const notifications = [...pageState.uiState.notifications, data.data].slice(-10);
                        pageState = {
                            ...pageState,
                            uiState: {
                                ...pageState.uiState,
                                notifications
                            }
                        };
                    }
                    break;
                    
                case 'closePopup':
                    pageState = {
                        ...pageState,
                        uiState: {
                            ...pageState.uiState,
                            activePopup: null
                        }
                    };
                    broadcastState();  // Assicurati che lo stato venga propagato
                    break;
                case 'closeApp':
                    // Esegui il comando per chiudere la finestra del browser
                    exec('pkill -f firefox', (error, stdout, stderr) => {
                        if (error) {
                            console.error(`Error closing Firefox: ${error}`);
                        } else {
                            console.log('Firefox closed successfully');
                        }
                
                        // Esegui il comando per chiudere il processo sulla porta 3000
                        exec('lsof -t -i :3000 | xargs kill -9', (error, stdout, stderr) => {
                            if (error) {
                                console.error(`Error closing process on port 3000: ${error}`);
                                return;
                            }
                            console.log('Process on port 3000 closed successfully');
                        });
                    });
                    break;
            }
            
            broadcastState();
        } catch (error) {
            console.error("❌ Errore parsing WebSocket message:", error);
        }
    });

    ws.on('close', () => {
        console.log("❌ Client disconnesso");
    });
});

function saveState() {
    const saved = Object.assign({}, pageState);
    delete saved.power;   // never saved (see setPower)
    fs.writeFileSync(stateFile, JSON.stringify(saved, null, 2));
}

function broadcastState() {
    saveState();
    wss.clients.forEach((client) => {
        if (client.readyState === WebSocket.OPEN) {
            client.send(JSON.stringify({ 
                type: 'stateUpdate', 
                data: pageState 
            }));
        }
    });
}

setInterval(() => {
    wss.clients.forEach((client) => {
        if (client.readyState === WebSocket.OPEN) {
            client.ping();
        }
    });
}, 30000);

// robot-health.js (2026-12-02): the server corrects the saved state when the robot is not what it says.
function getPageState() { return pageState; }

function resetToInit(reason, popup) {
    console.log(`🔄 Stato riportato a INIT (${reason})`);
    pageState = {
        ...pageState,
        isPowered: false,
        isRunning: false,
        pipelineState: 0,
        startFailed: false,
        uiState: { ...pageState.uiState, activePopup: popup || null }
    };
    broadcastState();
}

function setBootIds(bootIds) {
    pageState = { ...pageState, bootIds };
    saveState();
}

// power-monitor.js (P0-1/P0-2): the battery / emergency status, every 2 s. Kept in the page state (sent to a page
// when it connects) but not saved, and sent alone ({ power } only): main.js then skips its popup handling, which
// would otherwise close a page's local popup (the docking spinner) on every reading.
function setPower(power) {
    pageState = { ...pageState, power };
    const msg = JSON.stringify({ type: 'stateUpdate', data: { power } });
    wss.clients.forEach((client) => { if (client.readyState === WebSocket.OPEN) client.send(msg); });
}

// settings-store.js (owner 2026-12-03): maintenance mode, owned by the server (settings.json). Sent alone, like power;
// main.js shows the MANUTENZIONE banner from it.
function setMaintenanceMode(on) {
    pageState = { ...pageState, maintenanceMode: !!on };
    const msg = JSON.stringify({ type: 'stateUpdate', data: { maintenanceMode: !!on } });
    wss.clients.forEach((client) => { if (client.readyState === WebSocket.OPEN) client.send(msg); });
}

// pageState is reassigned on every update: use getPageState() (the exported pageState is the first object only).
module.exports = { wss, broadcastState, pageState, getPageState, resetToInit, setBootIds, setPower, setMaintenanceMode };