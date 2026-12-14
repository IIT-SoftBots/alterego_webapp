// Stub harness: copy src/js/workflow.js next to stub modules (see the commit message), then: node partial_start_20261214.mjs workflow.js down|up
// standUpProcedures: a missing inbound_data refuses the start before target_location and says the line.
const calls = [];
globalThis.__C = { STATE: {}, AUTONOMY: { ENABLED: false }, LAUNCH_COMMANDS: new Proxy({}, {get:(t,k)=>String(k)}), ROS_COMMANDS: {SETUP:'S', SETUP_LOCAL:'SL'} };
const file = process.argv[2], bridgeUp = process.argv[3] === 'up';
globalThis.__S = {
  initializeSystem: async () => true,
  sendCommand: async (c, m) => { calls.push(['remote', m && m.stage, c]); return true; },
  sendLocalCommand: async (c, m) => { calls.push(['local', m && m.stage, c]); return {output: ''}; },
  waitForNodes: async (nodes) => { const missing = nodes.filter(n => n.endsWith('inbound_data') && !bridgeUp);
      return { ready: missing.length === 0, missing }; },
  logStartupEvent: () => {}, getSetting: () => null, loadSettings: () => ({}),
};
const wf = await import('./' + file);
setTimeout(() => {}, 0);
const ok = await wf.standUpProcedures({ send() {} }, 'robot_adriano', 'a1', { navigation: true });
const stages = calls.map(c => c[1]);
const said = calls.some(c => c[2].includes('Avvio parziale rilevato, per favore riavviami.'));
console.log(JSON.stringify({ ok, target: stages.includes('target_location'), said }));
