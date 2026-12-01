// Adriano's head (from images/adriano-testa.svg) with one expression per situation (John, 2026-12-01).
// face(expr, withBody) returns inline SVG. expr: happy | talk | think | move | wait | sleep | home
// withBody: whole robot (images/adriano.svg) instead of the head only
const DEFS = `
  <defs>
    <radialGradient id="adf-head" cx="40%" cy="35%" r="70%"><stop offset="0" stop-color="#ffffff"/><stop offset="1" stop-color="#e6e8ec"/></radialGradient>
    <linearGradient id="adf-body" x1="0" x2="1"><stop offset="0" stop-color="#e9ebef"/><stop offset=".5" stop-color="#ffffff"/><stop offset="1" stop-color="#e3e6eb"/></linearGradient>
    <filter id="adf-glow" x="-50%" y="-50%" width="200%" height="200%"><feGaussianBlur stdDeviation="2.2" result="b"/><feMerge><feMergeNode in="b"/><feMergeNode in="SourceGraphic"/></feMerge></filter>
  </defs>
`;

const HEAD = `
  <ellipse cx="120" cy="58" rx="54" ry="50" fill="url(#adf-head)" stroke="#d5d9df" stroke-width="1.5"/>
  <g fill="#9aa0a8">
    <circle cx="104" cy="18" r="1.6"/><circle cx="112" cy="16" r="1.6"/><circle cx="120" cy="15" r="1.6"/><circle cx="128" cy="16" r="1.6"/><circle cx="136" cy="18" r="1.6"/>
    <circle cx="100" cy="25" r="1.6"/><circle cx="108" cy="23" r="1.6"/><circle cx="116" cy="22" r="1.6"/><circle cx="124" cy="22" r="1.6"/><circle cx="132" cy="23" r="1.6"/><circle cx="140" cy="25" r="1.6"/>
    <circle cx="112" cy="29" r="1.6"/><circle cx="120" cy="28" r="1.6"/><circle cx="128" cy="29" r="1.6"/>
  </g>`;

// body, arms and wheels from images/adriano.svg (drawn before the head)
const ARM = (x, cls) => `
  <g class="${cls}">
    <rect x="${x}" y="104" width="30" height="26" rx="4" fill="#2b2b2b"/>
    <rect x="${x + 4}" y="128" width="22" height="18" rx="4" fill="#f4f5f7" stroke="#cfd3d9"/>
    <circle cx="${x + 15}" cy="137" r="3" fill="#cfd3d9"/>
    <rect x="${x}" y="144" width="30" height="26" rx="4" fill="#2b2b2b"/>
    <rect x="${x + 4}" y="168" width="22" height="16" rx="4" fill="#f4f5f7" stroke="#cfd3d9"/>
    <rect x="${x + 1}" y="182" width="28" height="22" rx="4" fill="#2b2b2b"/>
    <path d="M${x + 4} 204 l-2 14 M${x + 12} 205 l-1 16 M${x + 20} 205 l1 15 M${x + 27} 204 l3 12" stroke="#2b2b2b" stroke-width="4" stroke-linecap="round"/>
  </g>`;
const BODY = `
  <ellipse class="adf-shadow" cx="120" cy="290" rx="92" ry="8" fill="#000" opacity=".12"/>
  <rect x="22" y="222" width="34" height="64" rx="14" fill="#2b2b2b"/>
  <rect x="184" y="222" width="34" height="64" rx="14" fill="#2b2b2b"/>
  <g class="adf-tread" stroke="#444" stroke-width="2"><path d="M26 236h26M26 250h26M26 264h26M26 278h26"/><path d="M188 236h26M188 250h26M188 264h26M188 278h26"/></g>
  <path d="M48 232 Q120 214 192 232 L198 270 Q120 288 42 270 Z" fill="#d7263d"/>
  <path d="M70 236 Q120 226 170 236 L172 256 Q120 266 68 256 Z" fill="#fff" opacity=".9"/>
  <path d="M72 132 Q120 122 168 132 L150 176 Q146 196 160 232 Q120 244 80 232 Q94 196 90 176 Z" fill="url(#adf-body)" stroke="#d5d9df" stroke-width="1.5"/>
  <path d="M90 170 Q120 178 150 170 L148 184 Q120 191 92 184 Z" fill="#f2b51c"/>
  <rect x="115" y="168" width="10" height="68" rx="3" fill="#f4f5f7" stroke="#cfd3d9"/>
  <path d="M60 120 Q120 104 180 120 L170 150 Q120 162 70 150 Z" fill="#d7263d"/>
  <rect x="64" y="108" width="112" height="16" rx="6" fill="#2b2b2b"/>
  ${ARM(34, 'adf-arm-l')}
  ${ARM(176, 'adf-arm-r')}
  <rect x="108" y="98" width="24" height="14" rx="4" fill="#3a3a3a"/>`;

const BROWS = (lt = 0, rt = 0, dy = 0) => `
  <rect x="88" y="${40 + dy}" width="22" height="6" rx="3" fill="#f7f7f8" stroke="#c9cdd3" transform="rotate(${lt} 99 ${43 + dy})"/>
  <rect x="130" y="${40 + dy}" width="22" height="6" rx="3" fill="#f7f7f8" stroke="#c9cdd3" transform="rotate(${rt} 141 ${43 + dy})"/>`;

// open eyes; dx/dy move the light reflection (where he looks)
const EYES = (dx = 0, dy = 0) => `
  <ellipse cx="99" cy="60" rx="10" ry="12" fill="#1f2a3a"/><ellipse cx="141" cy="60" rx="10" ry="12" fill="#1f2a3a"/>
  <ellipse cx="${96 + dx}" cy="${56 + dy}" rx="3" ry="3.5" fill="#6b84a8" opacity=".8"/>
  <ellipse cx="${138 + dx}" cy="${56 + dy}" rx="3" ry="3.5" fill="#6b84a8" opacity=".8"/>`;
const EYES_CLOSED = `<g fill="none" stroke="#1f2a3a" stroke-width="4" stroke-linecap="round"><path d="M89 62 Q99 68 109 62"/><path d="M131 62 Q141 68 151 62"/></g>`;
const EYES_HAPPY  = `<g fill="none" stroke="#1f2a3a" stroke-width="4.5" stroke-linecap="round"><path d="M89 64 Q99 52 109 64"/><path d="M131 64 Q141 52 151 64"/></g>`;

const SMILE = `
  <path d="M100 80 Q120 94 140 80 Q138 89 120 92 Q102 89 100 80 Z" fill="#0f1a2a"/>
  <g filter="url(#adf-glow)" stroke="#5fd0ff" stroke-width="2.2" stroke-linecap="round">
    <path d="M106 83v4 M110 84v5 M114 85v5 M118 85.5v5 M122 85.5v5 M126 85v5 M130 84v5 M134 83v4"/>
    <path d="M101 81 Q120 95 139 81" fill="none" stroke-width="2"/>
  </g>`;
// talking: LED bars go up and down (CSS animation .adf-bar)
const TALK = `
  <rect x="100" y="78" width="40" height="18" rx="9" fill="#0f1a2a"/>
  <g filter="url(#adf-glow)" stroke="#5fd0ff" stroke-width="2.6" stroke-linecap="round">
    ${[106, 111, 116, 121, 126, 131, 136].map((x, i) =>
      `<line class="adf-bar" style="animation-delay:${(i % 4) * 0.12}s" x1="${x - 1.5}" y1="82" x2="${x - 1.5}" y2="92"/>`).join('')}
  </g>`;
const FLAT = `<rect x="104" y="82" width="32" height="8" rx="4" fill="#0f1a2a"/>
  <line x1="108" y1="86" x2="132" y2="86" stroke="#5fd0ff" stroke-width="2" stroke-linecap="round" filter="url(#adf-glow)"/>`;
const SMALL_O = `<ellipse cx="120" cy="86" rx="7" ry="6" fill="#0f1a2a"/><ellipse cx="120" cy="86" rx="4" ry="3" fill="none" stroke="#5fd0ff" stroke-width="1.6" filter="url(#adf-glow)"/>`;

const EXTRA = {
  think: `<g fill="#8b5cf6"><circle class="adf-dot" cx="172" cy="22" r="4"/><circle class="adf-dot" style="animation-delay:.25s" cx="183" cy="12" r="5"/><circle class="adf-dot" style="animation-delay:.5s" cx="196" cy="2" r="6"/></g>`,
  sleep: `<g fill="#6b7280" font-family="Arial" font-weight="700"><text class="adf-z" x="168" y="26" font-size="16">z</text><text class="adf-z" style="animation-delay:.6s" x="180" y="12" font-size="20">z</text></g>`,
  home:  `<path d="M176 30 l7 -14 h-6 l3 -12 -11 18 h6 z" fill="#facc15" stroke="#ca8a04" stroke-width="1"/>`
};

const FACES = {
  happy: () => BROWS() + EYES() + SMILE,
  move:  () => BROWS(0, 0, -1) + EYES(5, 1) + SMILE,
  talk:  () => BROWS(-4, 4, -2) + EYES() + TALK,
  think: () => BROWS(6, -6, -3) + EYES(4, -4) + SMALL_O + EXTRA.think,
  wait:  () => BROWS(8, -8) + EYES(0, 2) + FLAT,
  sleep: () => BROWS(0, 0, 2) + EYES_CLOSED + FLAT + EXTRA.sleep,
  home:  () => BROWS(-4, 4, -2) + EYES_HAPPY + SMILE   // at home, resting: happy closed eyes
};

export function face(expr, withBody) {
  const draw = FACES[expr] || FACES.happy;
  const view = withBody ? '0 -8 240 306' : '60 -6 146 118';
  return `<svg class="adf adf-${expr}${withBody ? ' adf-full' : ''}" xmlns="http://www.w3.org/2000/svg" viewBox="${view}" aria-hidden="true">` +
         `${DEFS}<g class="adf-robot">${withBody ? BODY : ''}<g class="adf-head">${HEAD}${draw()}</g></g></svg>`;
}
