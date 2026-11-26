// Noir Rover, the Cockpit UI. Boot, the hash router, and the shell every screen shares: nav,
// status pills, the dock with the live picture and Stop, the Stopped state, toasts.
// Screens live in js/screens/<name>.js (+ screens/<name>.css) and load on first visit. Each
// exports mount(section, ctx) and may export show(params) and hide().

import * as api from './api.js';
import { store } from './store.js';
import * as video from './video.js';
import * as voice from './voice.js';
import * as input from './input.js';
import { $, $$, h, icon, setIcon, fill, toast, typing, clockS, duration, menu } from './ui.js';

const SCREENS = {
  drive: 'Drive', casefile: 'Case file', casebook: 'Casebook', missions: 'Missions',
  people: 'People', lab: 'Lab', setup: 'Setup',
};
const loaded = new Map();     // name -> module
let current = null;

// ── Stop, from anywhere ─────────────────────────────────────────────────────
/** Stop: the socket message and POST /api/stop both, and cut his voice. */
export function stopNow() {
  input.releaseAll();
  voice.cutOff();
  api.send({ type: 'stop' });
  api.stop().then((res) => { if (res.ok === false) toast(res.why, 'bad'); });
}
input.onPadStop(stopNow);

addEventListener('keydown', (e) => {
  if (e.code !== 'Space' && e.key !== 'Escape') return;
  if (typing()) { if (e.key === 'Escape') document.activeElement.blur(); return; }
  if (e.code === 'Space' && e.target.closest?.('[data-action="release"]')) return;
  e.preventDefault();
  if (!e.repeat) stopNow();
}, true);

document.addEventListener('click', (e) => {
  if (e.target.closest('[data-action="stop"]')) stopNow();
});

// "Hold to release": a press of about 0.7 s on any [data-action=release] → POST /api/release.
const HOLD_MS = 700;
function holdToRelease(btn) {
  let start = 0, raf = 0;
  const reset = () => { cancelAnimationFrame(raf); start = 0; btn.style.setProperty('--p', 0); };
  const frame = () => {
    const p = Math.min(1, (performance.now() - start) / HOLD_MS);
    btn.style.setProperty('--p', p);
    if (p < 1) { raf = requestAnimationFrame(frame); return; }
    reset();
    api.release().then((res) => { if (res.ok === false) toast(res.why, 'warn'); });
  };
  const begin = () => { if (!start) { start = performance.now(); raf = requestAnimationFrame(frame); } };
  btn.addEventListener('pointerdown', (e) => { e.preventDefault(); btn.setPointerCapture?.(e.pointerId); begin(); });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) btn.addEventListener(ev, reset);
  btn.addEventListener('keydown', (e) => { if (e.key === 'Enter' && !e.repeat) { e.preventDefault(); begin(); } });
  btn.addEventListener('keyup', (e) => { if (e.key === 'Enter') reset(); });
  btn.addEventListener('contextmenu', (e) => e.preventDefault());
}
/** Wire every release button inside root (screens call this for their own). */
export function wireRelease(root = document) {
  for (const b of $$('[data-action="release"]', root)) {
    if (!b.dataset.wired) { b.dataset.wired = '1'; holdToRelease(b); }
  }
}

// ── State from the server ───────────────────────────────────────────────────
function applyState(s) {
  if (!s || s.ok === false) return;
  for (const k of ['robot', 'link', 'sensors', 'motion', 'voice', 'missions', 'model', 'settings', 'version']) {
    if (k in s) store.set(k, s[k]);
  }
}

api.on('hello', (ev) => {
  applyState(ev.state);
  store.set('faces', { faces: ev.state?.faces || [], ts: ev.ts });
});
api.on('telemetry', (ev) => { if (ev.sensors) store.set('sensors', ev.sensors); if (ev.link) store.set('link', ev.link); });
api.on('motion', (ev) => store.set('motion', ev.state));
api.on('voice', (ev) => store.set('voice', { state: ev.state, heard: ev.heard ?? '' }));
api.on('mission', (ev) => { if (ev.state) store.patch('missions', ev.state); });
api.on('notice', (ev) => toast(ev.text, ev.level || 'info'));
// Who is in view and the last look: kept so a screen opened later still has them.
api.on('faces', (ev) => store.set('faces', { faces: ev.faces || [], ts: ev.ts }));
api.on('look', (ev) => store.set('look', { look: ev.look || null, boxes: ev.boxes || [], ts: ev.ts }));
// The conversation as it streams, so Drive can replay what arrived before it was opened.
const turnEvents = [];
for (const t of ['turn.start', 'turn.step', 'turn.say', 'turn.end']) {
  api.on(t, (ev) => { turnEvents.push(ev); if (turnEvents.length > 300) turnEvents.splice(0, turnEvents.length - 300); });
}
api.on('pong', (ev) => store.set('rtt', ev.rtt));
api.onStatus((st) => store.set('conn', st));

store.watch('settings', (s) => { if (s) voice.setVolume(s.volume); });

// Remember when Stop latched (as this browser saw it) for "Stop was pressed at …".
// If the first state we see is already latched, we don't know when, so we don't say.
let wasLatched = null;
store.watch('motion', (m) => {
  const latched = !!m?.latched;
  if (latched && wasLatched === false) store.set('latchedAt', Date.now() / 1000);
  if (!latched) store.set('latchedAt', null);
  wasLatched = latched;
  $('#latched').hidden = !latched;
  const at = store.get('latchedAt');
  $('#latched-text').textContent = at
    ? `Stop was pressed at ${clockS(at)}. Nothing drives until you release it, including Noir.`
    : 'Nothing drives until you release it, including Noir.';
});

// ── Status pills ────────────────────────────────────────────────────────────
function renderRobot() {
  const el = $('#st-robot');
  const robot = store.get('robot') || store.get('link')?.kind;
  const conn = store.get('conn');
  el.classList.toggle('sim', robot === 'sim');
  el.classList.remove('warn');
  if (!robot) {
    fill(el, icon('plug', 'sm'), h('b', null, conn?.state === 'open' ? 'Starting' : 'Not connected'));
    if (conn?.state !== 'open') el.classList.add('warn');
    return;
  }
  const connected = store.get('link')?.connected !== false;
  fill(el, icon(robot === 'sim' ? 'cube' : 'robot', 'sm'), h('b', null, robot === 'sim' ? 'Simulator' : 'Robot'),
    connected ? null : h('span', null, 'not answering'));
  if (!connected) el.classList.add('warn');
}

function renderLink() {
  const conn = store.get('conn') || { state: 'connecting' };
  const rtt = store.get('rtt');
  const el = $('#st-link');
  const mini = $('#p-link');
  el.classList.remove('warn', 'bad');
  mini.classList.remove('warn', 'bad');
  if (conn.state === 'open' && rtt != null) {
    fill(el, icon('wifi-high', 'sm'), 'Link ', h('span.num', null, String(Math.round(rtt)), h('small', null, 'ms')));
    fill(mini, icon('wifi-high'), h('span.num', null, String(Math.round(rtt))), 'ms');
    el.setAttribute('aria-label', `Link ${Math.round(rtt)} ms`);
  } else if (conn.state === 'open' || conn.state === 'connecting') {
    fill(el, icon('wifi-high', 'sm'), 'Link ', h('span.dim', null, 'connecting'));
    fill(mini, icon('wifi-high'), 'connecting');
    el.removeAttribute('aria-label');
  } else {
    const s = Math.ceil((conn.retryIn || 0) / 1000);
    fill(el, icon('wifi-slash', 'sm'), h('b', null, 'Offline'), h('span', null, s > 0 ? `retry in ${s} s` : 'retrying'));
    fill(mini, icon('wifi-slash'), 'Offline');
    el.classList.add('bad');
    mini.classList.add('bad');
    el.removeAttribute('aria-label');
  }
}

const LOW_BATTERY = 20;   // percent: below this the pill turns amber and Drive shows the low state
function batteryIcon(s) {
  if (s.charging) return 'battery-charging';
  if (s.battery_pct <= LOW_BATTERY) return 'battery-low';
  return s.battery_pct < 60 ? 'battery-medium' : 'battery-high';
}
function renderBattery() {
  const s = store.get('sensors');
  const el = $('#st-batt');
  const mini = $('#p-batt');
  if (!s || s.battery_pct == null) { el.hidden = true; mini.hidden = true; return; }
  el.hidden = false;
  mini.hidden = false;
  const pct = Math.round(s.battery_pct);
  const low = pct <= LOW_BATTERY && !s.charging;
  // Time left only when the app reports it (an optional `battery_left_s` on Sensors).
  const left = s.charging ? (s.full ? 'full' : 'charging') : s.battery_left_s != null ? `${duration(s.battery_left_s)} left` : '';
  fill(el, icon(batteryIcon(s), 'sm'), h('span.num', null, `${pct}%`), left ? h('span.dim', null, left) : null);
  el.classList.toggle('warn', low);
  el.setAttribute('aria-label', `Battery ${pct}%${left ? `, ${left}` : ''}`);
  fill(mini, icon(batteryIcon(s)), h('span.num', null, `${pct}%`));
  mini.classList.toggle('warn', low);
}

store.watch('robot', renderRobot);
store.watch('link', renderRobot);
store.watch('conn', () => { renderRobot(); renderLink(); });
store.watch('rtt', renderLink);
store.watch('sensors', renderBattery);
setInterval(() => { if (store.get('conn')?.state === 'closed') renderLink(); }, 1000);

// The dock's picture goes grey and says so when the frame is stale.
store.watch('frame', (f) => {
  const pip = $('#pip');
  const stale = !f?.ok;
  pip.classList.toggle('stale', stale);
  $('#pip-label').textContent = !f?.ts ? 'No picture' : stale ? `No picture · ${f.age.toFixed(1)} s` : 'Live';
});

// ── Layout: desktop, or a phone held sideways (Drive with sticks) or upright (Talk) ──
function layout() {
  const w = innerWidth, hgt = innerHeight;
  const phone = w < 900 || hgt < 500;
  const l = !phone ? 'desk' : w > hgt ? 'land' : 'port';
  if (document.body.dataset.layout !== l) {
    document.body.dataset.layout = l;
    store.set('layout', l);
  }
}
addEventListener('resize', layout);

// ── Router ──────────────────────────────────────────────────────────────────
function parseHash() {
  const raw = location.hash.replace(/^#\/?/, '');
  const [path, query = ''] = raw.split('?');
  const name = path.split('/')[0];
  return { name: name in SCREENS ? name : 'drive', params: Object.fromEntries(new URLSearchParams(query)) };
}

function loadCss(name) {
  return new Promise((resolve) => {
    const link = h('link', { rel: 'stylesheet', href: `screens/${name}.css` });
    link.onload = link.onerror = () => resolve();
    document.head.append(link);
  });
}

const ctx = {
  api, store, video, voice, input, toast, stopNow, wireRelease,
  /** turn.* events received so far this session (oldest first). */
  recentTurnEvents: () => turnEvents.slice(),
  go: (route) => { location.hash = `#/${route}`; },
  /** The grey line next to the nav. */
  setSub: (name, text) => { if (current === name) $('#sub').textContent = text || ''; subs[name] = text || ''; },
  /** Buttons that sit in the top bar for this screen (Missions' "Return to dock"). */
  setTopExtra: (name, ...nodes) => { extras[name] = nodes; if (current === name) fill($('#top-extra'), ...nodes); },
};
const subs = {};
const extras = {};

async function route() {
  const { name, params } = parseHash();
  let mod = loaded.get(name);
  if (!mod) {
    try {
      const [m] = await Promise.all([import(`./screens/${name}.js`), loadCss(name)]);
      mod = m;
    } catch {
      // The app went away before this screen was loaded: say so, and try again on the next visit.
      fill($(`#scr-${name}`), h('div.empty.fill', null, icon('wifi-slash'), h('b', null, 'Can’t load this screen.'),
        h('span', null, 'The app isn’t answering. It will load when you come back here once it’s running.')));
      mod = { failed: true };
    }
    if (!mod.failed) {
      loaded.set(name, mod);
      fill($(`#scr-${name}`));
      try { await mod.mount($(`#scr-${name}`), ctx); } catch (err) { console.error(`mount ${name} failed`, err); }
    }
  }
  if (parseHash().name !== name) return;   // moved on while it loaded
  if (current && current !== name) {
    $(`#scr-${current}`).hidden = true;
    try { loaded.get(current)?.hide?.(); } catch (err) { console.error(err); }
  }
  current = name;
  store.set('screen', name);
  document.body.dataset.screen = name;
  document.title = `${SCREENS[name]} · Noir Rover`;
  $(`#scr-${name}`).hidden = false;
  for (const a of $$('[data-route]')) {
    if (a.dataset.route === name) a.setAttribute('aria-current', 'page');
    else a.removeAttribute('aria-current');
  }
  if (['people', 'lab', 'setup'].includes(name)) $('#tab-more').setAttribute('aria-current', 'page');
  $('#sub').textContent = subs[name] || '';
  fill($('#top-extra'), ...(extras[name] || []));
  $('#p-title').textContent = name === 'drive' ? 'Noir' : SCREENS[name];
  input.setEnabled(name === 'drive');
  try { mod.show?.(params); } catch (err) { console.error(`show ${name} failed`, err); }
  video.redraw();
}

$('#tab-more').addEventListener('click', (e) => {
  menu(e.currentTarget, [
    { value: 'people', label: 'People', icon: 'users' },
    { value: 'lab', label: 'Lab', icon: 'flask' },
    { value: 'setup', label: 'Setup', icon: 'gear' },
  ].map((it) => ({ ...it, checked: it.value === current })), (v) => ctx.go(v));
});

// ── Boot ────────────────────────────────────────────────────────────────────
layout();
wireRelease();
video.attach($('#pip-canvas'));
api.startEvents();
video.startVideo();
voice.startVoice();
api.getState().then((s) => { applyState(s); store.set('booted', true); });
addEventListener('hashchange', route);
route();

// For the console and tests: the app's state, read-only use.
window.noir = { store, api };
export { setIcon };
