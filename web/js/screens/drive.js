// Drive: the camera fills the window and everything floats over it on glass. Who has the wheel,
// the range and speed, the conversation with Noir, manual driving, his current line, and the
// states that interrupt normal driving (stopped, signal lost, asks first, blocked, low battery,
// listening). On a phone held sideways it becomes two thumb sticks; held upright, the Talk view.

import { h, icon, setIcon, fill, num, act, menu, closeMenu, clock, clockS, fixed, typing, toast } from '../ui.js';

// Gear speeds mirror GEARS in src/contracts.py (linear m/s at full deflection).
const GEAR_SPEED = { fine: 0.22, cruise: 0.25, boost: 1.4 };
const GEAR_NAMES = { fine: 'Fine', cruise: 'Cruise', boost: 'Boost' };
const RANGE_SCALE_M = 2;      // the range bar spans 0..2 m
const LOW_BATTERY = 20;       // percent, same as the shell's pill
const VOICE = {
  idle: { icon: 'microphone', word: 'Idle', cls: '' },
  listening: { icon: 'microphone', word: 'Listening', cls: '' },
  thinking: { icon: 'circle-notch', word: 'Thinking', cls: '', spin: true },
  speaking: { wave: true, word: 'Speaking', cls: 'ice' },
};
const STEP_ICON = {
  look: 'eye', see: 'eye', eyes: 'eye', recall: 'magnifying-glass', search: 'magnifying-glass', memory: 'magnifying-glass',
  move: 'arrow-up', drive: 'arrow-up', turn: 'arrow-clockwise', hear: 'microphone', plan: 'brain', think: 'brain',
  write: 'chat-circle-text', say: 'speaker-high', voice: 'speaker-high', tool: 'wrench', mission: 'path',
  remember: 'push-pin', check: 'shield-check', faces: 'user-focus', home: 'house-line',
};

let ctx, api, store, video, voice, input;
const el = {};
const turns = new Map();      // turn id -> {you, he, steps: Map(key -> row), said}
const pending = new Map();    // id from POST /api/say -> the line we already showed
let visible = false;
let overlaysOn = true;
let lastLine = '';
let lineTimer = 0;

// ── Building blocks ─────────────────────────────────────────────────────────
const wave = () => h('span.wave', { 'aria-hidden': 'true' }, h('i'), h('i'), h('i'), h('i'));
const glass = (tag, attrs, ...kids) => h(`${tag}.glass`, attrs, ...kids);

function buildStage() {
  el.canvas = h('canvas.camera', { 'aria-hidden': 'true' });
  el.overlay = h('div.overlay', { 'aria-hidden': 'true' });
  el.edge = h('div.wheel-edge', { 'aria-hidden': 'true', hidden: true });
  el.stopEdge = h('div.stop-edge', { 'aria-hidden': 'true', hidden: true });
  return h('div.stage', { role: 'img', 'aria-label': 'Camera, live' },
    el.canvas, el.overlay, h('div.shade', { 'aria-hidden': 'true' }), el.edge, el.stopEdge);
}

function buildModes() {
  const mk = (key, ic, label) => h('button', { type: 'button', 'aria-pressed': 'false', dataset: { mode: key } }, icon(ic), label);
  el.modeBtns = {
    you: mk('you', 'game-controller', 'You'),
    noir: mk('noir', 'detective', 'Noir'),
    follow: mk('follow', 'user-focus', 'Follow'),
    patrol: mk('patrol', 'path', 'Patrol'),
  };
  el.modeBtns.you.title = 'Take the wheel: ends Follow or Patrol';
  el.modeBtns.noir.setAttribute('aria-disabled', 'true');
  el.modeBtns.noir.title = 'Noir takes the wheel when you ask him to go somewhere';
  el.modeBtns.you.addEventListener('click', () => takeWheel());
  el.modeBtns.follow.addEventListener('click', (e) => toggleMission('follow', e.currentTarget));
  el.modeBtns.patrol.addEventListener('click', (e) => toggleMission('patrol', e.currentTarget));
  el.modes = glass('div.pill.modes', { role: 'group', 'aria-label': 'Who has the wheel' }, Object.values(el.modeBtns));
  return el.modes;
}

function buildTelemetry() {
  el.speed = h('span.num');
  el.heading = h('span.num');
  el.range = h('span.num');
  el.rangeFill = h('i');
  el.rangeStop = h('b');
  el.rangeWord = h('span.rword');
  el.rangePill = glass('span.pill.status.range', null, icon('ruler', 'sm'), h('span.lab', null, 'Ahead'), el.range,
    h('span.rangebar', { 'aria-hidden': 'true' }, el.rangeStop, el.rangeFill), el.rangeWord);
  el.telemetry = h('div.prow.telemetry', { 'aria-label': 'Motion' },
    glass('span.pill.status.t-speed', null, icon('speedometer', 'sm'), h('span.lab', null, 'Speed'), el.speed),
    glass('span.pill.status.t-heading', null, icon('compass', 'sm'), h('span.lab', null, 'Heading'), el.heading),
    el.rangePill);
  el.feed = glass('span.pill.status.feed', { 'aria-label': 'Camera feed' });
  el.sys = h('div.prow.sys', { 'aria-label': 'System status' });   // phone landscape: link + battery
  el.wheelPill = glass('span.pill.status.wheel');                   // phone landscape: who has the wheel
  return [el.telemetry, h('div.prow.feedrow', null, el.feed), el.sys, el.wheelPill];
}

function buildState() {
  el.chip = glass('span.pill.status.state', { hidden: true, role: 'status' });
  el.card = glass('div.card', { hidden: true });
  el.strip = glass('div.strip', { hidden: true });
  return [el.chip, el.card, el.strip];
}

function buildTalk() {
  el.vchip = h('span.chip.vstate', { role: 'status' });
  el.mute = h('button.ghost', { type: 'button', 'aria-label': 'Mute his voice', 'aria-pressed': 'false' }, icon('speaker-high'));
  el.mute.addEventListener('click', () => voice.setMuted(!voice.isMuted()));
  el.history = h('button.ghost', { type: 'button', 'aria-label': 'Earlier conversations', 'aria-haspopup': 'menu' }, icon('clock-counter-clockwise'));
  el.history.addEventListener('click', showHistory);

  el.nowIcon = icon('arrow-up', 'ice');
  el.nowLabel = h('b');
  el.nowNum = h('span.num');
  el.nowTrack = h('div.track.ice', { role: 'progressbar', 'aria-label': 'Progress', 'aria-valuemin': '0', 'aria-valuemax': '100' }, h('i'));
  el.nowNote = h('span');
  el.cancel = h('button.btn', { type: 'button' }, icon('x', 'sm'), 'Cancel');
  el.cancel.addEventListener('click', () => act(el.cancel, api.cancel));
  el.now = h('div.now', { hidden: true },
    h('div.now-top', null, el.nowIcon, el.nowLabel, h('span.sp'), el.nowNum),
    el.nowTrack,
    h('div.now-bot', null, el.nowNote, h('span.sp'), el.cancel));

  el.log = h('div.log', { role: 'log', 'aria-label': 'Conversation', 'aria-live': 'polite' });
  el.logEmpty = h('p.log-empty', null, 'Nothing said yet. Type below, or hold T and talk.');
  el.log.append(el.logEmpty);

  el.input = h('input', { placeholder: 'Say “Noir…” or type here', 'aria-label': 'Message Noir', maxlength: '500', autocomplete: 'off' });
  el.mic = h('button.round.mic', { type: 'button', 'aria-label': 'Hold to talk (T)', 'aria-pressed': 'false' }, icon('microphone'));
  el.halt = h('button.round.halt', { type: 'button', 'data-action': 'stop', 'aria-label': 'Stop the robot' }, icon('octagon'));
  const form = h('form.composer', { autocomplete: 'off' },
    h('label.field', null, icon('chat-circle-text', 'sm'), el.input), el.mic, el.halt);
  form.addEventListener('submit', (e) => { e.preventDefault(); sendTyped(); });
  holdToTalk(el.mic);

  el.talk = glass('aside.talk', { 'aria-label': 'Conversation with Noir' },
    h('div.talk-h', null, h('span.avatar', { 'aria-hidden': 'true' }, icon('detective', 'sm')), h('h2', null, 'Noir'), el.vchip,
      h('span.sp'), el.mute, el.history),
    el.now, el.log, form);
  return el.talk;
}

function buildDriveCluster() {
  el.pad = h('span.chip.plain');
  el.keys = {};
  const keyEl = (k) => (el.keys[k] = h('span.kbd', null, k));
  el.gearBtns = Object.fromEntries(Object.entries(GEAR_NAMES).map(([g, label]) => {
    const b = h('button', { type: 'button', 'aria-pressed': 'false' }, label);
    b.addEventListener('click', () => {
      if (!api.send({ type: 'gear', gear: g })) toast('Not connected to the app.', 'warn');
    });
    return [g, b];
  }));
  el.gearNote = h('p.gear-note');
  el.cluster = glass('section.drive', { 'aria-label': 'Manual drive' },
    h('div.drive-h', null, h('h2', null, 'Drive'), h('span.sp'), el.pad),
    h('div.keys-row', null,
      h('div.keys', { 'aria-hidden': 'true' }, ['Q', 'W', 'E', 'A', 'S', 'D'].map(keyEl)),
      h('div.legend', null,
        h('span', null, icon('arrows-out-cardinal', 'sm'), h('span.num', null, 'WASD'), ' move'),
        h('span', null, icon('arrow-clockwise', 'sm'), h('span.num', null, 'Q E'), ' turn'),
        h('span', null, icon('microphone', 'sm'), h('span.num', null, 'T'), ' talk'))),
    h('div.gears', { role: 'group', 'aria-label': 'Gear' }, Object.values(el.gearBtns)),
    el.gearNote);
  return el.cluster;
}

function buildSubtitle() {
  el.subWho = h('span.who');
  el.subLine = h('span.line');
  el.subNote = h('span.sub-note', null, 'Say “stop” any time.');
  el.subtitle = glass('div.subtitle', { 'aria-live': 'polite', hidden: true }, el.subWho, el.subLine, el.subNote);
  return el.subtitle;
}

// Phone held sideways: two thumb sticks, talk on the left, overlays on the right.
function buildSticks() {
  const stick = (name, label) => {
    const knob = h('span.knob');
    const s = glass('div.stick', { role: 'slider', 'aria-label': `${label} stick`, dataset: { stick: name } }, knob);
    wireStick(s, knob, name);
    return [s, h('span.label.stick-lbl', { dataset: { stick: name } }, label)];
  };
  el.micLand = h('button.round.mic-land', { type: 'button', 'aria-label': 'Hold to talk to Noir', 'aria-pressed': 'false' }, icon('microphone'));
  holdToTalk(el.micLand);
  el.overlayBtn = h('button.round.ovl', { type: 'button', 'aria-label': 'Show boxes on the picture', 'aria-pressed': 'true' }, icon('scan'));
  el.overlayBtn.addEventListener('click', () => {
    overlaysOn = !overlaysOn;
    el.overlayBtn.setAttribute('aria-pressed', String(overlaysOn));
    el.overlay.hidden = !overlaysOn;
  });
  return h('div.sticks', null, stick('move', 'Move'), stick('turn', 'Turn'), el.micLand, el.overlayBtn);
}

// ── Mount ───────────────────────────────────────────────────────────────────
export async function mount(root, c) {
  ctx = c;
  ({ api, store, video, voice, input } = c);
  root.append(buildStage(), buildModes(), ...buildTelemetry(), ...buildState(), buildTalk(), buildDriveCluster(),
    buildSubtitle(), buildSticks());

  video.attach(el.canvas, placeOverlay);
  new ResizeObserver(() => { video.redraw(); placeOverlay(); }).observe(el.canvas);

  // State from the store
  store.watch('motion', renderMotion, true);
  store.watch('sensors', renderSensors, true);
  store.watch('settings', () => { renderSensors(store.get('sensors')); renderGear(); }, true);
  store.watch('frame', renderFrame, true);
  store.watch('videoConn', () => renderFrame(store.get('frame')));
  store.watch('conn', (c) => { el.telemetry.classList.toggle('stale', c?.state !== 'open'); renderGear(); renderState(); }, true);
  store.watch('voice', renderVoice, true);
  store.watch('missions', renderModes, true);
  store.watch('faces', renderBoxes, true);
  store.watch('look', renderBoxes, true);
  store.watch('pad', renderPad, true);
  store.watch('keysHeld', renderKeys, true);
  store.watch('mic', renderMic, true);
  store.watch('ptt', renderMic);
  store.watch('muted', renderMute, true);
  store.watch('playing', () => renderVoice(store.get('voice')));
  store.watch('latchedAt', renderState);
  store.watch('link', renderSys);
  store.watch('rtt', renderSys, true);

  // The conversation: older turns first, then whatever streamed in before we were opened.
  const older = await api.turns(6);
  if (Array.isArray(older)) {
    for (const t of [...older].reverse()) {
      const turn = ensureTurn(t.id, t.text);
      if (t.say) setSaid(turn, t.say);
    }
  }
  for (const ev of ctx.recentTurnEvents()) onTurnEvent(ev);
  for (const t of ['turn.start', 'turn.step', 'turn.say', 'turn.end']) api.on(t, onTurnEvent);

  // T: hold to talk (Drive only, never while typing).
  addEventListener('keydown', (e) => {
    if (!visible || e.code !== 'KeyT' || e.repeat || typing() || e.metaKey || e.ctrlKey || e.altKey) return;
    e.preventDefault();
    voice.pttDown();
  });
  addEventListener('keyup', (e) => { if (e.code === 'KeyT') voice.pttUp(); });
  addEventListener('blur', () => voice.pttUp());

  ctx.wireRelease(root);
  setInterval(() => { if (visible) renderState(); }, 250);   // the "2.4 s old" counter
}

export function show() {
  visible = true;
  video.redraw();
  placeOverlay();
  scrollLog(true);
}
export function hide() {
  visible = false;
  voice.pttUp();
  for (const name of ['move', 'turn']) input.setStick(name, null);
}

// ── The picture and its boxes ───────────────────────────────────────────────
function placeOverlay() {
  if (!el.canvas) return;
  const r = video.coverRect(el.canvas.clientWidth, el.canvas.clientHeight);
  const top = el.canvas.offsetTop;
  Object.assign(el.overlay.style, { left: `${r.x}px`, top: `${top + r.y}px`, width: `${r.w}px`, height: `${r.h}px` });
}

function box(b, cls, tag) {
  const x1 = Math.max(0, Math.min(1, b.x1)), y1 = Math.max(0, Math.min(1, b.y1));
  const x2 = Math.max(x1, Math.min(1, b.x2)), y2 = Math.max(y1, Math.min(1, b.y2));
  const d = h(`div.box.${cls}`, { style: { left: `${x1 * 100}%`, top: `${y1 * 100}%`, width: `${(x2 - x1) * 100}%`, height: `${(y2 - y1) * 100}%` } }, tag);
  if (cls === 'person') tag.classList.add(x1 < 0.25 ? 'right' : 'left');
  else tag.classList.add(y1 < 0.15 ? 'below' : 'above');
  return d;
}

function renderBoxes() {
  const kids = [];
  const faces = store.get('faces')?.faces || [];
  for (const f of faces) {
    if (!f.box) continue;
    const known = !!f.name;
    kids.push(box(f.box, 'person', h('span.tagline.glass', null, icon('user', 'sm'), known ? f.name : 'Stranger',
      known ? h('span.dim', null, 'known') : null, f.score != null ? h('span.num', null, fixed(f.score, 2)) : null)));
  }
  for (const b of store.get('look')?.boxes || []) {
    if (b.kind === 'person') {
      // A face already marks this person; don't draw them twice.
      if (faces.some((f) => f.box && overlap(f.box, b))) continue;
      kids.push(box(b, 'person', h('span.tagline.glass', null, icon('user', 'sm'), b.label || 'Person')));
    } else {
      kids.push(box(b, 'target', h('span.tagline.on', null, icon('target', 'sm'), b.label || 'Thing')));
    }
  }
  fill(el.overlay, kids);
}
const overlap = (a, b) => Math.max(0, Math.min(a.x2, b.x2) - Math.max(a.x1, b.x1)) * Math.max(0, Math.min(a.y2, b.y2) - Math.max(a.y1, b.y1)) > 0;

function renderFrame(f) {
  // With no picture, the state card ("No picture yet" / "Last frame is 2.4 s old") says so.
  const ok = !!f?.ok;
  el.canvas.classList.toggle('stale', !ok && !!f?.ts);
  el.overlay.classList.toggle('gone', !ok);
  if (ok) {
    el.feed.classList.remove('bad');
    fill(el.feed, h('span.live-dot', { 'aria-hidden': 'true' }), h('b', null, 'Live'), num(Math.round(f.fps), 'fps'),
      h('span.dim', null, '·'), h('span.lab', null, 'age'), num(Math.round(f.age * 1000), 'ms'));
  } else {
    el.feed.classList.add('bad');
    fill(el.feed, icon('wifi-slash', 'sm'), h('b', null, 'No picture'),
      f?.age != null ? num(f.age < 60 ? f.age.toFixed(1) : '60+', 's') : null);
  }
  renderGear();
  renderState();
}

// ── Motion: wheel, action, range, modes ────────────────────────────────────
function renderMotion(m) {
  m = m || {};
  const acting = m.wheel === 'noir' || m.wheel === 'mission';
  el.edge.hidden = !(acting || m.asking);
  el.stopEdge.hidden = !m.latched;
  renderModes();
  renderNow(m.action);
  renderSensors(store.get('sensors'));
  renderGear();
  renderKeys(store.get('keysHeld'));
  renderState();
}

function runningMission() {
  const running = store.get('missions')?.running || [];
  return running[0]?.name || null;
}

function renderModes() {
  const m = store.get('motion') || {};
  const running = store.get('missions')?.running || [];
  const names = running.map((r) => r.name);
  let on = 'you';
  if (m.wheel === 'noir') on = 'noir';
  else if (m.wheel === 'mission' || names.length) on = names.includes('follow') ? 'follow' : names.includes('patrol') ? 'patrol' : 'noir';
  for (const [k, b] of Object.entries(el.modeBtns)) b.setAttribute('aria-pressed', String(k === on));
  el.modeBtns.follow.title = names.includes('follow') ? 'Stop following' : 'Start following';
  el.modeBtns.patrol.title = names.includes('patrol') ? 'Stop the patrol' : 'Start a patrol';
  const who = { you: ['game-controller', 'You have the wheel'], noir: ['detective', 'Noir has the wheel'],
    follow: ['user-focus', 'Following'], patrol: ['path', 'On patrol'] }[on];
  fill(el.wheelPill, icon(who[0], 'sm'), h('b', null, who[1]));
  el.wheelPill.classList.toggle('acting', on !== 'you');
}

async function missionDefaults(name) {
  let ms = store.get('missions');
  if (!ms?.available) {
    const res = await api.missions();
    if (res.ok === false) return { why: res.why };
    store.set('missions', res);
    ms = res;
  }
  const m = (ms.available || []).find((a) => a.name === name);
  if (!m) return { why: name === 'follow' ? 'Follow isn’t available right now.' : 'Patrol isn’t available right now.' };
  const params = { ...(m.params || {}) };
  if (name === 'patrol' && !params.route && ms.routes?.length) params.route = ms.routes[0].name;
  if (name === 'patrol' && !params.route) return { why: 'No routes saved on the robot yet. Record one in Missions.' };
  return { params };
}

async function toggleMission(name, btn) {
  const running = (store.get('missions')?.running || []).some((r) => r.name === name);
  if (running) { await act(btn, () => api.stopMission(name)); return; }
  const d = await missionDefaults(name);
  if (d.why) { toast(d.why, 'warn'); return; }
  await act(btn, () => api.startMission(name, d.params));
}

async function takeWheel() {
  const name = runningMission();
  if (name === 'follow' || name === 'patrol') await act(el.modeBtns.you, () => api.stopMission(name));
}

function renderNow(a) {
  el.now.hidden = !a;
  if (!a) return;
  const unit = a.unit === 'deg' ? '°' : ' m';
  const digits = a.unit === 'deg' ? 0 : 2;
  setIcon(el.nowIcon, a.unit === 'deg' ? 'arrow-clockwise' : /home|dock/i.test(a.label || '') ? 'house-line' : 'arrow-up');
  el.nowLabel.textContent = a.label || 'Moving';
  el.nowNum.textContent = a.asked ? `${fixed(a.done, digits)} / ${fixed(a.asked, digits)}${unit === '°' ? '°' : ''}` : '';
  const p = Math.max(0, Math.min(1, a.progress ?? (a.asked ? a.done / a.asked : 0)));
  el.nowTrack.style.setProperty('--v', p);
  el.nowTrack.setAttribute('aria-valuenow', String(Math.round(p * 100)));
  el.nowTrack.setAttribute('aria-label', `${a.label || 'Move'} progress`);
  el.nowNote.textContent = a.source === 'you' ? 'Let go to stop' : 'Any key takes the wheel back';
}

function renderSensors(s) {
  const m = store.get('motion') || {};
  const settings = store.get('settings') || {};
  if (!s) {
    for (const k of ['speed', 'heading', 'range']) fill(el[k], '–');
    el.rangeWord.textContent = '';
    return;
  }
  fill(el.speed, fixed(s.speed, 2), h('small', null, 'm/s'));
  fill(el.heading, s.odom_ok ? `${Math.round(((s.heading_deg % 360) + 360) % 360)}°` : '–');
  const range = s.range_m ?? m.range_m;
  const stopAt = settings.stop_distance;
  el.rangeStop.style.width = stopAt != null ? `${Math.min(100, (stopAt / RANGE_SCALE_M) * 100)}%` : '0';
  if (range == null) {
    fill(el.range, '–');
    el.rangeFill.style.width = '0';
    fill(el.rangeWord, h('span.dim', null, 'no reading'));
  } else {
    fill(el.range, fixed(range, 2), h('small', null, 'm'));
    el.rangeFill.style.width = `${Math.min(100, (range / RANGE_SCALE_M) * 100)}%`;
    fill(el.rangeWord, m.blocked ? icon('warning', 'sm') : icon('check-circle', 'sm'), h('b', null, m.blocked ? 'Blocked' : 'Clear'));
  }
  el.rangePill.classList.toggle('bad', !!m.blocked);
  el.rangePill.setAttribute('aria-label', range == null ? 'Ahead: no reading' :
    `Ahead ${fixed(range, 2)} m${stopAt != null ? `, stops at ${fixed(stopAt, 2)} m` : ''}, ${m.blocked ? 'blocked' : 'clear'}`);
  renderSys();
  renderState();
}

function renderSys() {
  const rtt = store.get('rtt');
  const s = store.get('sensors');
  fill(el.sys,
    glass('span.pill.status', { 'aria-label': rtt != null ? `Link ${Math.round(rtt)} ms` : 'Link connecting' },
      icon(rtt != null ? 'wifi-high' : 'wifi-slash', 'sm'), rtt != null ? num(Math.round(rtt), 'ms') : 'Link'),
    s?.battery_pct != null ? glass(`span.pill.status${s.battery_pct <= LOW_BATTERY && !s.charging ? '.warn' : ''}`,
      { 'aria-label': `Battery ${Math.round(s.battery_pct)}%` },
      icon(s.charging ? 'battery-charging' : s.battery_pct <= LOW_BATTERY ? 'battery-low' : 'battery-high', 'sm'),
      h('span.num', null, `${Math.round(s.battery_pct)}%`)) : null);
}

// ── Driving ────────────────────────────────────────────────────────────────
function renderGear() {
  const m = store.get('motion') || {};
  const gear = m.gear || 'cruise';
  for (const [g, b] of Object.entries(el.gearBtns)) b.setAttribute('aria-pressed', String(g === gear));
  const why = input.blockedReason();
  const top = store.get('settings')?.top_speed;
  const speed = top != null ? Math.min(GEAR_SPEED[gear], top) : GEAR_SPEED[gear];
  el.gearNote.classList.toggle('warn', !!why);
  if (why === 'picture') fill(el.gearNote, 'Driving is paused until the picture is back.');
  else if (why === 'stopped') fill(el.gearNote, 'Stopped. Hold to release first.');
  else if (why === 'offline') fill(el.gearNote, 'Not connected to the app.');
  else fill(el.gearNote, 'Up to ', h('span.num', null, `${fixed(speed, 2)} m/s`), ' · let go to stop');
}

function renderKeys(held) {
  const codes = held || new Set();
  const blocked = !!store.get('motion')?.blocked;
  const map = { Q: 'KeyQ', W: 'KeyW', E: 'KeyE', A: 'KeyA', S: 'KeyS', D: 'KeyD' };
  for (const [k, kbd] of Object.entries(el.keys)) {
    kbd.classList.toggle('on', codes.has(map[k]));
    kbd.classList.toggle('off', k === 'W' && blocked);
  }
}

function renderPad(name) {
  fill(el.pad, icon(name ? 'game-controller' : 'keyboard', 'sm'), name || 'Keyboard', name ? h('span.dim', null, 'connected') : null);
}

const STICK_R = 50;   // px of knob travel for full deflection
function wireStick(stick, knob, name) {
  let id = null, cx = 0, cy = 0;
  const set = (dx, dy) => {
    const d = Math.hypot(dx, dy);
    if (d > STICK_R) { dx *= STICK_R / d; dy *= STICK_R / d; }
    knob.style.translate = `calc(-50% + ${dx}px) calc(-50% + ${dy}px)`;
    const x = dx / STICK_R, y = dy / STICK_R;
    input.setStick(name, name === 'move' ? { forward: -y, right: x } : { turn_left: -x });
  };
  const end = () => {
    if (id == null) return;
    id = null;
    knob.style.translate = '';
    input.setStick(name, null);
  };
  stick.addEventListener('pointerdown', (e) => {
    if (id != null) return;
    e.preventDefault();
    id = e.pointerId;
    stick.setPointerCapture(e.pointerId);
    const r = stick.getBoundingClientRect();
    cx = r.left + r.width / 2;
    cy = r.top + r.height / 2;
    set(e.clientX - cx, name === 'turn' ? 0 : e.clientY - cy);
  });
  stick.addEventListener('pointermove', (e) => {
    if (e.pointerId !== id) return;
    set(e.clientX - cx, name === 'turn' ? 0 : e.clientY - cy);
  });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) {
    stick.addEventListener(ev, (e) => { if (e.pointerId === id) end(); });
  }
}

// ── Talking ────────────────────────────────────────────────────────────────
function holdToTalk(btn) {
  btn.addEventListener('pointerdown', (e) => {
    e.preventDefault();
    btn.setPointerCapture?.(e.pointerId);
    voice.pttDown();
  });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture']) btn.addEventListener(ev, () => voice.pttUp());
  btn.addEventListener('keydown', (e) => { if ((e.key === 'Enter') && !e.repeat) { e.preventDefault(); voice.pttDown(); } });
  btn.addEventListener('keyup', (e) => { if (e.key === 'Enter') voice.pttUp(); });
  btn.addEventListener('contextmenu', (e) => e.preventDefault());
}

let micBlockedShown = false;
function renderMic() {
  const mic = store.get('mic') || { state: 'off' };
  const held = !!store.get('ptt');
  for (const b of [el.mic, el.micLand]) {
    b.setAttribute('aria-pressed', String(held && mic.state === 'on'));
    setIcon(b.querySelector('svg'), mic.state === 'blocked' ? 'microphone-slash' : 'microphone');
    b.classList.toggle('blocked', mic.state === 'blocked');
  }
  if (mic.state === 'blocked' && !micBlockedShown) {
    micBlockedShown = true;
    const message = window.isSecureContext === false
      ? 'Open the Cockpit over HTTPS to use the microphone on this device.'
      : 'Microphone blocked. Allow it in the browser to talk to Noir.';
    toast(message, 'warn');
  }
  if (mic.state !== 'blocked') micBlockedShown = false;
}

function renderMute(muted) {
  el.mute.setAttribute('aria-pressed', String(!!muted));
  el.mute.setAttribute('aria-label', muted ? 'Unmute his voice' : 'Mute his voice');
  setIcon(el.mute.querySelector('svg'), muted ? 'speaker-slash' : 'speaker-high');
}

function renderVoice(v) {
  const state = v?.state || 'idle';
  const s = VOICE[state] || VOICE.idle;
  const model = store.get('model');
  if (state === 'idle' && model && model.ready === false) {
    el.vchip.className = 'chip vstate warn';
    fill(el.vchip, icon('circle-notch', 'spin'), 'Warming up');
  } else {
    el.vchip.className = `chip vstate ${s.cls}`;
    fill(el.vchip, s.wave ? wave() : icon(s.icon, s.spin ? 'spin' : ''), s.word);
  }
  renderSubtitle();
  renderState();
}

function renderSubtitle() {
  const v = store.get('voice') || {};
  if (v.state === 'listening') {
    el.subtitle.hidden = false;
    el.subtitle.classList.add('heard');
    fill(el.subWho, icon('microphone', 'sm'), 'You · listening');
    fill(el.subLine, v.heard || '…', h('span.caret', { 'aria-hidden': 'true' }));
    return;
  }
  el.subtitle.classList.remove('heard');
  if (!lastLine) { el.subtitle.hidden = true; return; }
  el.subtitle.hidden = false;
  const speaking = v.state === 'speaking' || store.get('playing');
  fill(el.subWho, speaking ? wave() : null, speaking ? 'Noir · speaking' : v.state === 'thinking' ? 'Noir · thinking' : 'Noir');
  fill(el.subLine, `“${lastLine}”`);
}

function setLine(text) {
  lastLine = text;
  clearTimeout(lineTimer);
  // His line stays up while he speaks and a little after, then the picture is clear again.
  lineTimer = setTimeout(function fade() {
    const v = store.get('voice')?.state;
    if (v === 'speaking' || store.get('playing')) { lineTimer = setTimeout(fade, 2000); return; }
    lastLine = '';
    renderSubtitle();
  }, 12000);
  renderSubtitle();
}

async function sendTyped() {
  const text = el.input.value.trim();
  if (!text) return;
  el.input.value = '';
  voice.ensureContext();
  voice.cutOff();
  const line = h('div.you.pending', null, text);
  addToLog(line);
  const res = await api.say(text);
  if (res.ok === false) {
    line.classList.add('failed');
    line.title = res.why;
    toast(res.why, 'warn');
    if (!el.input.value) el.input.value = text;
    return;
  }
  line.classList.remove('pending');
  if (res.id != null) {
    const t = turns.get(String(res.id));
    if (!t) { pending.set(String(res.id), line); return; }
    // Its turn.start beat the reply here: keep one copy of the line, at the top of the turn.
    if (t.you && t.you !== line) line.remove();
    else if (!t.you) { t.you = line; line.dataset.turn = String(res.id); t.he.before(line); }
  }
}

function addToLog(node) {
  el.logEmpty.remove();
  const near = el.log.scrollHeight - el.log.scrollTop - el.log.clientHeight < 60;
  el.log.append(node);
  // Keep the log to a few dozen turns.
  while (el.log.children.length > 80) el.log.firstElementChild.remove();
  if (near) scrollLog(true);
}
function scrollLog(force) { if (force) el.log.scrollTop = el.log.scrollHeight; }

function ensureTurn(id, text) {
  id = String(id);
  if (turns.has(id)) return turns.get(id);
  let you = pending.get(id) || null;
  pending.delete(id);
  if (!you && text) {
    // A typed line we showed before its id came back: adopt it rather than show it twice.
    you = [...el.log.querySelectorAll('.you.pending, .you:not([data-turn])')].find((n) => !n.dataset.turn && n.textContent === text) || null;
  }
  if (!you && text) { you = h('div.you', null, text); addToLog(you); }
  if (you) { you.dataset.turn = id; you.classList.remove('pending'); }
  const he = h('div.he', { dataset: { turn: id } });
  addToLog(he);
  const t = { you, he, steps: new Map(), said: null };
  turns.set(id, t);
  if (turns.size > 40) turns.delete(turns.keys().next().value);
  return t;
}

function setSaid(t, text) {
  if (!t.said) { t.said = h('p.said'); t.he.append(t.said); }
  t.said.textContent = `“${text}”`;
  scrollLog(el.log.scrollHeight - el.log.scrollTop - el.log.clientHeight < 120);
}

function stepRow(step) {
  const status = step.status || 'run';
  const ic = status === 'run' ? icon('circle-notch', 'spin') : status === 'fail' ? icon('x-circle') : icon(STEP_ICON[step.kind] || 'check-circle');
  const right = step.detail || (step.ms != null && status !== 'run' ? `${Math.round(step.ms)} ms` : '');
  return h(`div.step.${status}`, null, ic, h('span', null, step.label || step.kind || 'Working', status === 'fail' ? ' · failed' : ''),
    right ? h('span.num', null, right) : null);
}

function onTurnEvent(ev) {
  if (ev.id == null) return;
  if (ev.type === 'turn.start') {
    ensureTurn(ev.id, ev.text);
  } else if (ev.type === 'turn.step' && ev.step) {
    const t = ensureTurn(ev.id);
    const key = ev.step.key ?? `${t.steps.size}`;
    const row = stepRow(ev.step);
    const old = t.steps.get(key);
    if (old) old.replaceWith(row);
    else if (t.said) t.he.insertBefore(row, t.said);
    else t.he.append(row);
    t.steps.set(key, row);
    scrollLog(el.log.scrollHeight - el.log.scrollTop - el.log.clientHeight < 120);
  } else if (ev.type === 'turn.say') {
    const t = ensureTurn(ev.id);
    if (ev.text) { setSaid(t, ev.text); setLine(ev.text); }
  } else if (ev.type === 'turn.end') {
    const t = turns.get(String(ev.id));
    // A step still marked running when the turn ends didn't report back: show it as done.
    for (const [k, row] of t?.steps || []) {
      if (row.classList.contains('run')) {
        const nr = stepRow({ label: row.querySelector('span')?.textContent, status: 'done', kind: '' });
        row.replaceWith(nr);
        t.steps.set(k, nr);
      }
    }
  }
}

async function showHistory() {
  const res = await api.turns(20);
  const list = Array.isArray(res) ? res : [];
  const body = h('div.hist', null,
    h('div.menu-h.label', null, 'Earlier conversations'),
    res.ok === false ? h('p.hist-none', null, res.why) : list.length === 0 ? h('p.hist-none', null, 'Nothing yet.') :
      list.map((t) => h('div.hist-row', null,
        h('span.num.dim', null, clock(t.ts)),
        h('span.hist-t', null, h('b', null, t.text || ''), t.say ? h('small', null, `“${t.say}”`) : null))),
    h('button', { type: 'button', onclick: async () => {
      closeMenu();
      const r = await act(null, api.resetTurns, 'He forgot the conversation.');
      if (r) { turns.clear(); fill(el.log, el.logEmpty); }
    } }, icon('trash', 'sm'), 'Forget the conversation'));
  menu(el.history, body);
}

// ── States that interrupt normal driving ───────────────────────────────────
function state() {
  const m = store.get('motion') || {};
  const f = store.get('frame');
  const s = store.get('sensors') || {};
  const v = store.get('voice') || {};
  if (m.latched) return 'stopped';
  if (!f?.ok) return 'nopic';
  if (m.asking) return 'asking';
  if (m.blocked) return 'blocked';
  if (s.battery_pct != null && s.battery_pct <= LOW_BATTERY && !s.charging) return 'battery';
  if (v.state === 'listening') return 'listening';
  return '';
}

let shown = '';
let shownKey = '';
function renderState() {
  if (!el.chip) return;
  const st = state();
  const m = store.get('motion') || {};
  const f = store.get('frame') || {};
  const s = store.get('sensors') || {};
  // Rebuild only when something visible changed (this runs four times a second).
  const key = JSON.stringify([st, st === 'nopic' ? Math.round((f.age || 0) * 10) : 0, store.get('latchedAt'),
    m.asking?.id, m.asking?.text, st === 'blocked' ? s.range_m : 0, st === 'battery' ? [Math.round(s.battery_pct), m.action?.progress] : 0,
    store.get('videoConn')?.state]);
  if (key === shownKey) return;
  shownKey = key;
  const was = shown;
  shown = st;
  document.body.classList.toggle('drive-stopped', st === 'stopped');
  el.chip.hidden = !st;
  el.card.hidden = !st || st === 'listening';
  el.strip.hidden = !['stopped', 'nopic'].includes(st);
  el.chip.className = 'glass pill status state';
  if (!st) return;
  const chip = (cls, ic, ...words) => { if (cls) el.chip.classList.add(cls); fill(el.chip, icon(ic, 'sm'), ...words); };
  const card = (...kids) => { el.card.className = 'glass card'; fill(el.card, ...kids); };

  if (st === 'stopped') {
    chip('bad', 'octagon', 'Stopped');
    const at = store.get('latchedAt');
    card(h('b', null, icon('lock-simple', 'red'), 'Wheels locked.'),
      h('p.small', null, at ? ['Stop was pressed at ', h('span.num', null, clockS(at)), '.'] : 'Stop is on.'),
      h('div.port-only', null, releaseBtn()));
    fill(el.strip, releaseBtn(), h('p.small', null, 'Nothing drives until you release it, including Noir.'));
    ctx.wireRelease(el.card);
    ctx.wireRelease(el.strip);
  } else if (st === 'nopic') {
    const vc = store.get('videoConn');
    const age = f.age;
    chip('bad', 'wifi-slash', 'No picture', age != null ? [' · ', h('span.num', null, age < 60 ? age.toFixed(1) : '60+'), ' s'] : null);
    card(h('b', null, age != null ? ['Last frame is ', h('span.num', null, age < 60 ? age.toFixed(1) : 'over 60'), ' s old.'] : 'No picture yet.'),
      h('p.small.withicon', null, icon('circle-notch', 'sm spin'), vc?.state === 'open' ? 'Driving is paused. Waiting for frames…' : 'Driving is paused. Trying again…'));
    fill(el.strip, icon('game-controller', 'sm dim'), h('p.small', null, 'Sticks and keys are off until the picture is back.'));
  } else if (st === 'asking') {
    chip('ice', 'detective', 'Waiting for you');
    el.card.className = 'glass card ask';
    const allow = h('button.btn.primary', { type: 'button' }, 'Allow once');
    const always = h('button.btn', { type: 'button' }, 'Always here');
    const no = h('button.btn.quiet', { type: 'button' }, 'No');
    const reply = (btn, ok, alw) => act(btn, () => api.answer(m.asking.id, ok, alw));
    allow.addEventListener('click', () => reply(allow, true, false));
    always.addEventListener('click', () => reply(always, true, true));
    no.addEventListener('click', () => reply(no, false, false));
    fill(el.card, h('span.label.ice', { id: 'ask-h' }, 'Noir wants to move'), h('p', null, m.asking.text || 'He wants to drive somewhere.'),
      h('div.btns', null, allow, always, no));
    el.card.setAttribute('role', 'dialog');
    el.card.setAttribute('aria-labelledby', 'ask-h');
    if (was !== 'asking' && visible && !typing()) allow.focus({ preventScroll: true });
    return;
  } else if (st === 'blocked') {
    chip('bad', 'warning', 'Blocked');
    card(h('b', null, s.range_m != null ? ['Something is ', h('span.num', null, fixed(s.range_m, 2)), ' m ahead.'] : 'Something is too close.'),
      h('p.small', null, 'Forward is locked. You can still reverse or turn.'));
  } else if (st === 'battery') {
    chip('warn', 'battery-low', h('span.num', null, `${Math.round(s.battery_pct)}%`), ' · battery low');
    if (m.action) {
      const tr = h('div.track.warn', { role: 'progressbar', 'aria-label': m.action.label || 'Progress', 'aria-valuemin': '0', 'aria-valuemax': '100',
        'aria-valuenow': String(Math.round((m.action.progress || 0) * 100)) }, h('i'));
      tr.style.setProperty('--v', m.action.progress || 0);
      card(h('b', null, icon('house-line', 'warn'), m.action.label || 'Moving.'), tr);
    } else {
      const home = h('button.btn', { type: 'button' }, icon('house-line', 'sm'), 'Return to dock');
      home.addEventListener('click', () => act(home, api.home));
      card(h('b', null, icon('battery-low', 'warn'), 'Battery low.'),
        h('p.small', null, s.battery_left_s != null ? `About ${Math.round(s.battery_left_s / 60)} min left. Send him to the dock soon.` : 'Send him to the dock soon.'),
        h('div.btns', null, home));
    }
  } else if (st === 'listening') {
    chip('', 'microphone', 'Listening');
  }
  el.card.removeAttribute('role');
}

function releaseBtn() {
  return h('button.btn.hold', { type: 'button', 'data-action': 'release' }, icon('lock-simple', 'sm'), 'Hold to release');
}
