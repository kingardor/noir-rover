// Setup: what he needs before he moves (this computer, then the robot link in the order it is
// built up), the safety limits, and pairing a phone. Replaces the old command-line doctor.
// Every check is an icon plus a word: Ready, Attention, Waiting.

import { h, icon, fill, num, empty, act, clock, fixed, plural } from '../ui.js';

const LET_GO_S = 0.4;   // HOLD_S in src/contracts.py: fixed, shorter made driving jerky
const STATES = {
  ready: { icon: 'check-circle', word: 'Ready', cls: '' },
  attention: { icon: 'warning', word: 'Attention', cls: 'attn' },
  waiting: { icon: 'circle-notch', word: 'Waiting', cls: 'wait' },
};
const AGENCY = [['never', 'Never'], ['ask', 'Ask first'], ['limits', 'Within limits']];

let ctx, root;
let els = {};
let data = null;
let checkedAt = null;
let timer = 0;
let offSetup = null;
let turnAsk = false;          // after "turn_check": ask which way he went
let pairing = null;           // {code, address, expires}
let devices = [];
let pairTimer = 0;

export async function mount(el, c) {
  ctx = c;
  root = el;
  els.pc = h('section.panel', { 'aria-labelledby': 'su-pc-h' });
  els.link = h('section.panel', { 'aria-labelledby': 'su-link-h' });
  els.limits = h('section.panel.limits', { 'aria-labelledby': 'su-limits-h' });
  els.pair = h('section.panel', { 'aria-labelledby': 'su-pair-h' });
  fill(root, h('h1.sr', null, 'Setup'),
    h('div.left', null, els.pc, els.link),
    h('div.right', null, els.limits, els.pair));
  ctx.store.watch('settings', () => renderLimits());
  ctx.store.watch('robot', () => { renderSub(); if (data) renderLink(); });
  ctx.store.watch('link', () => renderSub());
  renderLimits();
  renderPair();
}

export async function show() {
  load();
  loadDevices();
  clearInterval(timer);
  timer = setInterval(load, 3000);
  offSetup?.();
  offSetup = ctx.api.on('setup', (ev) => {
    if (ev.checks && typeof ev.checks === 'object' && !Array.isArray(ev.checks)) { data = { ...(data || {}), ...ev.checks }; checkedAt = Date.now() / 1000; render(); }
    else load();
  });
}

export function hide() {
  clearInterval(timer);
  offSetup?.();
  offSetup = null;
}

async function load() {
  const res = await ctx.api.setup();
  if (res.ok === false) {
    if (!data) {
      fill(els.pc, head('su-pc-h', 'This computer'), empty('plug', 'Can’t check right now', res.why, 'fill'));
      fill(els.link, head('su-link-h', 'Robot link'), empty(null, null, 'The checks show up once the app answers.', 'fill'));
    }
    return;
  }
  data = res;
  checkedAt = Date.now() / 1000;
  render();
}

function render() {
  if (!data) return;
  renderPc();
  renderLink();
  renderSub();
}

function renderSub() {
  const robot = ctx.store.get('robot');
  const link = ctx.store.get('link');
  if (!robot) { ctx.setSub('setup', ''); return; }
  if (robot === 'sim') ctx.setSub('setup', 'Running in the simulator');
  else ctx.setSub('setup', link?.connected === false ? 'The robot isn’t answering' : 'Connected to the robot');
}

function head(id, title, ...extra) {
  return h('div.panel-h', null, h('h2.h3', { id }, title), ...extra);
}

function summary(list) {
  const n = list.length;
  const ready = list.filter((c) => c.state === 'ready').length;
  if (!n) return null;
  if (list.some((c) => c.state === 'attention')) return h('span.chip.warn', null, icon('warning'), 'Needs attention');
  if (ready === n) return h('span.chip', null, icon('check-circle'), `${ready} of ${n} ready`);
  return h('span.chip', null, icon('circle-notch'), `${ready} of ${n} ready`);
}

function renderPc() {
  const list = data.computer || [];
  fill(els.pc,
    head('su-pc-h', 'This computer', summary(list), h('span.sp'),
      checkedAt ? h('span.meta', null, 'checked ', h('span.num', null, clock(checkedAt))) : null,
      h('button.btn.sm.quiet', { type: 'button', onclick: (e) => act(e.currentTarget, async () => { const r = await ctx.api.setupAction('retry'); await load(); return r; }) },
        icon('arrows-clockwise', 'sm'), 'Check again')),
    list.length ? h('ul.checks', null, list.map(row)) : empty(null, null, 'No checks reported for this computer.'));
}

function renderLink() {
  if (!data) return;
  const list = data.robot || [];
  const robot = ctx.store.get('robot');
  const attn = list.some((c) => c.state === 'attention');
  const chip = !list.length ? null
    : data.ready || list.every((c) => c.state === 'ready') ? h('span.chip', null, icon('check-circle'), 'Connected')
      : attn ? h('span.chip.warn', null, icon('warning'), 'Not connected')
        : h('span.chip', null, icon('circle-notch'), 'Connecting');
  const foot = robot === 'sim'
    ? h('div.foot', null, icon('cube'),
      h('p', null, data.ready ? 'You’re in the simulator, so nothing real will move.' : 'Until then you are driving the simulator, so nothing real will move.'),
      h('a.btn.primary', { href: '#/drive' }, icon('steering-wheel'), 'Drive the simulator'))
    : data.ready ? h('div.foot', null, icon('robot'), h('p', null, 'Everything is ready.'),
      h('a.btn.primary', { href: '#/drive' }, icon('steering-wheel'), 'Drive'))
      : null;
  fill(els.link,
    head('su-link-h', 'Robot link', chip, h('span.sp'), h('span.meta', null, robot === 'sim' ? 'no robot needed' : 'through the bridge, over ROS')),
    list.length ? h('ol.checks.fill', null, list.map(row)) : empty(null, null, 'No robot checks reported.', 'fill'),
    foot);
}

function row(c) {
  const st = STATES[c.state] || STATES.waiting;
  const end = h('div.end');
  if (c.reading) end.append(h('span.num', null, String(c.reading)));
  for (const a of c.actions || []) {
    end.append(h('button.btn.sm', {
      type: 'button',
      onclick: (e) => runAction(e.currentTarget, a),
    }, icon(a.id === 'speaker_test' ? 'speaker-high' : a.id === 'turn_check' ? 'arrow-counter-clockwise' : 'arrows-clockwise', 'sm'), a.label || a.id));
  }
  const asking = turnAsk && (c.actions || []).some((a) => a.id === 'turn_check');
  return h(`li.check${st.cls ? `.${st.cls}` : ''}`, null,
    icon(st.icon, c.state === 'waiting' ? '' : ''),
    h('div.t', null,
      h('b', null, c.title || c.key, h('span.st', null, st.word)),
      c.detail ? h('small', { title: c.detail }, c.detail) : null,
      asking ? h('div.ask', { role: 'group', 'aria-label': 'Which way did he turn?' },
        h('span', null, 'Which way did he turn?'),
        h('button.btn.sm', { type: 'button', onclick: (e) => answerTurn(e.currentTarget, 'left') }, icon('arrow-counter-clockwise', 'sm'), 'Left'),
        h('button.btn.sm', { type: 'button', onclick: (e) => answerTurn(e.currentTarget, 'right') }, icon('arrow-clockwise', 'sm'), 'Right')) : null),
    end);
}

async function runAction(btn, a) {
  const res = await act(btn, () => ctx.api.setupAction(a.id));
  if (!res) return;
  if (a.id === 'turn_check') { turnAsk = true; render(); return; }
  if (a.id === 'speaker_test') ctx.toast('Playing a test sound.');
  load();
}

async function answerTurn(btn, went) {
  const res = await act(btn, () => ctx.api.setupAction('turn_answer', { went }), 'Thanks. Turning direction saved.');
  if (res) { turnAsk = false; load(); }
}

// ── Limits ──────────────────────────────────────────────────────────────────
async function save(partial) {
  const res = await ctx.api.saveSettings(partial);
  if (res.ok === false) { ctx.toast(res.why, 'warn'); renderLimits(true); return; }
  if (res && typeof res === 'object' && Object.keys(partial).every((k) => k in res)) ctx.store.set('settings', res);
  else ctx.store.patch('settings', partial);
}

function slider(id, label, value, min, max, step, unit, key, note) {
  const v = value == null ? null : Number(value);
  const frac = (x) => (x - min) / (max - min);
  const out = h('span.num.v', null, v == null ? '–' : fixed(v), h('small', null, unit));
  const input = h('input.range', {
    type: 'range', min: String(min), max: String(max), step: String(step), value: String(v ?? min),
    'aria-labelledby': id, 'aria-valuetext': v == null ? 'not set' : `${fixed(v)} ${unit}`, disabled: v == null,
    style: { '--v': v == null ? 0 : frac(v) },
    oninput: (e) => {
      const x = +e.target.value;
      e.target.style.setProperty('--v', frac(x));
      fill(out, fixed(x), h('small', null, unit));
    },
    onchange: (e) => save({ [key]: +e.target.value }),
  });
  return h('div.lim', null,
    h('div.lim-h.sl', null, h('b', { id }, label), input, out),
    h('p', null, note));
}

function renderLimits(force = false) {
  if (!els.limits) return;
  if (!force && els.limits.contains(document.activeElement) && document.activeElement.matches('input')) return;
  const s = ctx.store.get('settings');
  const hd = h('div.panel-h', null, h('h2.h3', { id: 'su-limits-h' }, 'Limits'), h('span.sp'),
    icon('shield-check', 'sm dim'), h('span.meta', null, 'apply to you and to Noir'));
  if (!s) { fill(els.limits, hd, empty('plug', 'Not connected', 'The limits show up once the app answers.', 'fill')); return; }
  fill(els.limits, hd, h('div.lims', null,
    slider('su-speed', 'Top speed', s.top_speed, 0.05, 1.4, 0.05, 'm/s', 'top_speed',
      ['The fastest he goes, whoever has the wheel. ', num('0.05'), ' to ', num('1.40'), ' m/s.']),
    slider('su-dist', 'Stop distance', s.stop_distance, 0.1, 0.6, 0.05, 'm', 'stop_distance',
      'He won’t drive forward into anything closer.'),
    h('div.lim', null,
      h('div.lim-h', null, h('b', null, 'Let go to stop'),
        h('span.lock', null, icon('lock-simple'), h('span.num', null, `${LET_GO_S} s`), h('span.sr', null, 'fixed'))),
      h('p', null, 'If commands stop arriving, the wheels stop. Fixed: shorter made driving jerky.')),
    h('div.lim', null,
      h('div.lim-h', null, h('b', { id: 'su-own' }, 'Noir may drive on his own')),
      h('div.seg', { role: 'group', 'aria-labelledby': 'su-own' }, AGENCY.map(([v, label]) => h('button', {
        type: 'button', 'aria-pressed': String(s.agency === v),
        onclick: () => { if (s.agency !== v) save({ agency: v }); },
      }, label)))),
    h('div.lim', null,
      h('div.lim-h', null, h('b', null, 'Stop works from'), h('span.sp'), h('span.dim.small', null, 'always on')),
      h('p.say', null, 'Space, Esc, the red button, or saying “stop”. Letting go of the keys or sticks stops him too.'))));
}

// ── Pair a phone ────────────────────────────────────────────────────────────
async function loadDevices() {
  const res = await ctx.api.pairDevices();
  devices = res.ok === false || !Array.isArray(res) ? [] : res;
  renderPair();
}

function renderPair() {
  if (!els.pair) return;
  const left = pairing ? Math.max(0, Math.round(pairing.expires - Date.now() / 1000)) : 0;
  if (pairing && left <= 0) { pairing = null; clearInterval(pairTimer); }
  const body = h('div.pair');
  if (pairing) {
    const code = String(pairing.code || '');
    const shown = code.length === 6 ? `${code.slice(0, 3)} ${code.slice(3)}` : code;
    body.append(h('p', null, 'On the same Wi-Fi, open this on your phone and type the code.'),
      h('div.pair-row', null,
        h('div.code.addr', null, icon('link-simple'), h('span', null, pairing.address || '')),
        h('div.otp', null, h('span.num', { 'aria-label': `Code ${code.split('').join(' ')}` }, shown),
          h('small', null, `valid for ${Math.floor(left / 60)}:${String(left % 60).padStart(2, '0')}`))));
  } else {
    body.append(h('div.pair-row', null,
      h('button.btn', { type: 'button', onclick: (e) => startPair(e.currentTarget) }, icon('link-simple', 'sm'), 'Show a pairing code'),
      h('small.hint', null, 'For a phone on the same Wi-Fi. The code works once.')));
  }
  body.append(h('div.paired', null,
    h('span.label', null, 'Paired'),
    icon('keyboard'), 'This computer ', h('span.dim', null, '· always'),
    devices.length ? null : [h('span.sp'), h('span.dim', null, 'No phones yet.')]));
  if (devices.length) {
    body.append(h('ul.devices', null, devices.map((d) => h('li', null, icon('broadcast', 'sm'),
      h('span.t', null, d.name || d.label || String(d.id)),
      d.last_seen ? h('span.dim', null, `seen ${clock(d.last_seen)}`) : null,
      h('button.btn.sm.quiet.danger', { type: 'button', 'aria-label': `Forget ${d.name || 'this phone'}`,
        onclick: (e) => act(e.currentTarget, () => ctx.api.forgetDevice(d.id)).then((r) => { if (r) loadDevices(); }) }, 'Forget')))));
  }
  fill(els.pair, h('div.panel-h', null, h('h2.h3', { id: 'su-pair-h' }, 'Pair a phone'), h('span.sp'),
    devices.length ? h('span.tag', null, plural(devices.length, 'phone')) : null), body);
}

async function startPair(btn) {
  const res = await act(btn, () => ctx.api.pairStart());
  if (!res) return;
  pairing = res;
  renderPair();
  clearInterval(pairTimer);
  pairTimer = setInterval(() => { renderPair(); if (!pairing) loadDevices(); }, 1000);
}
