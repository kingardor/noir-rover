// Lab: where a turn's time went (the waterfall from GET /api/turns/{id}), what the model said
// at each call and what the checks caught, what he saw, his eyes and sensors, the scorecard,
// and the settings that apply from his next turn.

import { h, icon, fill, num, empty, act, menu, when, fixed, setFrame } from '../ui.js';

let ctx, root;
let els = {};
let turns = [];
let turnId = null;
let rec = null;               // the full turn record
let callKey = null;
let labTimer = 0;
let visible = false;
const unwatch = [];

const pretty = (raw) => {
  if (raw == null || raw === '') return '';
  if (typeof raw !== 'string') return JSON.stringify(raw, null, 1);
  try { return JSON.stringify(JSON.parse(raw), null, 1); } catch { return raw; }
};
const quote = (t) => `“${t}”`;
const cap = (s) => (s ? s.charAt(0).toUpperCase() + s.slice(1) : '');

export async function mount(el, c) {
  ctx = c;
  root = el;
  ctx.setSub('lab', '');
  els.turnPanel = h('section.panel.wf-panel', { 'aria-labelledby': 'lab-turn-h' });
  els.calls = h('section.panel.calls-panel', { 'aria-labelledby': 'lab-calls-h' });
  els.saw = h('section.panel.saw-panel', { 'aria-labelledby': 'lab-saw-h' });
  els.eyes = h('div.eyes');
  els.sensors = h('div.sensors');
  els.score = h('div.score');
  els.settings = h('aside.panel.settings', { 'aria-labelledby': 'lab-settings-h' });
  fill(root, h('h1.sr', null, 'Lab'),
    h('div.left', null,
      els.turnPanel,
      h('div.mid', null, els.calls, els.saw),
      h('div.low', null,
        h('section.panel', { 'aria-labelledby': 'lab-eyes-h' }, h('div.panel-h', null, h('h2.h3', { id: 'lab-eyes-h' }, 'Eyes')), els.eyes),
        h('section.panel', { 'aria-labelledby': 'lab-sensors-h' }, h('div.panel-h', null, h('h2.h3', { id: 'lab-sensors-h' }, 'Sensors')), els.sensors),
        h('section.panel', { 'aria-labelledby': 'lab-score-h' }, h('div.panel-h', null, h('h2.h3', { id: 'lab-score-h' }, 'Scorecard'), h('span.sp'),
          h('button.btn.sm', { type: 'button', onclick: (e) => act(e.currentTarget, () => ctx.api.runEvals(), 'Evals started. Progress shows up here as it comes.') },
            icon('play', 'sm'), 'Run the evals')), els.score))),
    els.settings);
  unwatch.push(ctx.store.watch('settings', () => renderSettings()));
  unwatch.push(ctx.store.watch('robot', () => renderSettings()));
  unwatch.push(ctx.store.watch('model', (m) => ctx.setSub('lab', m?.name ? `${m.name} · one model for ears, eyes, brain and voice` : '')));
  ctx.setSub('lab', ctx.store.get('model')?.name ? `${ctx.store.get('model').name} · one model for ears, eyes, brain and voice` : '');
  unwatch.push(ctx.store.watch('layout', () => { if (rec) renderWaterfall(); }));
  unwatch.push(ctx.api.on('turn.end', () => { if (visible) loadTurns(); }));
  renderSettings();
}

export async function show() {
  visible = true;
  loadTurns();
  loadLab();
  clearInterval(labTimer);
  labTimer = setInterval(loadLab, 2000);
}

export function hide() { visible = false; clearInterval(labTimer); }

// ── Turns ───────────────────────────────────────────────────────────────────
async function loadTurns() {
  const res = await ctx.api.turns(20);
  if (res.ok === false) {
    turns = [];
    renderTurnEmpty('plug', 'Turns aren’t available', res.why);
    return;
  }
  const wasNewest = !turnId || turnId === turns[0]?.id;
  turns = Array.isArray(res) ? res : [];
  if (!turns.length) { turnId = null; rec = null; renderTurnEmpty('chat-circle-text', 'No turns yet', 'Talk to Noir and every answer lands here with its timings.'); return; }
  if (wasNewest || !turns.some((t) => t.id === turnId)) turnId = turns[0].id;
  await loadTurn(turnId);
}

async function loadTurn(id) {
  turnId = id;
  const res = await ctx.api.turn(id);
  if (id !== turnId) return;
  if (res.ok === false) { rec = null; renderTurnEmpty('warning', 'Couldn’t load that turn', res.why); return; }
  rec = res;
  const steps = rec.steps || [];
  pickCalls(steps);
  const calls = steps.filter(isCall);
  if (!calls.some((s) => s.key === callKey)) callKey = (calls.findLast?.((s) => s.raw) || calls[calls.length - 1])?.key ?? null;
  renderWaterfall();
  renderCalls();
  renderSaw();
}

// A model call is a step that spent tokens; if the record has no token counts, any step with raw output.
let isCall = (s) => s.tokens > 0;
function pickCalls(steps) {
  isCall = steps.some((s) => s.tokens > 0) ? (s) => s.tokens > 0 : (s) => s.raw != null && s.raw !== '';
}

function turnHeader(title) {
  const t = turns.find((x) => x.id === turnId);
  const pick = h('button.btn.sm.quiet', {
    type: 'button', 'aria-haspopup': 'menu', disabled: !turns.length,
    onclick: (e) => menu(e.currentTarget, turns.map((x) => ({
      value: x.id, checked: x.id === turnId, label: `${when(x.ts)} · ${x.text || '(no words)'}`,
    })), (v) => loadTurn(v), 'Turns'),
    'aria-label': 'Earlier turns',
  }, icon('clock-counter-clockwise', 'sm'), h('span.lbl', null, 'Earlier turns'), icon('caret-down', 'sm'));
  const isNewest = t && t.id === turns[0]?.id;
  return h('div.panel-h', null,
    h('h2.h3', { id: 'lab-turn-h' }, title || (t && !isNewest ? `Turn at ${when(t.ts)}` : 'Last turn')),
    t?.text ? h('span.q', null, quote(t.text)) : null,
    h('span.sp'),
    rec?.first_sound_ms != null ? h('span.meta', null, 'first sound at ', h('span.num.ice.big', null, `${fixed(rec.first_sound_ms / 1000)} s`)) : null,
    pick);
}

function renderTurnEmpty(ic, title, text) {
  fill(els.turnPanel, turnHeader(), empty(ic, title, text, 'fill'));
  fill(els.calls, h('div.panel-h', null, h('h2.h3', { id: 'lab-calls-h' }, 'Model calls')), empty(null, null, 'Pick a turn to see each call the model made.', 'fill'));
  fill(els.saw, h('div.panel-h', null, h('h2.h3', { id: 'lab-saw-h' }, 'What he saw')), empty(null, null, 'Nothing to show yet.', 'fill'));
}

function niceStep(total, most) {
  for (const s of [10, 20, 25, 50, 100, 200, 250, 500, 1000, 2000, 2500, 5000, 10000, 20000, 30000, 60000]) {
    if (total / s <= most) return s;
  }
  return Math.ceil(total / most / 60000) * 60000;
}
const axisText = (ms, last) => `${+(ms / 1000).toFixed(2)}${last ? ' s' : ''}`;

function renderWaterfall() {
  const steps = rec.steps || [];
  if (!steps.length) { fill(els.turnPanel, turnHeader(), empty(null, null, 'This turn has no steps recorded.', 'fill')); return; }
  const end = Math.max(rec.total_ms || 0, rec.first_sound_ms || 0, ...steps.map((s) => (s.start_ms || 0) + (s.ms || 0)), 1);
  const step = niceStep(end, document.body.dataset.layout === 'desk' ? 8 : 4);
  const max = Math.ceil(end / step) * step;
  const pct = (v) => `${(v / max) * 100}%`;
  const ticks = [];
  for (let v = 0; v <= max + 1e-6; v += step) ticks.push(v);
  const axis = h('div.axis', { 'aria-hidden': 'true' }, ticks.map((v, i) => h('span', { style: { left: pct(v) } }, axisText(v, i === ticks.length - 1))));
  const grid = h('div.grid', { 'aria-hidden': 'true' }, ticks.map((v) => h('i', { style: { left: v >= max ? 'calc(100% - 1px)' : pct(v) } })),
    rec.first_sound_ms != null ? h('span.first', { style: { left: pct(rec.first_sound_ms) } }) : null);
  const tracks = h('ol.tracks', { 'aria-label': 'Stages of the turn, in milliseconds' }, steps.map((s) => {
    const s0 = s.start_ms || 0, dur = s.ms || 0;
    const voice = s.kind === 'voice';
    const nearEnd = (s0 + dur) / max > 0.86;
    return h(`li${voice ? '.voice' : ''}`, null,
      h('span.nm', { title: s.label || s.key }, s.label || s.key),
      h('span.lane', null,
        h('i.b', { style: { left: pct(s0), width: `max(4px, ${pct(dur)})` } }),
        h(`span.num.d${nearEnd ? '.in' : ''}`, { style: nearEnd ? { right: `calc(100% - ${pct(s0)} + 8px)` } : { left: `calc(${pct(s0 + dur)} + 8px)` } }, `${Math.round(dur)} ms`)),
      h('span.sr', null, `from ${Math.round(s0)} to ${Math.round(s0 + dur)} ms`));
  }));
  fill(els.turnPanel, turnHeader(), h('div.wf', null, h('div.wf-in', null, axis, grid, tracks)));
}

function renderCalls() {
  const steps = (rec.steps || []).filter(isCall);
  const head = h('div.panel-h', null, h('h2.h3', { id: 'lab-calls-h' }, 'Model calls'), h('span.sp'),
    h('span.meta', null, `${steps.length} ${steps.length === 1 ? 'call' : 'calls'}`));
  if (!steps.length) { fill(els.calls, head, empty(null, null, 'No model calls in this turn.', 'fill')); return; }
  const sel = steps.find((s) => s.key === callKey) || steps[steps.length - 1];
  const list = h('ul.calls.scroll', null, steps.map((s) => h('li', null, h('button.call', {
    type: 'button', 'aria-current': s === sel ? 'true' : null,
    onclick: () => { callKey = s.key; renderCalls(); },
  }, h('b', null, s.label || s.key),
  h('span.num', null, [s.ms != null ? `${Math.round(s.ms)} ms` : null, s.tokens != null ? `${s.tokens} tok` : null].filter(Boolean).join(' · ')),
  h('small', null, oneLine(s.raw) || s.detail || '')))));
  const checks = rec.checks || [];
  const passed = checks.filter((c) => c.passed).length;
  const detail = h('div.detail.scroll', null,
    h('pre.code', { 'aria-label': `Raw output of ${sel.label || sel.key}` }, pretty(sel.raw) || '(no output kept)'),
    checks.length ? h('div.checks', null, h('h3.label', null, `Checks · ${passed} of ${checks.length} passed`),
      h('ul', null, checks.map((c) => h(`li${c.passed ? '' : '.fail'}`, { title: c.note || null },
        icon(c.passed ? 'check-circle' : 'x-circle', 'sm'), h('span', null, c.name), h('span.w', null, c.passed ? 'Passed' : 'Failed'))))) : null);
  fill(els.calls, head, h('div.calls-b', null, list, detail));
}

function oneLine(raw) {
  if (raw == null || raw === '') return '';
  let v = raw;
  try { const o = JSON.parse(raw); v = typeof o === 'string' ? o : o.say || o.caption || JSON.stringify(o); } catch { /* plain text */ }
  return String(v).replace(/\s+/g, ' ').slice(0, 120);
}

function renderSaw() {
  const look = rec.look;
  const lookStep = (rec.steps || []).find((s) => s.kind === 'look');
  const head = h('div.panel-h', null, h('h2.h3', { id: 'lab-saw-h' }, 'What he saw'), h('span.sp'),
    lookStep ? h('span.meta', null, 'Look · ', h('span.num', null, `${Math.round(lookStep.start_ms || 0)} → ${Math.round((lookStep.start_ms || 0) + (lookStep.ms || 0))} ms`)) : null);
  if (!look) { fill(els.saw, head, empty('eye-slash', 'He didn’t look', 'This turn didn’t use the camera.', 'fill')); return; }
  const sc = look.scene || {};
  const pic = h('div.pic', { role: 'img', 'aria-label': sc.caption || 'The frame he looked at' });
  setFrame(pic, look.frame_id);
  const facts = h('div.facts', null,
    lookStep?.ms != null ? h('div', null, h('span.label', null, 'Look took'), num(Math.round(lookStep.ms), 'ms', 'v')) : null,
    sc.people != null ? h('div', null, h('span.label', null, 'People in view'), h('span.num.v', null, String(sc.people))) : null,
    sc.hazard ? h('div', null, h('span.label', null, 'Hazard'), h('span.v', null, icon(sc.hazard === 'none' ? 'check-circle' : 'warning', 'sm'), cap(sc.hazard))) : null);
  fill(els.saw, head, h('div.saw.scroll', null, h('div.saw-top', null, pic, facts),
    h('pre.code', { 'aria-label': 'Scene report' }, JSON.stringify(sc, null, 1))));
}

// ── Eyes, sensors, scorecard ────────────────────────────────────────────────
async function loadLab() {
  const res = await ctx.api.lab();
  if (res.ok === false) {
    fill(els.eyes, empty(null, null, res.why));
    fill(els.sensors, empty(null, null, 'No sensor readings.'));
    fill(els.score, empty(null, null, 'No scorecard.'));
    return;
  }
  renderEyes(res.eyes || {});
  renderSensors(res.sensors || ctx.store.get('sensors'));
  renderScore(res.scorecard || {});
}

function msTile(label, v) {
  return h('div.tile', null, h('span.label', null, label), v == null ? h('span.num.dim', null, '–') : num(Math.round(v), 'ms'));
}
function renderEyes(e) {
  const sk = e.skipped_pct;
  fill(els.eyes,
    msTile('Camera age', e.camera_age_ms), msTile('Scene-change check', e.change_check_ms),
    msTile('Caption', e.caption_ms), msTile('Memory search', e.search_ms),
    h('div.tile.wide', null, h('span.label', null, 'Skipped, nothing changed'),
      h('span.track', { 'aria-hidden': 'true', style: { '--v': sk == null ? 0 : Math.max(0, Math.min(1, sk / 100)) } }, h('i')),
      sk == null ? h('span.num.dim', null, '–') : num(Math.round(sk), '%')));
}

function renderSensors(s) {
  if (!s) { fill(els.sensors, empty(null, null, 'No sensor readings yet.')); return; }
  const row = (k, ...v) => [h('dt', null, k), h('dd', null, ...v)];
  const unit = (t) => h('small', null, ` ${t}`);
  fill(els.sensors, h('dl.kv', null,
    row('Range', ...(s.range_m == null ? ['no reading'] : [fixed(s.range_m), unit('m')])),
    row('Speed', fixed(s.speed), unit('m/s')),
    row('Yaw rate', fixed(s.yaw_rate, 1), unit('°/s')),
    row('Position', ...(s.odom_ok ? [h('small', null, 'x '), fixed(s.x), h('small', null, ' y '), fixed(s.y), unit('m')] : ['not ready'])),
    row('Heading', ...(s.odom_ok ? [fixed(s.heading_deg, 0), unit('°')] : ['not ready'])),
    row('Tilt', ...(s.tilt_deg == null ? ['no reading'] : [fixed(s.tilt_deg, 1), unit('°')])),
    row('Battery', ...(s.battery_pct == null ? ['no reading'] : [`${Math.round(s.battery_pct)}%`, s.charging ? unit('charging') : null]))));
}

function renderScore(sc) {
  const names = [['driving', 'Driving & missions'], ['conversation', 'Conversation'],
    ['memory', 'Memory & vision'], ['speech', 'Speech']];
  fill(els.score, names.map(([k, label]) => {
    const v = sc[k];
    if (!v) {
      return h('div.tile', null, h('span.label', null, label),
        h('span.v', { 'aria-label': `${label}: not run yet` }, h('span.num', null, '—'), h('small', null, 'not run yet')));
    }
    return h('div.tile', null, h('span.label', null, label),
      h('span.v', { 'aria-label': `${label}: ${v.score} of ${v.of}` }, h('span.num.has', null, String(v.score)),
        h('small', null, `of ${v.of}`)),
      v.when ? h('small', null, typeof v.when === 'number' ? when(v.when) : v.when) : null);
  }));
}

// ── Settings ────────────────────────────────────────────────────────────────
function voiceName(v) {
  const m = /^(male|female)-(\w+)-english$/.exec(v || '');
  if (m) return `${cap(m[2])}, ${m[1]}`;
  return cap(String(v || '').replace(/[-_]/g, ' '));
}

async function save(partial) {
  const res = await ctx.api.saveSettings(partial);
  if (res.ok === false) { ctx.toast(res.why, 'warn'); return; }
  if (res && typeof res === 'object' && ('voice' in res || 'volume' in res)) ctx.store.set('settings', res);
  else ctx.store.patch('settings', partial);
}

function renderSettings() {
  if (!els.settings) return;
  // Don't rebuild under the user's fingers.
  if (els.settings.contains(document.activeElement) && document.activeElement.matches('input')) return;
  const s = ctx.store.get('settings');
  const head = h('div.panel-h', null, h('h2.h3', { id: 'lab-settings-h' }, 'Settings'), h('span.meta', null, 'apply from his next turn'));
  if (!s) { fill(els.settings, head, empty('plug', 'Not connected', 'Settings show up once the app answers.', 'fill')); return; }

  const voices = s.voices || [];
  const voiceBtn = h('button.field', {
    type: 'button', 'aria-haspopup': 'menu', 'aria-label': `Voice: ${voiceName(s.voice)}`, disabled: !voices.length,
    onclick: (e) => menu(e.currentTarget, voices.map((v) => ({ value: v, label: voiceName(v), checked: v === s.voice })), (v) => save({ voice: v }), 'Voice'),
  }, icon('speaker-high', 'sm'), h('span', null, s.voice ? voiceName(s.voice) : 'Not set'), voices.length ? icon('caret-down', 'sm') : null);

  const vol = s.volume == null ? null : s.volume > 1 ? s.volume / 100 : s.volume;
  const volOut = h('span.num', null, vol == null ? '–' : `${Math.round(vol * 100)}%`);
  const volIn = h('input.range', {
    type: 'range', min: '0', max: '100', step: '5', value: String(Math.round((vol ?? 0) * 100)), 'aria-labelledby': 'lab-vol',
    style: { '--v': vol ?? 0 },
    oninput: (e) => { const v = +e.target.value; e.target.style.setProperty('--v', v / 100); volOut.textContent = `${v}%`; },
    onchange: (e) => { const v = +e.target.value / 100; save({ volume: s.volume > 1 ? v * 100 : v }); e.target.blur(); },
  });

  const wake = h('input', { id: 'lab-wake', value: s.wake_word || '', maxlength: '24', autocomplete: 'off',
    onchange: (e) => { const v = e.target.value.trim(); if (v && v !== s.wake_word) save({ wake_word: v }); } });

  const groups = [
    h('div.grp', null, h('h3.label', { id: 'lab-voice' }, 'Voice'), voiceBtn,
      h('div.slider-row', null, h('span.lbl', { id: 'lab-vol' }, 'Volume'), volIn, volOut)),
    h('div.grp', null, h('h3.label', null, h('label', { for: 'lab-wake' }, 'Wake word')),
      h('label.field', null, icon('microphone', 'sm'), wake)),
    h('div.grp', null, h('h3.label', null, 'Persona ', h('span.ro', null, icon('lock-simple'), 'read-only')),
      h('p.code.persona.scroll', null, s.persona || '(none)')),
  ];
  if (ctx.store.get('robot') === 'sim') groups.push(simGroup());
  fill(els.settings, head, h('div.grps.scroll', null, groups));
}

function simGroup() {
  const sim = (action, body, okText) => (e) => act(e.currentTarget, () => ctx.api.simAction(action, body), okText);
  const choose = (title, items) => (e) => {
    const btn = e.currentTarget;
    menu(btn, items.map(([label, body]) => ({ value: body, label })), (body) => act(btn, () => ctx.api.simAction(title, body)), null);
  };
  const room = h('input', { id: 'lab-room', placeholder: 'Room name', maxlength: '40', autocomplete: 'off',
    onkeydown: (e) => { if (e.key === 'Enter') { const v = e.target.value.trim(); if (v) act(null, () => ctx.api.simAction('room', { name: v })); } } });
  return h('div.grp', null, h('h3.label', null, icon('cube'), 'Simulator'),
    h('div.room', null, h('label.lbl', { for: 'lab-room' }, 'Room'), h('label.field', null, room)),
    h('div.sim-btns', null,
      h('button.btn.sm', { type: 'button', 'aria-haspopup': 'menu', onclick: choose('obstacle', [['0.20 m ahead', { ahead_m: 0.2 }], ['0.50 m ahead', { ahead_m: 0.5 }], ['1.00 m ahead', { ahead_m: 1.0 }]]) }, icon('plus'), 'Place an obstacle'),
      h('button.btn.sm', { type: 'button', 'aria-haspopup': 'menu', onclick: choose('drop_link', [['For 3 s', { seconds: 3 }], ['For 10 s', { seconds: 10 }]]) }, icon('wifi-slash'), 'Drop the link'),
      h('button.btn.sm', { type: 'button', 'aria-haspopup': 'menu', onclick: choose('drain', [['To 50%', { to_pct: 50 }], ['To 15%', { to_pct: 15 }], ['To 5%', { to_pct: 5 }]]) }, icon('battery-low'), 'Drain the battery'),
      h('button.btn.sm', { type: 'button', onclick: sim('reset', {}, 'Simulator reset.') }, icon('arrows-clockwise'), 'Reset')));
}
