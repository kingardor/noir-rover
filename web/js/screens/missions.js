// Missions: things he does on his own. One card per mission the app offers, its settings built
// from the defaults the app sends, start and stop through the missions API. The right panel
// shows the last run as the robot drove it (routes live in the firmware: listed, started,
// recorded, never edited here).

import { h, icon, fill, num, empty, act, menu, when, duration, fixed, plural } from '../ui.js';

const ICONS = {
  follow: 'user-focus', patrol: 'path', look_around: 'binoculars', sentry: 'shield-check',
  detective: 'detective', hide_and_seek: 'footprints',
};
const PARAM_LABEL = {
  person: 'Person', distance_m: 'Distance', route: 'Route', frames: 'Frames', count: 'Count',
  after_min: 'Arms after', send_to: 'Send to',
};
// Choices offered in the pickers. These are settings you pick, not measurements.
const CHOICES = {
  distance_m: [0.5, 0.8, 1.0, 1.5],
  frames: [4, 8, 16],
  count: [10, 30, 60],
  after_min: [5, 10, 20, 30, 60],
  send_to: ['phone', 'this computer'],
};
const cap = (s) => (s ? s.charAt(0).toUpperCase() + s.slice(1) : '');

let ctx, root, grid, side;
let data = null;              // GET /api/missions
let known = [];               // names of people he knows
const params = {};            // mission name -> the params you've chosen
let selected = null;          // the mission whose card has focus
let recording = false;
let tick = 0;
const unwatch = [];

export async function mount(el, c) {
  ctx = c;
  root = el;
  grid = h('section.missions', { 'aria-label': 'Missions' });
  side = h('aside.panel.route', { 'aria-labelledby': 'mi-route-h' });
  fill(root, h('h1.sr', null, 'Missions'), grid, side);
  ctx.setTopExtra('missions', h('button.btn', {
    type: 'button',
    onclick: (e) => act(e.currentTarget, () => ctx.api.home(), 'Heading back to the dock.'),
  }, icon('house-line'), 'Return to dock'));
  unwatch.push(ctx.store.watch('missions', (m) => { if (m && data) { data = { ...data, ...m }; render(); } }));
  unwatch.push(ctx.store.watch('settings', () => { if (data) renderSide(); }));
}

export async function show() {
  if (!data) fill(grid, empty('circle-notch', 'Loading missions…', null, 'fill'));
  const [m, p] = await Promise.all([ctx.api.missions(), ctx.api.people()]);
  if (m.ok === false) {
    data = null;
    fill(grid, empty('plug', 'Missions aren’t available', m.why, 'fill'));
    fill(side);
    ctx.setSub('missions', '');
    return;
  }
  data = m;
  ctx.store.set('missions', m);
  known = p.ok === false ? [] : (p.people || []).filter((x) => x.known && x.name).map((x) => x.name);
  render();
  clearInterval(tick);
  tick = setInterval(() => renderCards(), 30000);
}

export function hide() { clearInterval(tick); }

const running = (name) => (data?.running || []).find((r) => r.name === name);

function render() {
  renderCards();
  renderSide();
  const run = data.running || [];
  if (!run.length) ctx.setSub('missions', 'Nothing running');
  else {
    const r = run[0];
    const title = (data.available || []).find((a) => a.name === r.name)?.title || cap(r.name.replace(/_/g, ' '));
    const who = r.params?.person || r.params?.route || '';
    ctx.setSub('missions', `${run.length} running · ${title}${who ? ` ${who}` : ''}`);
  }
}

function paramsFor(m) {
  if (!params[m.name]) params[m.name] = { ...(m.params || {}) };
  const r = running(m.name);
  return r?.params && Object.keys(r.params).length ? { ...params[m.name], ...r.params } : params[m.name];
}

function renderCards() {
  // Going home has its own button in the top bar on every size of screen; it is not a card.
  const avail = (data?.available || []).filter((a) => a.name !== 'go_home');
  if (!avail.length) {
    fill(grid, empty('path', 'No missions offered', 'The app hasn’t listed any missions.', 'fill'));
    return;
  }
  if (!selected || !avail.some((a) => a.name === selected)) {
    selected = (data.running || [])[0]?.name || avail.find((a) => a.name === 'patrol')?.name || avail[0].name;
  }
  fill(grid, avail.map(card));
}

function card(m) {
  const r = running(m.name);
  const p = paramsFor(m);
  const isSel = m.name === selected;
  const id = `mi-${m.name}`;
  const mins = r?.since ? Math.max(0, Math.round((Date.now() / 1000 - r.since) / 60)) : null;
  const chip = r
    ? h('span.chip.ice', null, icon('circle-notch', 'spin'), 'Running', mins != null ? [' · ', num(mins), ' min'] : null)
    : h('span.chip', null, icon('check'), 'Ready');
  const go = r
    ? h('button.btn.go', { type: 'button', onclick: (e) => stop(e.currentTarget, m) }, icon('stop'), `Stop ${m.title ? m.title.toLowerCase() : 'mission'}`)
    : h(`button.btn.go${isSel ? '.primary' : ''}`, { type: 'button', onclick: (e) => start(e.currentTarget, m) },
      icon(m.name === 'look_around' ? 'binoculars' : m.name === 'sentry' ? 'shield-check' : 'play'),
      m.name === 'sentry' ? 'Arm' : m.name === 'look_around' ? 'Look around' : 'Start');
  const el = h(`article.panel.mission${r ? '.sel' : ''}${isSel ? '.focus' : ''}`, {
    'aria-labelledby': id, 'aria-current': isSel ? 'true' : null,
    onclick: (e) => { if (!e.target.closest('button') && selected !== m.name) { selected = m.name; renderCards(); renderSide(); } },
  },
  h('div.m-top', null, h('span.m-ico', null, icon(ICONS[m.name] || 'robot')), h('span.sp'),
    m.new ? h('span.chip.new', null, 'new') : null, chip),
  h('h2.h2', { id }, m.title || cap(m.name.replace(/_/g, ' '))),
  m.about ? h('p.desc', null, m.about) : null,
  Object.keys(p).length ? h('div.params', null, Object.keys(p).map((k) => param(m, k, p[k], !!r))) : null,
  r?.status ? h('p.status-line', null, icon('info', 'sm'), h('span', null, r.status)) : null,
  go);
  return el;
}

function label(k, v) {
  if (v == null || v === '') return 'Choose';
  if (k === 'distance_m') return `${fixed(v, 1)} m`;
  if (k === 'after_min') return `${v} min`;
  if (k === 'send_to') return cap(String(v));
  return String(v);
}

function param(m, k, v, locked) {
  const set = (val) => { params[m.name] = { ...paramsFor(m), [k]: val }; renderCards(); };
  const name = PARAM_LABEL[k] || cap(k.replace(/_/g, ' '));
  if ((k === 'frames' || k === 'count') && !locked) {
    const opts = [...new Set([...CHOICES[k], v].filter((x) => x != null))].sort((a, b) => a - b);
    return h('div.param', null, h('span.label', null, name),
      h('div.seg.plain', { role: 'group', 'aria-label': name }, opts.map((o) => h('button', {
        type: 'button', 'aria-pressed': String(o === v), onclick: () => set(o),
      }, h('span.num', null, String(o))))));
  }
  let options = null;
  if (k === 'person') options = [...new Set([...known, v].filter(Boolean))];
  else if (k === 'route') options = [...new Set([...(data.routes || []).map((r) => r.name), v].filter(Boolean))];
  else if (CHOICES[k]) options = [...new Set([...CHOICES[k], v].filter((x) => x != null))];
  const ic = k === 'person' ? 'user' : k === 'route' ? 'path' : k === 'send_to' ? 'paper-plane-right' : null;
  const isNum = typeof v === 'number';
  const pick = h('button.field.pick', {
    type: 'button', 'aria-label': `${name}: ${label(k, v)}`, disabled: locked || !options || !options.length,
    'aria-haspopup': 'menu',
    onclick: (e) => menu(e.currentTarget, options.map((o) => ({ value: o, label: label(k, o), checked: o === v })), set, name),
  }, ic ? icon(ic) : null, h(`span.v${isNum ? '.num' : ''}`, null, label(k, v)), options && !locked ? icon('caret-down') : null);
  return h('div.param', null, h('span.label', null, name), pick);
}

async function start(btn, m) {
  selected = m.name;
  const res = await act(btn, () => ctx.api.startMission(m.name, paramsFor(m)));
  if (res) refresh();
}
async function stop(btn, m) {
  const res = await act(btn, () => ctx.api.stopMission(m.name));
  if (res) refresh();
}
async function refresh() {
  const m = await ctx.api.missions();
  if (m.ok !== false) { data = m; ctx.store.set('missions', m); render(); }
}

// ── The right panel: last run, what he noted, routes ───────────────────────
function renderSide() {
  const last = data?.last_run;
  const routes = data?.routes || [];
  const saved = last && routes.some((r) => r.name === last.name);
  const head = h('div.panel-h', null, icon('path'), h('h2.h2', { id: 'mi-route-h' },
    last?.route || (last?.name ? cap(last.name.replace(/_/g, ' ')) : 'Routes')),
    saved ? h('span.tag', null, 'saved on the robot') : null);
  const body = h('div.route-b');

  const lastSec = h('section', { 'aria-labelledby': 'mi-last-h' }, h('div.sec-h', null, h('h3.label', { id: 'mi-last-h' }, 'Last run')));
  if (last && (last.trail || []).length > 1) {
    lastSec.append(h('div.map', null, mapSvg(last)));
    const bits = [when(last.ts)];
    if (last.distance_m != null) bits.push(`${fixed(last.distance_m, 1)} m`);
    if (last.seconds != null) bits.push(duration(last.seconds));
    lastSec.append(h('p.cap', null, icon('clock-counter-clockwise', 'sm'), h('span.num', null, bits.filter(Boolean).join(' · '))));
  } else {
    lastSec.append(empty('map-trifold', 'No runs yet', 'Start a patrol and the way he drove shows up here.'));
  }
  body.append(lastSec);

  if (last && (last.notes || []).length) {
    body.append(h('section', { 'aria-labelledby': 'mi-noted-h' },
      h('div.sec-h', null, h('h3.label', { id: 'mi-noted-h' }, 'What he noted')),
      h('ol.notes.scroll', null, last.notes.map((n) => h('li', null, h('span.wp', null, String(n.n)),
        h('span.t', null, h('b', null, n.place || 'Stop'), n.text ? h('span.dim', null, ` · ${n.text}`) : null),
        n.ts ? h('span.num', null, when(n.ts)) : null)))));
  }

  const routeSel = (selectedMission()?.params || {}).route;
  const routeSec = h('section', { 'aria-labelledby': 'mi-routes-h' },
    h('div.sec-h', null, h('h3.label', { id: 'mi-routes-h' }, 'Routes on the robot'), h('span.sp'),
      routes.length ? h('span.tag', null, plural(routes.length, 'route')) : null));
  if (routes.length) {
    routeSec.append(h('ul.routes.scroll', null, routes.map((r) => {
      const on = r.name === routeSel;
      return h('li', null, h('button.row', {
        type: 'button', 'aria-pressed': String(on),
        onclick: () => useRoute(r.name),
      }, icon('path', 'sm'), h('span.t', null, h('b', null, r.name)), r.saved ? h('span.dim', null, `saved ${r.saved}`) : null));
    })));
  } else {
    routeSec.append(h('p.none', null, 'No routes saved on the robot yet.'));
  }
  routeSec.append(recordRow());
  body.append(routeSec);

  const sd = ctx.store.get('settings')?.stop_distance;
  body.append(h('p.safety', null, icon('shield-check', 'sm'),
    h('span', null, sd != null ? ['Stops for anything closer than ', num(fixed(sd), 'm'), '. '] : null,
      'Any key or stick ends the mission.')));
  fill(side, head, body);
}

function selectedMission() {
  const m = (data?.available || []).find((a) => a.name === selected);
  return m ? { ...m, params: paramsFor(m) } : null;
}

function useRoute(name) {
  const m = (data?.available || []).find((a) => a.name === selected && 'route' in (a.params || {}))
    || (data?.available || []).find((a) => a.name === 'patrol');
  if (!m) return;
  selected = m.name;
  params[m.name] = { ...paramsFor(m), route: name };
  renderCards();
  renderSide();
}

function recordRow() {
  if (!recording) {
    return h('div.record', null,
      h('button.btn.sm', { type: 'button', onclick: () => { recording = true; renderSide(); side.querySelector('.record input')?.focus(); } },
        icon('record', 'sm'), 'Record a new route'),
      h('small', null, 'Drive it once by hand, then save it.'));
  }
  const input = h('input', { 'aria-label': 'Route name', placeholder: 'Name the route you just drove', maxlength: '60' });
  const save = async (btn) => {
    const name = input.value.trim();
    if (!name) { input.focus(); return; }
    const res = await act(btn, () => ctx.api.recordRoute(name), `Saved “${name}” on the robot.`);
    if (res) { recording = false; refresh(); }
  };
  return h('form.record', { onsubmit: (e) => { e.preventDefault(); save(e.currentTarget.querySelector('.btn.primary')); } },
    h('label.field', null, icon('path', 'sm'), input),
    h('button.btn.sm.primary', { type: 'submit' }, 'Save'),
    h('button.btn.sm.quiet', { type: 'button', onclick: () => { recording = false; renderSide(); } }, 'Cancel'));
}

// The trail as he drove it, fitted to the box with its aspect kept. y is up in the world.
function mapSvg(last) {
  const NS = 'http://www.w3.org/2000/svg';
  const W = 388, H = 206, PAD = 18;
  const pts = last.trail.map(([x, y]) => [x, y]);
  const all = [...pts, ...(last.notes || []).map((n) => [n.x, n.y])].filter(([x, y]) => isFinite(x) && isFinite(y));
  const xs = all.map((p) => p[0]), ys = all.map((p) => p[1]);
  const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
  const s = Math.min((W - 2 * PAD) / Math.max(maxX - minX, 0.01), (H - 2 * PAD) / Math.max(maxY - minY, 0.01));
  const ox = (W - (maxX - minX) * s) / 2, oy = (H - (maxY - minY) * s) / 2;
  const X = (x) => (ox + (x - minX) * s).toFixed(1);
  const Y = (y) => (H - oy - (y - minY) * s).toFixed(1);
  const el = (tag, attrs, text) => {
    const e = document.createElementNS(NS, tag);
    for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
    if (text != null) e.textContent = text;
    return e;
  };
  const svg = el('svg', { viewBox: `0 0 ${W} ${H}`, role: 'img',
    'aria-label': `The way he drove on his last run${last.notes?.length ? `, stopping ${plural(last.notes.length, 'time')}. The stops are listed below` : ''}.` });
  const grid = el('g', { stroke: 'rgba(255,255,255,.045)', 'stroke-width': 1 });
  for (let x = 24.5; x < W; x += 24) grid.append(el('path', { d: `M${x} 0V${H}` }));
  for (let y = 24.5; y < H; y += 24) grid.append(el('path', { d: `M0 ${y}H${W}` }));
  svg.append(grid);
  svg.append(el('path', {
    d: pts.map((p, i) => `${i ? 'L' : 'M'}${X(p[0])} ${Y(p[1])}`).join(''), fill: 'none',
    stroke: 'rgba(244,247,251,.85)', 'stroke-width': 2, 'stroke-dasharray': '0.5 5', 'stroke-linecap': 'round',
    'stroke-linejoin': 'round',
  }));
  const [sx, sy] = pts[0];
  svg.append(el('rect', { x: X(sx) - 7, y: Y(sy) - 7, width: 14, height: 14, rx: 4, fill: 'rgba(255,255,255,.1)',
    stroke: 'rgba(244,247,251,.8)', 'stroke-width': 1.4 }));
  svg.append(el('text', { x: +X(sx) - 30, y: +Y(sy) + 4, 'font-size': 12, 'text-anchor': 'end', fill: 'rgba(244,247,251,.6)', 'font-family': 'Barlow, sans-serif' }, 'start'));
  for (const n of last.notes || []) {
    if (!isFinite(n.x) || !isFinite(n.y)) continue;
    svg.append(el('circle', { cx: X(n.x), cy: Y(n.y), r: 9, fill: '#0E141C', stroke: 'rgba(244,247,251,.9)', 'stroke-width': 1.2 }));
    svg.append(el('text', { x: X(n.x), y: +Y(n.y) + 0.5, 'font-size': 11, 'font-weight': 500, fill: '#F4F7FB',
      'text-anchor': 'middle', 'dominant-baseline': 'central', 'font-family': 'JetBrains Mono, monospace' }, String(n.n)));
  }
  return svg;
}
