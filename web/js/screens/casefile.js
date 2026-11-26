// Case file: his memory laid out as a tidy evidence board. Sightings list on the left, the board
// (or a timeline, or a full list) in the middle, the selected item on the right.
//
// The board layout is deterministic: a grid sized to the panel, cells ordered by distance from
// the middle. The selected item takes the middle cell, the things connected to it the cells
// around it, then whatever connects to those, then the rest by last seen. What doesn't fit is
// counted, not drawn. Data: /api/memory/things, /api/memory/graph, /api/memory/things/{id},
// /api/memory/search.

import { h, icon, fill, num, empty, act, setFrame, when, whenWords, plural } from '../ui.js';

const NAME = 'casefile';
const CW = 134, CH = 132;          // a card, in board units
const MX = 16, MY = 16;            // board margins
const GX = 80, GY = 48;            // smallest gaps between cards (room for a relation tag)
const FOOT = 72;                   // the zoom/legend row at the bottom of the board
const KIND_ICON = { thing: 'cube', person: 'user', event: 'clock' };
const KINDS = ['thing', 'person', 'event'];

let ctx, api;
const S = {
  view: 'board', range: 'week', kinds: new Set(KINDS),
  items: null, graph: null, failed: null, sel: null, detail: null,
  query: '', results: null, zoom: 1, loadSeq: 0, wantId: null,
};
const el = {};

// ── Building the screen ──────────────────────────────────────────────────────
export async function mount(root, c) {
  ctx = c;
  api = c.api;

  el.search = h('input', { type: 'search', placeholder: 'Ask the case file: “have you seen my keys?”', 'aria-label': 'Ask the case file', enterkeyhint: 'search' });
  el.clear = h('button.ghost.clear', { type: 'button', 'aria-label': 'Clear the search', hidden: true, onclick: clearSearch }, icon('x', 'sm'));
  const form = h('form.field', { role: 'search', onsubmit: (e) => { e.preventDefault(); runSearch(); } },
    icon('magnifying-glass'), el.search, el.clear);

  const seg = (cls, label, items, key, onPick) => {
    const box = h(`div.seg${cls}`, { role: 'group', 'aria-label': label });
    for (const [value, text, ic] of items) {
      box.append(h('button', {
        type: 'button', 'aria-pressed': String(S[key] === value), dataset: { v: value },
        onclick: () => { S[key] = value; for (const b of box.children) b.setAttribute('aria-pressed', String(b.dataset.v === value)); onPick(); },
      }, ic ? icon(ic) : null, h('span.t', null, text)));
    }
    return box;
  };
  el.views = seg('', 'View', [['board', 'Board', 'squares-four'], ['timeline', 'Timeline', 'clock'], ['list', 'List', 'list']], 'view', renderView);
  el.toggles = h('div.toggles', { role: 'group', 'aria-label': 'Show' },
    [['thing', 'Things', 'cube'], ['person', 'People', 'user'], ['event', 'Events', 'clock']].map(([k, text, ic]) =>
      h('button.toggle', { type: 'button', 'aria-pressed': 'true', 'aria-label': text, dataset: { k },
        onclick: (e) => {
          const b = e.currentTarget;
          if (S.kinds.has(k)) S.kinds.delete(k); else S.kinds.add(k);
          b.setAttribute('aria-pressed', String(S.kinds.has(k)));
          load();
        } }, icon(ic), h('span.t', null, text))));
  el.ranges = seg('.plain', 'Time range', [['tonight', 'Tonight'], ['week', '7 days'], ['all', 'All']], 'range', load);

  // Left: the sightings list (the board's accessible twin), or search results.
  el.listTitle = h('h2.h3', { id: 'cf-list-h' }, 'Sightings');
  el.listTag = h('span.tag', { hidden: true });
  el.listBody = h('div.lb.scroll');
  el.listFoot = h('div.foot', null, h('span.dim', null, 'Last seen first'));
  el.list = h('section.panel.list', { 'aria-labelledby': 'cf-list-h' },
    h('div.panel-h', null, el.listTitle, h('span.sp'), el.listTag), el.listBody, el.listFoot);

  // Centre: board, timeline or full list.
  el.lines = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  el.lines.setAttribute('class', 'lines');
  el.lines.setAttribute('aria-hidden', 'true');
  el.layer = h('div.layer', null, el.lines);
  el.boardMsg = h('div.board-msg', { hidden: true });
  el.hiddenTag = h('span.tag.more', { hidden: true });
  el.legend = h('div.legend', { 'aria-label': 'Legend' },
    h('span', null, h('i.k-photo'), 'Photo = thing or person'),
    h('span', null, h('i.k-note'), 'Note = event'),
    h('span', null, h('i.k-line'), 'Line = relation'));
  el.zoomIn = h('button.round', { type: 'button', 'aria-label': 'Zoom in', onclick: () => setZoom(Math.min(1.6, S.zoom * 1.25)) }, icon('plus'));
  el.fit = h('button.round', { type: 'button', 'aria-label': 'Fit the board to the screen', onclick: fitZoom }, icon('arrows-out'));
  el.boardFoot = h('div.board-foot', null,
    h('div.zoom', { role: 'group', 'aria-label': 'Zoom' }, el.zoomIn, el.fit,
      h('button.round', { type: 'button', 'aria-label': 'Show as a list', onclick: () => pickView('list') }, icon('list'))),
    el.legend, h('span.sp'), el.hiddenTag);
  el.board = h('div.board-area', null, h('h2.sr', null, 'Board'), el.layer, el.boardMsg, el.boardFoot);
  el.timeline = h('div.timeline.scroll', { hidden: true });
  el.bigList = h('div.biglist.scroll', { hidden: true });
  el.centre = h('section.panel.centre', { 'aria-label': 'Board' }, el.board, el.timeline, el.bigList);

  // Right: the selected item.
  el.detail = h('aside.panel.detail', { 'aria-labelledby': 'cf-detail-h' });

  el.cols = h('div.cols', null, el.list, el.centre, el.detail);
  fill(root, h('h1.sr', null, 'Case file'),
    h('div.tools', null, form, el.views, el.toggles, el.ranges), el.cols);

  new ResizeObserver(() => { if (S.view === 'board') layoutBoard(); }).observe(el.board);
  renderDetail();
}

export function show(params = {}) {
  if (params.id != null) S.wantId = Number(params.id);
  load();
}

function pickView(v) {
  S.view = v;
  for (const b of el.views.children) b.setAttribute('aria-pressed', String(b.dataset.v === v));
  renderView();
}

// ── Data ─────────────────────────────────────────────────────────────────────
async function load() {
  const seq = ++S.loadSeq;
  if (!S.items) loading();
  const kinds = KINDS.filter((k) => S.kinds.has(k));
  const [items, graph] = await Promise.all([
    kinds.length ? api.things(S.range, kinds.join(',')) : Promise.resolve([]),
    api.graph(S.range),
  ]);
  if (seq !== S.loadSeq) return;   // a newer load started meanwhile
  S.failed = items?.ok === false ? items.why : graph?.ok === false ? graph.why : null;
  S.items = Array.isArray(items) ? items : [];
  S.graph = graph && graph.ok !== false ? graph : null;
  updateSub();
  const all = allNodes();
  if (S.wantId != null && all.some((n) => n.id === S.wantId)) { S.sel = S.wantId; S.wantId = null; }
  if (S.sel == null || !all.some((n) => n.id === S.sel)) S.sel = S.items[0]?.id ?? visibleNodes()[0]?.id ?? null;
  renderList();
  renderView();
  loadDetail();
}

function updateSub() {
  const c = S.graph?.counts;
  if (!c) { ctx.setSub(NAME, S.failed ? 'Not connected' : ''); return; }
  const parts = [plural(c.sightings ?? 0, 'sighting'), plural(c.things ?? 0, 'thing'),
    plural(c.people ?? 0, 'person', 'people')];
  if (c.since) parts.push(`since ${new Date(c.since * 1000).toLocaleDateString('en-GB', { day: 'numeric', month: 'short' })}`);
  ctx.setSub(NAME, parts.join(' · '));
}

const allNodes = () => [...(S.graph?.nodes || []), ...(S.items || [])];
const visibleNodes = () => (S.graph?.nodes || []).filter((n) => S.kinds.has(n.kind));
const findNode = (id) => allNodes().find((n) => n.id === id);

function select(id) {
  if (id == null) return;
  S.sel = id;
  renderList();
  renderView();
  loadDetail();
}

function loading() {
  fill(el.listBody, empty('circle-notch', null, 'Looking through his memory…', 'fill'));
  el.listBody.querySelector('svg')?.classList.add('spin');
}

function notConnected(why) {
  return empty('wifi-slash', 'Not connected', why || 'The app isn’t answering.', 'fill');
}

// ── The list (left) ──────────────────────────────────────────────────────────
function thumbFor(item, cls = '') {
  const t = h(`span.thumb${cls}`, { 'aria-hidden': 'true' });
  if (item.frame_id == null) { t.classList.add('none'); t.append(icon(KIND_ICON[item.kind] || 'cube', 'sm')); } else setFrame(t, item.frame_id);
  return t;
}

function itemRow(item) {
  const on = item.id === S.sel;
  return h('li', null, h('button.row', {
    type: 'button', 'aria-pressed': String(on), onclick: () => select(item.id),
  }, thumbFor(item), h('span.t', null,
    h('span.nm', null, h('b', null, item.label || 'Unnamed'), h('span.tag', null, `${item.count ?? 0} seen`)),
    h('small', null, [item.last_seen != null ? capital(whenWords(item.last_seen)) : '', item.place].filter(Boolean).join(' · ')))));
}

function renderList() {
  if (S.results) return renderResults();
  fill(el.listTitle, 'Sightings');
  el.listFoot.hidden = false;
  el.list.setAttribute('aria-labelledby', 'cf-list-h');
  const items = S.items || [];
  const total = (S.graph?.nodes || []).length;
  el.listTag.hidden = !S.items;
  el.listTag.textContent = total > items.length ? `${items.length} of ${total}` : plural(items.length, 'item');
  if (S.failed && !items.length) { fill(el.listBody, notConnected(S.failed)); return; }
  if (!S.kinds.size) { fill(el.listBody, empty('eye-slash', 'Nothing to show', 'Turn on things, people or events above.', 'fill')); return; }
  if (!items.length) {
    fill(el.listBody, empty('detective', 'Nothing in the case file yet',
      S.range === 'all' ? 'When he sees something worth keeping, it lands here.' : 'Nothing seen in this time range. Try “All”.', 'fill'));
    return;
  }
  fill(el.listBody, h('ul', null, items.map(itemRow)));
  el.listBody.querySelector('[aria-pressed="true"]')?.scrollIntoView({ block: 'nearest' });
}

// ── Search ───────────────────────────────────────────────────────────────────
async function runSearch() {
  const q = el.search.value.trim();
  if (!q) { clearSearch(); return; }
  S.query = q;
  S.results = { pending: true };
  el.clear.hidden = false;
  renderResults();
  renderView();
  const res = await api.search(q);
  if (S.query !== q) return;
  S.results = res?.ok === false ? { why: res.why } : { hits: res?.hits || [], answer: res?.answer ?? null };
  renderResults();
}

function clearSearch() {
  S.query = '';
  S.results = null;
  el.search.value = '';
  el.clear.hidden = true;
  renderList();
  renderView();
}

function renderResults() {
  const r = S.results;
  fill(el.listTitle, 'Search');
  el.listFoot.hidden = true;
  el.listTag.hidden = !r.hits;
  if (r.hits) el.listTag.textContent = plural(r.hits.length, 'hit');
  if (r.pending) {
    fill(el.listBody, empty('circle-notch', null, `Searching for “${S.query}”…`, 'fill'));
    el.listBody.querySelector('svg')?.classList.add('spin');
    return;
  }
  if (r.why) { fill(el.listBody, notConnected(r.why)); return; }
  const body = [];
  if (r.answer) body.push(h('div.answer', null, h('p.said', null, `“${r.answer}”`)));
  if (!r.hits.length) {
    body.push(empty('magnifying-glass', 'Nothing matches', `He has nothing on “${S.query}”. He only knows what he has seen.`));
  } else {
    body.push(h('ul', null, r.hits.map((hit) => {
      const match = matchThing(hit);
      return h('li', null, h('button.row', {
        type: 'button', 'aria-pressed': String(!!match && match.id === S.sel),
        onclick: () => { if (match) select(match.id); else ctx.toast('That sighting isn’t on the board for this time range.'); },
      }, thumbFor(hit), h('span.t', null,
        h('span.nm', null, h('b', null, hit.label || 'Unnamed'), hit.score != null ? h('span.tag', null, `match ${Number(hit.score).toFixed(2)}`) : null),
        h('small', null, [capital(whenWords(hit.ts)), hit.place].filter(Boolean).join(' · ')))));
    })));
  }
  fill(el.listBody, body);
}

function matchThing(hit) {
  const label = (hit.label || '').toLowerCase();
  return allNodes().find((n) => n.kind === hit.kind && (n.label || '').toLowerCase() === label) ||
    allNodes().find((n) => (n.label || '').toLowerCase() === label);
}

// ── Centre views ─────────────────────────────────────────────────────────────
function renderView() {
  // Search results live in the left panel, so it stays while they're up, even in List view.
  const listHidden = S.view === 'list' && !S.results;
  el.cols.classList.toggle('v-list', listHidden);
  el.board.hidden = S.view !== 'board';
  el.timeline.hidden = S.view !== 'timeline';
  el.bigList.hidden = S.view !== 'list';
  el.list.hidden = listHidden;
  el.centre.setAttribute('aria-label', { board: 'Board', timeline: 'Timeline', list: 'Everything, as a list' }[S.view]);
  if (S.view === 'board') layoutBoard();
  else if (S.view === 'timeline') renderTimeline();
  else renderBigList();
}

function centreEmpty() {
  if (S.failed && !(S.items || []).length) return notConnected(S.failed);
  if (!S.kinds.size) return empty('eye-slash', 'Nothing to show', 'Turn on things, people or events above.', 'fill');
  return empty('detective', 'Nothing here yet', S.range === 'all'
    ? 'When he sees something worth keeping, it lands here.'
    : 'Nothing seen in this time range. Try “All”.', 'fill');
}

function renderTimeline() {
  const items = [...(S.items || [])].map((i) => ({ ...i, at: i.kind === 'event' ? i.first_seen : i.last_seen }))
    .filter((i) => i.at != null).sort((a, b) => b.at - a.at);
  if (!items.length) { fill(el.timeline, centreEmpty()); return; }
  const groups = [];
  for (const it of items) {
    const day = new Date(it.at * 1000).toDateString();
    if (groups.at(-1)?.day !== day) groups.push({ day, ts: it.at, items: [] });
    groups.at(-1).items.push(it);
  }
  fill(el.timeline, groups.map((g) => h('section.tl-day', null,
    h('h3.label', null, dayLabel(g.ts)),
    h('ol.tl', null, g.items.map((it) => h('li', null, h('button', {
      type: 'button', 'aria-pressed': String(it.id === S.sel), onclick: () => select(it.id),
    }, h('span.num.tm', null, clockOf(it.at)), icon(KIND_ICON[it.kind] || 'cube', 'sm'),
    h('span.tl-t', null, h('b', null, it.label || 'Unnamed'), it.place ? h('span.dim', null, ` · ${it.place}`) : null),
    it.kind !== 'event' ? h('span.tag', null, `${it.count ?? 0} seen`) : null)))))));
}

function renderBigList() {
  const items = S.items || [];
  if (!items.length) { fill(el.bigList, centreEmpty()); return; }
  fill(el.bigList,
    h('div.bl-h.label', { 'aria-hidden': 'true' }, h('span'), h('span', null, 'Name'), h('span', null, 'Where'),
      h('span', null, 'Seen'), h('span', null, 'First seen'), h('span', null, 'Last seen')),
    h('ul', null, items.map((it) => h('li', null, h('button.bl-row', {
      type: 'button', 'aria-pressed': String(it.id === S.sel), onclick: () => select(it.id),
    }, thumbFor(it), h('span.bl-name', null, h('b', null, it.label || 'Unnamed'), h('span.tag', null, it.kind)),
    h('span.dim', null, it.place || '–'), h('span.num', null, String(it.count ?? 0)),
    h('span.num.dim', null, when(it.first_seen)), h('span.num', null, when(it.last_seen)))))));
}

// ── The board ────────────────────────────────────────────────────────────────
function grid(W, H) {
  const cols = Math.max(1, Math.floor((W - 2 * MX + GX) / (CW + GX)));
  const rows = Math.max(1, Math.floor((H - 2 * MY + GY) / (CH + GY)));
  const sx = cols > 1 ? (W - 2 * MX - CW) / (cols - 1) : 0;
  const sy = rows > 1 ? (H - 2 * MY - CH) / (rows - 1) : 0;
  const cells = [];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const x = cols > 1 ? MX + c * sx : (W - CW) / 2;
      const y = rows > 1 ? MY + r * sy : (H - CH) / 2;
      cells.push({ x, y, cx: x + CW / 2, cy: y + CH / 2 });
    }
  }
  const mx = W / 2, my = H / 2;
  const key = (p) => Math.hypot(p.cx - mx, p.cy - my);
  // Nearest the middle first; ties broken by angle so the order never wobbles.
  cells.sort((a, b) => key(a) - key(b) || Math.atan2(a.cy - my, a.cx - mx) - Math.atan2(b.cy - my, b.cx - mx));
  return cells;
}

/** Selected first, then its connections, then what connects to those, then the rest. */
function order(nodes, edges) {
  const byId = new Map(nodes.map((n) => [n.id, n]));
  const recent = (a, b) => (b.last_seen ?? 0) - (a.last_seen ?? 0) || a.id - b.id;
  const adj = new Map();
  for (const e of edges) {
    if (!byId.has(e.a) || !byId.has(e.b)) continue;
    for (const [x, y] of [[e.a, e.b], [e.b, e.a]]) {
      if (!adj.has(x)) adj.set(x, []);
      adj.get(x).push({ id: y, count: e.count ?? 0 });
    }
  }
  const out = [];
  const seen = new Set();
  const push = (id) => { if (!seen.has(id) && byId.has(id)) { seen.add(id); out.push(byId.get(id)); } };
  const start = byId.has(S.sel) ? S.sel : [...nodes].sort(recent)[0]?.id;
  if (start != null) push(start);
  const first = (adj.get(start) || []).sort((a, b) => b.count - a.count || recent(byId.get(a.id), byId.get(b.id)));
  first.forEach((n) => push(n.id));
  for (let i = 1; i < out.length; i++) {
    (adj.get(out[i].id) || []).map((n) => byId.get(n.id)).filter(Boolean).sort(recent).forEach((n) => push(n.id));
  }
  [...nodes].sort(recent).forEach((n) => push(n.id));
  return out;
}

function setZoom(z) { S.zoom = Math.round(z * 100) / 100; layoutBoard(); }

function fitZoom() {
  const n = visibleNodes().length;
  const W = el.board.clientWidth, H = el.board.clientHeight - FOOT;
  let z = 1;
  while (z > 0.55 && grid(W / z, H / z).length < n) z -= 0.05;
  setZoom(z);
}

function layoutBoard() {
  if (el.board.hidden || !el.board.clientWidth) return;
  const nodes = visibleNodes();
  const W = el.board.clientWidth, H = el.board.clientHeight - FOOT;
  const z = S.zoom, vw = W / z, vh = H / z;
  Object.assign(el.layer.style, { width: `${vw}px`, height: `${vh}px`, transform: z === 1 ? '' : `scale(${z})` });

  if (!nodes.length) {
    el.boardMsg.hidden = false;
    fill(el.boardMsg, centreEmpty());
    for (const c of [...el.layer.children]) if (c !== el.lines) c.remove();
    el.lines.replaceChildren();
    el.hiddenTag.hidden = true;
    el.legend.hidden = W < 680;
    return;
  }
  el.boardMsg.hidden = true;

  const cells = grid(vw, vh);
  const edges = S.graph?.edges || [];
  const ordered = order(nodes, edges);
  // Each node takes the free cell closest to the neighbours already on the board (or, with
  // none there, the free cell closest to the middle). Cells are in a fixed order, so it's stable.
  const placed = new Map();
  const free = cells.slice();
  const mx = vw / 2, my = vh / 2;
  const links = new Map();
  for (const e of edges) {
    for (const [x, y] of [[e.a, e.b], [e.b, e.a]]) { if (!links.has(x)) links.set(x, []); links.get(x).push(y); }
  }
  for (const n of ordered.slice(0, cells.length)) {
    const near = (links.get(n.id) || []).map((id) => placed.get(id)?.cell).filter(Boolean);
    let best = 0;
    if (near.length) {
      let bestCost = Infinity;
      free.forEach((c, i) => {
        const cost = near.reduce((s, p) => s + Math.hypot(c.cx - p.cx, c.cy - p.cy), 0) + 0.25 * Math.hypot(c.cx - mx, c.cy - my);
        if (cost < bestCost - 0.01) { bestCost = cost; best = i; }
      });
    }
    placed.set(n.id, { node: n, cell: free.splice(best, 1)[0] });
  }
  const hidden = ordered.length - placed.size;

  el.hiddenTag.hidden = !hidden;
  el.hiddenTag.textContent = `${placed.size} of ${ordered.length} shown`;
  // The legend goes when the row is too narrow for it (the list is the board's twin).
  el.legend.hidden = W - 28 - 144 - 12 - (hidden ? 150 : 0) < 470;

  // Cards: reuse elements by id so a new selection slides into place.
  const old = new Map([...el.layer.querySelectorAll('[data-id]')].map((c) => [Number(c.dataset.id), c]));
  for (const c of el.layer.querySelectorAll('.rel')) c.remove();
  for (const { node, cell } of placed.values()) {
    let card = old.get(node.id);
    old.delete(node.id);
    if (!card || card.dataset.kind !== node.kind) { card?.remove(); card = makeCard(node); el.layer.append(card); }
    const on = node.id === S.sel;
    card.classList.toggle('sel', on);
    card.setAttribute('aria-pressed', String(on));
    if (node.kind === 'event') { card.style.left = `${cell.x}px`; card.style.top = `${cell.cy}px`; } else {
      card.style.left = `${cell.x}px`; card.style.top = `${cell.y}px`;
    }
  }
  for (const c of old.values()) c.remove();

  // Lines between placed nodes; the ones touching the selection are ice.
  const NS = 'http://www.w3.org/2000/svg';
  el.lines.setAttribute('viewBox', `0 0 ${vw} ${vh}`);
  el.lines.setAttribute('width', vw);
  el.lines.setAttribute('height', vh);
  el.lines.replaceChildren();
  const tags = [];
  for (const e of edges) {
    const a = placed.get(e.a), b = placed.get(e.b);
    if (!a || !b) continue;
    const on = e.a === S.sel || e.b === S.sel;
    const p = document.createElementNS(NS, 'path');
    p.setAttribute('d', `M${a.cell.cx} ${a.cell.cy}L${b.cell.cx} ${b.cell.cy}`);
    if (on) p.setAttribute('class', 'on');
    el.lines.append(p);
    if (e.predicate) {
      const t = h(`span.tag.rel${on ? '.on' : ''}`, { style: { left: `${(a.cell.cx + b.cell.cx) / 2}px`, top: `${(a.cell.cy + b.cell.cy) / 2}px` } }, e.predicate);
      el.layer.append(t);
      tags.push(t);
    }
  }
  // A tag that would sit under a card (or another tag) is dropped: the detail panel lists every
  // connection anyway.
  requestAnimationFrame(() => {
    const rects = [...placed.values()].map(({ node, cell }) => node.kind === 'event'
      ? { x1: cell.x, y1: cell.cy - 40, x2: cell.x + CW, y2: cell.cy + 40 }
      : { x1: cell.x, y1: cell.y, x2: cell.x + CW, y2: cell.y + CH });
    for (const t of tags) {
      const w = t.offsetWidth, hh = t.offsetHeight;
      const x = parseFloat(t.style.left) - w / 2, y = parseFloat(t.style.top) - hh / 2;
      const r = { x1: x - 4, y1: y - 4, x2: x + w + 4, y2: y + hh + 4 };
      const hit = rects.some((c) => r.x1 < c.x2 && r.x2 > c.x1 && r.y1 < c.y2 && r.y2 > c.y1);
      t.hidden = hit || r.x1 < 0 || r.x2 > vw || r.y1 < 0 || r.y2 > vh;
      if (!t.hidden) rects.push(r);
    }
  });
}

function makeCard(node) {
  const label = node.label || 'Unnamed';
  if (node.kind === 'event') {
    return h('button.note', {
      type: 'button', dataset: { id: node.id, kind: node.kind }, style: { width: `${CW}px` },
      'aria-label': `${label}, ${whenWords(node.first_seen ?? node.last_seen)}`, onclick: () => select(node.id),
    }, icon('clock'), h('span', null, h('span.num', null, when(node.first_seen ?? node.last_seen)), h('span.nl', null, label)));
  }
  const thumb = h('span.thumb', { 'aria-hidden': 'true' });
  if (node.frame_id == null) { thumb.classList.add('none'); thumb.append(icon(KIND_ICON[node.kind] || 'cube', 'lg')); } else setFrame(thumb, node.frame_id);
  return h('button.card', {
    type: 'button', dataset: { id: node.id, kind: node.kind },
    'aria-label': `${label}, last seen ${whenWords(node.last_seen)}`, onclick: () => select(node.id),
  }, thumb, h('span.cap', null, h('b', null, label), h('span.num', null, when(node.last_seen))));
}

// ── The selected item (right) ────────────────────────────────────────────────
async function loadDetail() {
  const id = S.sel;
  if (id == null) { S.detail = null; renderDetail(); return; }
  if (S.detail?.thing?.id !== id) { S.detail = { pending: true, id }; renderDetail(); }
  const res = await api.thing(id);
  if (S.sel !== id) return;
  S.detail = res?.ok === false ? { why: res.why, id } : res;
  renderDetail();
}

function renderDetail() {
  const d = S.detail;
  const head = (title, kind) => h('div.panel-h', null, h('h2.h2', { id: 'cf-detail-h' }, title), kind ? h('span.tag', null, kind) : null);
  if (!d) {
    fill(el.detail, head('Nothing selected'), empty('detective', null,
      S.items && !S.items.length ? 'Nothing to look at yet.' : 'Pick something on the board or in the list.', 'fill'));
    return;
  }
  const known = findNode(d.id ?? d.thing?.id);
  if (d.pending) {
    const e = empty('circle-notch', null, 'Opening the file…', 'fill');
    e.querySelector('svg')?.classList.add('spin');
    fill(el.detail, head(known?.label || 'Loading', known?.kind), e);
    return;
  }
  if (d.why) {
    fill(el.detail, head(known?.label || 'Not found', known?.kind), empty('warning-circle', 'Couldn’t open this', d.why, 'fill'));
    return;
  }
  const t = d.thing || known || {};
  const label = t.label || 'Unnamed';

  const big = h('div.thumb.big', { role: 'img', 'aria-label': [label, t.place, whenWords(t.last_seen)].filter(Boolean).join(', ') });
  if (t.frame_id == null) { big.classList.add('none'); big.append(icon(KIND_ICON[t.kind] || 'cube', 'lg')); } else setFrame(big, t.frame_id);

  const sightings = (d.sightings || []).slice(0, 4);
  const strip = sightings.length ? h('div.strip', { 'aria-label': 'Other sightings' }, sightings.map((s) => {
    const th = h('div.thumb', { role: 'img', 'aria-label': [s.caption || s.label, whenWords(s.ts)].filter(Boolean).join(', ') });
    if (s.frame_id == null) { th.classList.add('none'); th.append(icon('image', 'sm')); } else setFrame(th, s.frame_id);
    return h('figure', null, th, h('figcaption.num', null, when(s.ts)));
  })) : null;

  const kv = h('dl.kv', null,
    h('dt', null, 'First seen'), h('dd.num', null, t.first_seen != null ? when(t.first_seen) : '–'),
    h('dt', null, 'Last seen'), h('dd', null, t.last_seen != null ? whenWords(t.last_seen) : '–'),
    t.kind !== 'event' ? [h('dt', null, 'Seen'), h('dd', null, num(t.count ?? 0), ` ${(t.count ?? 0) === 1 ? 'time' : 'times'}`)] : null,
    t.place ? [h('dt', null, 'Usually'), h('dd', null, t.place)] : null);

  const conns = d.connections || [];
  const conn = h('div.conn', null, h('h3.label', null, 'Connections'),
    conns.length ? conns.slice(0, 3).map((c) => {
      const o = c.other || {};
      const th = h('span.thumb', { 'aria-hidden': 'true' });
      if (o.frame_id == null) { th.classList.add('none'); th.append(icon(KIND_ICON[o.kind] || 'cube', 'sm')); } else setFrame(th, o.frame_id);
      return h('button.c', { type: 'button', onclick: () => { if (o.id != null) select(o.id); } },
        h('span.pred', null, c.predicate || ''), th, h('b', null, o.label || 'Unnamed'), c.note ? h('span.num', null, c.note) : null);
    }) : h('p.dim.none-yet', null, 'No connections yet.'),
    conns.length > 3 ? h('p.dim.more', null, `and ${conns.length - 3} more`) : null);

  const forget = h('button.btn.quiet.danger', { type: 'button' }, 'Forget');
  let armed = 0;
  forget.addEventListener('click', async () => {
    if (!armed) {
      forget.textContent = 'Forget for good?';
      armed = setTimeout(() => { armed = 0; forget.textContent = 'Forget'; }, 4000);
      return;
    }
    clearTimeout(armed);
    armed = 0;
    const res = await act(forget, () => api.forgetThing(t.id), `Forgot the ${label.toLowerCase()} and its pictures.`);
    if (res) { S.sel = null; S.detail = null; load(); }
  });
  const ask = h('button.btn.primary', { type: 'button', onclick: async (e) => {
    if (await act(e.currentTarget, () => api.say(`What do you know about the ${label}?`))) ctx.go('drive');
  } }, 'Ask Noir about it');
  const go = h('button.btn', { type: 'button', onclick: async (e) => {
    if (await act(e.currentTarget, () => api.say(`Go to the ${label}.`))) ctx.go('drive');
  } }, 'Go there');

  fill(el.detail, head(label, t.kind),
    h('div.panel-b', null, big, strip, kv, conn,
      d.note ? h('p.said', null, `“${d.note}”`) : null,
      h('div.actions', null, ask, t.kind === 'event' ? null : go, forget)));
}

// ── Small helpers ────────────────────────────────────────────────────────────
function capital(s) { return s ? s.charAt(0).toUpperCase() + s.slice(1) : s; }
function clockOf(ts) { const d = new Date(ts * 1000); return `${String(d.getHours()).padStart(2, '0')}:${String(d.getMinutes()).padStart(2, '0')}`; }
function dayLabel(ts) {
  const start = new Date(); start.setHours(0, 0, 0, 0);
  const t = ts * 1000;
  if (t >= start.getTime()) return 'Today';
  if (t >= start.getTime() - 86400000) return 'Yesterday';
  return new Date(t).toLocaleDateString('en-GB', { weekday: 'long', day: 'numeric', month: 'long' });
}
