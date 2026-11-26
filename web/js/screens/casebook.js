// Casebook: his diary. One entry per night from GET /api/diary/days; the open entry from
// GET /api/diary?date=. Every paragraph carries ice pills for the frames it came from; a pill
// highlights those frames in the evidence strip. Rewrite, Listen and the night's numbers.

import { h, icon, fill, empty, act, setFrame, longDay, dayMonth, clock, duration, fixed, plural, isoDate, dateTs } from '../ui.js';

let ctx = null;
let el = {};
let days = [];
let date = null;        // the open entry, YYYY-MM-DD
let token = 0;          // drops answers to requests that were overtaken

export async function mount(root, c) {
  ctx = c;
  el.list = h('ul.list.scroll', { 'aria-label': 'Nights' });
  el.count = h('span.tag', null, '');
  el.rewrite = h('button.btn.wide', { type: 'button', onclick: rewrite }, icon('pencil-simple', 'sm'), h('span', null, 'Rewrite this entry'));
  el.entries = h('nav.panel.entries', { 'aria-labelledby': 'cb-entries-h' },
    h('div.panel-h', null, h('h2.h3', { id: 'cb-entries-h' }, 'Entries'), h('span.sp'), el.count),
    el.list,
    h('div.foot', null, el.rewrite,
      h('p', null, 'He writes each entry when he docks. A rewrite changes the words, never the evidence.')));

  el.entry = h('article.panel.entry', { 'aria-labelledby': 'cb-entry-h' });
  el.statsH = h('h2.h3', { id: 'cb-stats-h' }, 'That night');
  el.tiles = h('div.tiles');
  el.tlRange = h('span.num.dim.range', null, '');
  el.tl = h('div.tl-wrap.scroll');
  el.side = h('div.side', null,
    h('section.panel.stats', { 'aria-labelledby': 'cb-stats-h' }, h('div.panel-h', null, el.statsH), el.tiles),
    h('section.panel.timeline', { 'aria-labelledby': 'cb-tl-h' },
      h('div.panel-h', null, h('h2.h3', { id: 'cb-tl-h' }, 'Timeline'), h('span.sp'), el.tlRange), el.tl));

  fill(root, h('h1.sr', null, 'Casebook'), el.entries, el.entry, el.side);
}

export async function show(params = {}) {
  const my = ++token;
  if (!days.length) fill(el.list, h('li', null, empty(null, null, 'Loading…')));
  const res = await ctx.api.diaryDays();
  if (my !== token) return;
  if (res.ok === false) {
    days = [];
    renderDays();
    fill(el.list, h('li', null, empty('wifi-slash', 'Can’t load the entries', res.why)));
    showEntryMessage('wifi-slash', 'Not connected', res.why);
    return;
  }
  days = Array.isArray(res) ? res : [];
  date = params.date && days.some((d) => d.date === params.date) ? params.date : days[0]?.date ?? params.date ?? null;
  renderDays();
  if (!date) {
    ctx.setSub('casebook', 'No entries yet');
    showEntryMessage('notebook', 'No entries yet', 'He writes one each night when he docks. Nothing has been written so far.');
    renderStats(null, null);
    return;
  }
  load(date);
}

function renderDays() {
  el.count.textContent = plural(days.length, 'night');
  el.count.hidden = !days.length;
  if (!days.length) {
    fill(el.list, h('li', null, empty('notebook', null, 'No nights yet. Entries appear after his first night out.')));
  } else {
    fill(el.list, days.map((d) => h('li', null, h('button.row', {
      type: 'button', 'aria-current': d.date === date ? 'true' : null,
      onclick: () => ctx.go(`casebook?date=${d.date}`),
    }, icon(d.has_entry ? 'notebook' : 'pencil-simple', 'sm'),
    h('span.t', null, h('b', null, dayMonth(dateTs(d.date))),
      h('small', null, d.has_entry
        ? `${fixed(d.distance_m, 1)} m · ${d.new_things ?? 0} new · ${plural(d.people ?? 0, 'person', 'people')}`
        : `Not written · ${fixed(d.distance_m, 1)} m`))))));
  }
  const day = days.find((d) => d.date === date);
  el.rewrite.hidden = !date;
  el.rewrite.lastChild.textContent = day && !day.has_entry ? 'Write this entry' : 'Rewrite this entry';
}

function showEntryMessage(ic, title, text, button) {
  fill(el.entry, h('div.entry-col', null, empty(ic, title, text, 'fill'), button || null));
}

async function load(d) {
  const my = ++token;
  showEntryMessage(null, null, 'Loading the entry…');
  const res = await ctx.api.diary(d);
  if (my !== token) return;
  if (res.ok === false) {
    showEntryMessage('warning', 'Can’t open this entry', res.why);
    renderStats(null, null);
    return;
  }
  renderEntry(res);
}

function renderEntry(e) {
  const ts = dateTs(e.date || date);
  const cites = new Map((e.cites || []).map((c) => [c.n, c]));
  const timeline = e.timeline || [];
  ctx.setSub('casebook', `${dayMonth(ts)} · ${e.empty ? 'not written yet' : plural(cites.size, 'cited frame')} · ${plural(timeline.length, 'event')}`);
  renderStats(e, ts);
  renderTimeline(timeline, cites);

  if (e.empty) {
    const write = h('button.btn.primary', { type: 'button', onclick: (ev) => rewrite(ev) }, icon('pencil-simple', 'sm'), 'Write it now');
    const box = empty('notebook', 'Nothing written for this night', 'He hasn’t written this entry. He can write it now from what he saw.', 'fill');
    write.style.marginTop = '8px';
    box.append(write);
    fill(el.entry, h('div.entry-col', null, h('p.label', null, longDay(ts)), box));
    return;
  }

  const evidence = h('div.evidence', { 'aria-label': 'Evidence' });
  const figs = new Map();
  for (const c of cites.values()) {
    const thumb = setFrame(h('a.thumb', { href: ctx.api.frameUrl(c.frame_id), target: '_blank', rel: 'noopener', 'aria-label': `Open frame ${c.n}: ${c.label || ''}` }), c.frame_id);
    if (c.frame_id == null) thumb.append(icon('image'));
    const fig = h('figure', { id: `cb-ev${c.n}` }, thumb,
      h('figcaption', null, citePill(c.n, null), h('span.cap', null, c.label || ''), c.ts ? h('span.num', null, clock(c.ts)) : null));
    figs.set(c.n, fig);
    evidence.append(fig);
  }
  evidence.classList.toggle('many', cites.size > 2);
  el.figs = figs;

  const body = h('div.body', null, (e.paragraphs || []).map((p) =>
    h('p', null, p.text || '', (p.cites || []).filter((n) => cites.has(n)).map((n) => citePill(n, p.cites)))));
  if (cites.size) body.append(evidence);

  el.listen = h('button.btn.primary', { type: 'button', onclick: (ev) => act(ev.currentTarget, () => ctx.api.diaryListen(e.date || date), 'He’s reading it aloud.') },
    icon('speaker-high', 'sm'), 'Listen');
  fill(el.entry, h('div.entry-col', null,
    h('p.label', null, longDay(ts)),
    h('h2', { id: 'cb-entry-h' }, e.title || 'Untitled'),
    body,
    h('div.entry-foot', null,
      h('p', null, cites.size ? 'Every claim links to the frames it came from. Tap a number to see them.' : 'This entry cites no frames.'),
      el.listen,
      h('a.btn', { href: '#/casefile' }, icon('detective', 'sm'), 'Open in case file'))));
}

function citePill(n, group) {
  return h('button.cite', {
    type: 'button', 'aria-label': `Evidence ${n}`, 'data-n': n,
    onclick: () => highlight(group && group.length ? group : [n], n),
  }, String(n));
}

function highlight(ns, focus) {
  if (!el.figs) return;
  for (const [n, fig] of el.figs) fig.classList.toggle('on', ns.includes(n));
  el.figs.get(focus)?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
}

function renderStats(e, ts) {
  const s = e?.stats;
  const today = isoDate(Date.now() / 1000);
  el.statsH.textContent = !e ? 'That night' : (e.date || date) === today ? 'Today' : dayMonth(ts);
  if (!s) { fill(el.tiles, empty(null, null, 'No numbers for this night.')); el.tiles.classList.add('none'); return; }
  el.tiles.classList.remove('none');
  const tile = (label, value) => h('div.tile', null, h('span.label', null, label), value);
  const n = (v, unit) => h('span.num', null, v == null ? '–' : String(v), unit && v != null ? h('small', null, unit) : null);
  fill(el.tiles,
    tile('Distance', n(s.distance_m == null ? null : fixed(s.distance_m, 1), 'm')),
    tile('Awake', h('span.num', null, s.awake_s == null ? '–' : duration(s.awake_s))),
    tile('People', n(s.people)),
    tile('New things', n(s.new_things)),
    tile('Conversations', n(s.conversations)),
    tile('Battery used', n(s.battery_used == null ? null : Math.round(s.battery_used), '%')));
}

function renderTimeline(items, cites) {
  if (!items.length) {
    el.tlRange.textContent = '';
    fill(el.tl, empty(null, null, 'Nothing he noted that night.'));
    return;
  }
  const sorted = [...items].sort((a, b) => a.ts - b.ts);
  el.tlRange.textContent = `${clock(sorted[0].ts)} – ${clock(sorted.at(-1).ts)}`;
  fill(el.tl, h('ol.tl', null, sorted.map((t) => h('li', null,
    h('span.num', null, clock(t.ts)), h('span.what', null, t.text || ''),
    t.cite != null && cites.has(t.cite) ? citePill(t.cite, null) : null))));
}

async function rewrite(ev) {
  if (!date) return;
  const btns = [el.rewrite, ev?.currentTarget].filter(Boolean);
  for (const b of btns) b.setAttribute('aria-busy', 'true');
  el.rewrite.disabled = true;
  const label = el.rewrite.lastChild.textContent;
  el.rewrite.lastChild.textContent = 'Writing…';
  const my = ++token;
  const res = await ctx.api.diaryWrite(date);
  for (const b of btns) b.removeAttribute('aria-busy');
  el.rewrite.disabled = false;
  el.rewrite.lastChild.textContent = label;
  if (res.ok === false) { ctx.toast(res.why, 'warn'); return; }
  if (my !== token) return;
  const d = days.find((x) => x.date === date);
  if (d && !res.empty) { d.has_entry = true; renderDays(); }
  renderEntry(res);
}

export function hide() { token++; }
