// Small DOM helpers shared by every screen. Text always goes in as text nodes (h() never parses
// HTML), so nothing the model or a user wrote can turn into markup.

export const $ = (sel, root = document) => root.querySelector(sel);
export const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];

const SVG = 'http://www.w3.org/2000/svg';

/** An icon from the sprite: <svg class="i"><use href="icons.svg#name"/></svg>. */
export function icon(name, cls = '') {
  const svg = document.createElementNS(SVG, 'svg');
  svg.setAttribute('class', `i ${cls}`.trim());
  svg.setAttribute('aria-hidden', 'true');
  const use = document.createElementNS(SVG, 'use');
  use.setAttribute('href', `icons.svg#${name}`);
  svg.append(use);
  return svg;
}

/** Point an existing icon at another symbol. */
export function setIcon(svg, name) {
  svg?.querySelector('use')?.setAttribute('href', `icons.svg#${name}`);
}

/**
 * h('button.btn.primary', {onclick, 'aria-label': 'Go'}, icon('play'), 'Start')
 * Strings and numbers become text nodes; null/false children are skipped.
 */
export function h(tag, attrs, ...kids) {
  const [name, ...classes] = tag.split('.');
  const el = document.createElement(name || 'div');
  if (classes.length) el.className = classes.join(' ');
  if (attrs && (typeof attrs !== 'object' || attrs instanceof Node || Array.isArray(attrs))) {
    kids.unshift(attrs);
    attrs = null;
  }
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
    else if (k === 'class') el.className = [el.className, v].filter(Boolean).join(' ');
    else if (k === 'text') el.textContent = v;
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
    else if (k === 'dataset') Object.assign(el.dataset, v);
    else if (k in el && typeof v !== 'string' && k !== 'list') el[k] = v;
    else el.setAttribute(k, v === true ? '' : v);
  }
  append(el, kids);
  return el;
}

function append(el, kids) {
  for (const k of kids.flat(Infinity)) {
    if (k == null || k === false) continue;
    el.append(k instanceof Node ? k : document.createTextNode(String(k)));
  }
}

/** Replace an element's children. */
export function fill(el, ...kids) {
  el.replaceChildren();
  append(el, kids);
  return el;
}

/** A number in the mono face, with an optional small unit: 0.82<small>m</small>. */
export function num(value, unit, cls = '') {
  return h(`span.num${cls ? `.${cls}` : ''}`, null, String(value), unit ? h('small', null, unit) : null);
}

/** An empty state in plain words. */
export function empty(iconName, title, text, cls = '') {
  return h(`div.empty${cls ? `.${cls}` : ''}`, null, iconName ? icon(iconName) : null, title ? h('b', null, title) : null,
    text ? h('span', null, text) : null);
}

export const typing = () => {
  const el = document.activeElement;
  if (!el) return false;
  if (el.isContentEditable) return true;
  if (el.tagName === 'TEXTAREA' || el.tagName === 'SELECT') return true;
  return el.tagName === 'INPUT' && !['button', 'checkbox', 'radio', 'range', 'submit'].includes(el.type);
};

// ── Formatting: times are Unix seconds ─────────────────────────────────────
const DAY = 86400;
const pad = (n) => String(n).padStart(2, '0');
export const clock = (ts) => { const d = new Date(ts * 1000); return `${pad(d.getHours())}:${pad(d.getMinutes())}`; };
export const clockS = (ts) => { const d = new Date(ts * 1000); return `${clock(ts)}:${pad(d.getSeconds())}`; };
export const weekday = (ts) => new Date(ts * 1000).toLocaleDateString('en-GB', { weekday: 'short' });
export const dayMonth = (ts) => new Date(ts * 1000).toLocaleDateString('en-GB', { weekday: 'short', day: 'numeric', month: 'short' });
export const longDay = (ts) => new Date(ts * 1000).toLocaleDateString('en-GB', { weekday: 'long', day: 'numeric', month: 'long' });
const startOfDay = (ts) => { const d = new Date(ts * 1000); d.setHours(0, 0, 0, 0); return d.getTime() / 1000; };

/** "21:14" today, "Wed 21:40" this week, "Tue 24 Nov" before that. */
export function when(ts) {
  if (ts == null) return '';
  const today = startOfDay(Date.now() / 1000);
  if (ts >= today) return clock(ts);
  if (ts >= today - 6 * DAY) return `${weekday(ts)} ${clock(ts)}`;
  return dayMonth(ts);
}
/** "tonight 21:14" style, for sentences. */
export function whenWords(ts) {
  if (ts == null) return '';
  const today = startOfDay(Date.now() / 1000);
  if (ts >= today) return `today ${clock(ts)}`;
  if (ts >= today - DAY) return `yesterday ${clock(ts)}`;
  return when(ts);
}
/** Seconds as "1 h 50" or "12 min" or "40 s". */
export function duration(s) {
  if (s == null || !isFinite(s)) return '';
  s = Math.max(0, Math.round(s));
  if (s < 60) return `${s} s`;
  const m = Math.round(s / 60);
  if (m < 60) return `${m} min`;
  return `${Math.floor(m / 60)} h ${pad(m % 60)}`;
}
export const fixed = (v, d = 2) => (v == null || !isFinite(v) ? '–' : Number(v).toFixed(d));
export const plural = (n, one, many = `${one}s`) => `${n} ${n === 1 ? one : many}`;
/** "2024-11-26" (local) for a timestamp. */
export const isoDate = (ts) => { const d = new Date(ts * 1000); return `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())}`; };
/** A YYYY-MM-DD string as a local-midnight timestamp. */
export const dateTs = (s) => { const [y, m, d] = s.split('-').map(Number); return new Date(y, m - 1, d).getTime() / 1000; };

// ── Toasts ─────────────────────────────────────────────────────────────────
const TOAST_ICON = { info: 'info', warn: 'warning', bad: 'warning-circle' };
export function toast(text, level = 'info', ms = 6000) {
  const box = document.getElementById('toasts');
  if (!box || !text) return;
  const t = h(`div.toast.${level}`, { role: level === 'bad' ? 'alert' : 'status' }, icon(TOAST_ICON[level] || 'info'),
    h('p', null, text),
    h('button.ghost', { 'aria-label': 'Dismiss', onclick: () => t.remove() }, icon('x', 'sm')));
  box.append(t);
  while (box.children.length > 4) box.firstElementChild.remove();
  setTimeout(() => t.remove(), ms);
}

/**
 * Run an API call from a button: busy while it runs, `why` as a toast if it fails.
 * Returns the result, or null if it failed.
 */
export async function act(button, call, okText) {
  if (button) { button.setAttribute('aria-busy', 'true'); button.disabled = true; }
  try {
    const res = await call();
    if (res && res.ok === false) { toast(res.why || 'That didn’t work.', 'warn'); return null; }
    if (okText) toast(okText);
    return res;
  } finally {
    if (button) { button.removeAttribute('aria-busy'); button.disabled = false; }
  }
}

// ── A small popover menu ───────────────────────────────────────────────────
let openMenu = null;
export function closeMenu() { openMenu?.remove(); openMenu = null; }
/**
 * Show a list of choices under `anchor`. items: [{value, label, checked?, icon?}] or a node.
 * `onPick(value)` runs when one is chosen.
 */
export function menu(anchor, items, onPick, title) {
  closeMenu();
  const m = h('div.menu', { role: 'menu' }, title ? h('div.menu-h.label', null, title) : null,
    Array.isArray(items) ? items.map((it) => h('button', {
      role: 'menuitemradio', 'aria-checked': String(!!it.checked),
      onclick: () => { closeMenu(); onPick(it.value); },
    }, it.icon ? icon(it.icon, 'sm') : null, it.label)) : items);
  document.body.append(m);
  const r = anchor.getBoundingClientRect();
  const mw = m.offsetWidth, mh = m.offsetHeight;
  let left = Math.min(r.left, innerWidth - mw - 8);
  let top = r.bottom + 6;
  if (top + mh > innerHeight - 8) top = Math.max(8, r.top - mh - 6);
  m.style.left = `${Math.max(8, left)}px`;
  m.style.top = `${top}px`;
  openMenu = m;
  m.querySelector('button')?.focus();
  return m;
}
document.addEventListener('pointerdown', (e) => { if (openMenu && !openMenu.contains(e.target)) closeMenu(); }, true);
document.addEventListener('keydown', (e) => { if (e.key === 'Escape' && openMenu) { closeMenu(); } }, true);

/** A frame from /api/frames as a background image on `el` (or a plain tile when there is none). */
export function setFrame(el, frameId, crop) {
  if (frameId == null) { el.classList.add('none'); el.style.backgroundImage = ''; return el; }
  el.classList.remove('none');
  const q = crop ? `?crop=${crop.map((v) => Number(v).toFixed(4)).join(',')}` : '';
  el.style.backgroundImage = `url("/api/frames/${encodeURIComponent(frameId)}.jpg${q}")`;
  return el;
}
