// The camera: one /ws/video socket for the whole app, drawn to whichever canvases are attached
// (the full-window picture on Drive, the small one in the dock).
//
// Each message is 8 bytes (big-endian float64, the frame's own timestamp) and a JPEG. Decoding
// is one at a time: while one decodes, only the newest message waits, so a slow browser skips
// frames instead of queueing them. A frame older than the one on screen is dropped.

import { serverNow, wsUrl } from './api.js';
import { store } from './store.js';

const MAX_DPR = 1.5;          // canvas resolution cap: sharp enough, and cheap to draw
const STALE_S = 1.0;          // no picture newer than this = signal lost

let sock = null;
let delay = 500;
let retryTimer = 0;
let latest = null;            // {bitmap, ts}
let decoding = false;
let waiting = null;           // the newest undecoded message
let dirty = false;
let arrivals = [];            // local times of decoded frames, for fps
const targets = new Set();    // {canvas, ctx, w, h, onDraw}

function connect() {
  clearTimeout(retryTimer);
  store.set('videoConn', { state: 'connecting' });
  try {
    sock = new WebSocket(wsUrl('/ws/video'));
  } catch {
    retry();
    return;
  }
  sock.binaryType = 'arraybuffer';
  sock.onopen = () => { delay = 500; store.set('videoConn', { state: 'open' }); };
  sock.onmessage = (e) => {
    if (!(e.data instanceof ArrayBuffer) || e.data.byteLength < 9) return;
    if (decoding) { waiting = e.data; return; }
    decode(e.data);
  };
  sock.onclose = () => { sock = null; retry(); };
  sock.onerror = () => { try { sock?.close(); } catch { /* closed */ } };
}

function retry() {
  store.set('videoConn', { state: 'closed', retryIn: delay });
  retryTimer = setTimeout(connect, delay);
  delay = Math.min(delay * 2, 10000);
}

async function decode(buf) {
  decoding = true;
  try {
    const ts = new DataView(buf).getFloat64(0, false);
    if (!latest || ts > latest.ts) {
      const bitmap = await createImageBitmap(new Blob([new Uint8Array(buf, 8)], { type: 'image/jpeg' }));
      if (latest && ts <= latest.ts) {
        bitmap.close();            // a newer one beat it here
      } else {
        latest?.bitmap.close();
        latest = { bitmap, ts };
        arrivals.push(performance.now());
        dirty = true;
        schedule();
      }
    }
  } catch {
    // A broken JPEG: skip it, the next one will do.
  } finally {
    decoding = false;
    if (waiting) { const next = waiting; waiting = null; decode(next); }
  }
}

let rafPending = false;
function schedule() {
  if (rafPending) return;
  rafPending = true;
  requestAnimationFrame(draw);
}

function sizeOf(t) {
  const dpr = Math.min(devicePixelRatio || 1, MAX_DPR);
  const w = Math.max(1, Math.round(t.canvas.clientWidth * dpr));
  const h = Math.max(1, Math.round(t.canvas.clientHeight * dpr));
  if (t.canvas.width !== w || t.canvas.height !== h) { t.canvas.width = w; t.canvas.height = h; }
}

/** Where a frame of size fw×fh lands when it covers a box of cw×ch (all in CSS pixels). */
export function coverRect(cw, ch, fw = frameSize().w, fh = frameSize().h) {
  const s = Math.max(cw / fw, ch / fh);
  const w = fw * s, h = fh * s;
  return { x: (cw - w) / 2, y: (ch - h) / 2, w, h };
}

export function frameSize() {
  return latest ? { w: latest.bitmap.width, h: latest.bitmap.height } : { w: 16, h: 9 };
}

function draw() {
  rafPending = false;
  if (!latest) return;
  for (const t of targets) {
    if (!t.canvas.isConnected || t.canvas.clientWidth === 0) continue;   // hidden: skip the work
    sizeOf(t);
    const { width: cw, height: ch } = t.canvas;
    const r = coverRect(cw, ch, latest.bitmap.width, latest.bitmap.height);
    t.ctx.drawImage(latest.bitmap, r.x, r.y, r.w, r.h);
    t.onDraw?.();
  }
  dirty = false;
}

/** Draw the picture into `canvas` from now on. onDraw runs after each draw (to place boxes). */
export function attach(canvas, onDraw) {
  const t = { canvas, ctx: canvas.getContext('2d', { alpha: false }), onDraw };
  targets.add(t);
  if (latest) schedule();
  return () => targets.delete(t);
}

/** Redraw now (after a canvas becomes visible or changes size). */
export function redraw() { if (latest) { dirty = true; schedule(); } }

// Frame age and fps, five times a second, from the frame's own timestamp.
function tick() {
  const now = performance.now();
  arrivals = arrivals.filter((t) => now - t < 2000);
  const age = latest ? Math.max(0, serverNow() - latest.ts) : null;
  const fps = arrivals.length / 2;
  const ok = age != null && age <= STALE_S;
  store.set('frame', { ts: latest?.ts ?? null, age, fps, ok });
}

let started = false;
export function startVideo() {
  if (started) return;
  started = true;
  connect();
  setInterval(tick, 200);
  tick();
  addEventListener('resize', redraw);
}
