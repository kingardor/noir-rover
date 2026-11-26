// Microphone in, his voice out, over one /ws/audio socket (the sister project's approach).
//
// - The AudioContext is created inside the first click or key press anywhere on the page, so
//   the browser lets his voice play even if you only ever type.
// - The mic goes through mic-worklet.js, which resamples to 16 kHz int16 and posts 512-sample
//   frames. Once you've allowed it, the mic streams continuously (so the wake word works) and
//   hold-to-talk sends {type: "ptt", down} around what you say.
// - His sentences arrive as {type: "audio", id, seq, sample_rate} then one WAV per sentence, and
//   {type: "audio_end", id}. They're decoded and played strictly in order. Pressing talk or Stop
//   cuts him off: the current sentence stops and the rest of that answer is dropped.

import { wsUrl } from './api.js';
import { store } from './store.js';

let ctx = null;
let out = null;             // gain node for his voice
let volume = 0.8;
let muted = localStorage.getItem('noir.muted') === '1';

let sock = null;
let delay = 500;
let header = null;          // the JSON header the next binary chunk belongs to

// Playback queue: answers in the order they started, sentences in seq order within each.
const answers = new Map();  // id -> {next, buffers: Map(seq -> AudioBuffer), pending, ended}
const order = [];
const cut = new Set();      // ids we were told to drop
let current = null;         // the AudioBufferSourceNode playing now

let mic = { state: 'off' }; // off | asking | on | blocked
let micStream = null;
let pttHeld = false;

const setMic = (state) => { mic = { state }; store.set('mic', mic); };

/** Create (or wake) the AudioContext. Must run inside a user gesture the first time. */
export function ensureContext() {
  if (!ctx) {
    try {
      ctx = new AudioContext();
      out = ctx.createGain();
      out.connect(ctx.destination);
      applyGain();
    } catch {
      ctx = null;
      return null;
    }
  }
  if (ctx.state === 'suspended') ctx.resume().catch(() => {});
  return ctx;
}

function applyGain() { if (out) out.gain.value = muted ? 0 : volume; }

/** Settings volume, 0..1 (a value above 1 is read as a percentage). */
export function setVolume(v) {
  if (v == null || !isFinite(v)) return;
  volume = v > 1 ? v / 100 : v;
  applyGain();
}
export function setMuted(m) {
  muted = !!m;
  localStorage.setItem('noir.muted', muted ? '1' : '0');
  applyGain();
  store.set('muted', muted);
}
export const isMuted = () => muted;

// ── Socket ──────────────────────────────────────────────────────────────────
function connect() {
  store.set('audioConn', { state: 'connecting' });
  try {
    sock = new WebSocket(wsUrl('/ws/audio'));
  } catch {
    retry();
    return;
  }
  sock.binaryType = 'arraybuffer';
  sock.onopen = () => {
    delay = 500;
    store.set('audioConn', { state: 'open' });
    if (pttHeld) sendJson({ type: 'ptt', down: true });
  };
  sock.onmessage = (e) => {
    if (typeof e.data === 'string') {
      let m;
      try { m = JSON.parse(e.data); } catch { return; }
      if (m.type === 'audio') header = m;
      else if (m.type === 'audio_end') endAnswer(m.id);
      return;
    }
    const h = header;
    header = null;
    if (h) chunk(h, e.data);
  };
  sock.onclose = () => { sock = null; header = null; retry(); };
  sock.onerror = () => { try { sock?.close(); } catch { /* closed */ } };
}
function retry() {
  store.set('audioConn', { state: 'closed', retryIn: delay });
  setTimeout(connect, delay);
  delay = Math.min(delay * 2, 10000);
}
function sendJson(m) { if (sock?.readyState === WebSocket.OPEN) sock.send(JSON.stringify(m)); }

// ── His voice ─────────────────────────────────────────────────────────────
function answer(id) {
  if (!answers.has(id)) {
    answers.set(id, { next: 0, buffers: new Map(), pending: 0, ended: false });
    order.push(id);
  }
  return answers.get(id);
}

async function chunk(h, wav) {
  if (cut.has(h.id) || !ensureContextQuietly()) return;
  const a = answer(h.id);
  a.pending++;
  try {
    const buf = await ctx.decodeAudioData(wav.slice(0));
    if (!cut.has(h.id)) a.buffers.set(h.seq ?? a.buffers.size, buf);
  } catch {
    // An undecodable sentence: skip it rather than stall the rest.
    a.buffers.set(h.seq ?? a.buffers.size, null);
  } finally {
    a.pending--;
    pump();
  }
}

// Before any gesture the browser won't play sound; don't create a context it would refuse.
function ensureContextQuietly() { return ctx; }

function endAnswer(id) {
  if (!answers.has(id)) return;
  answers.get(id).ended = true;
  pump();
}

function pump() {
  if (current) return;
  while (order.length) {
    const id = order[0];
    const a = answers.get(id);
    if (a.buffers.has(a.next)) {
      const buf = a.buffers.get(a.next);
      a.buffers.delete(a.next);
      a.next++;
      if (!buf) continue;
      play(buf);
      return;
    }
    // Nothing more coming for this answer: on to the next one.
    if (a.ended && a.pending === 0 && a.buffers.size === 0) { order.shift(); answers.delete(id); continue; }
    if (a.ended && a.pending === 0 && a.buffers.size) { a.next = Math.min(...a.buffers.keys()); continue; }
    return;   // waiting for the next sentence of this answer
  }
  store.set('playing', false);
}

function play(buf) {
  const src = ctx.createBufferSource();
  src.buffer = buf;
  src.connect(out);
  src.onended = () => { if (current === src) { current = null; pump(); } };
  current = src;
  store.set('playing', true);
  src.start();
}

/** Cut him off: stop the sentence playing now and drop the rest of everything queued. */
export function cutOff() {
  for (const id of order) cut.add(id);
  order.length = 0;
  answers.clear();
  if (current) {
    const c = current;
    current = null;
    try { c.stop(); } catch { /* already stopped */ }
  }
  store.set('playing', false);
}

// ── The microphone ──────────────────────────────────────────────────────────
async function startMic() {
  if (mic.state === 'on') return true;
  if (mic.state === 'asking') return false;
  if (!navigator.mediaDevices?.getUserMedia) { setMic('blocked'); return false; }
  if (!ensureContext()) { setMic('blocked'); return false; }
  setMic('asking');
  try {
    micStream = await navigator.mediaDevices.getUserMedia({
      audio: { echoCancellation: true, noiseSuppression: true, autoGainControl: true, channelCount: 1 },
    });
    await ctx.audioWorklet.addModule('mic-worklet.js');
    const src = ctx.createMediaStreamSource(micStream);
    const node = new AudioWorkletNode(ctx, 'mic-frames');
    node.port.onmessage = (e) => { if (sock?.readyState === WebSocket.OPEN) sock.send(e.data); };
    // Keep the worklet in a pulled graph without making any sound.
    const silent = ctx.createGain();
    silent.gain.value = 0;
    src.connect(node).connect(silent).connect(ctx.destination);
    setMic('on');
    return true;
  } catch {
    micStream?.getTracks().forEach((t) => t.stop());
    micStream = null;
    setMic('blocked');
    return false;
  }
}

/** Start talking: cuts him off, turns the mic on if needed, tells the server. */
export async function pttDown() {
  ensureContext();
  cutOff();
  if (pttHeld) return;
  pttHeld = true;
  store.set('ptt', true);
  if (mic.state !== 'on') {
    const ok = await startMic();
    if (!ok || !pttHeld) return;
  }
  sendJson({ type: 'ptt', down: true });
}
export function pttUp() {
  if (!pttHeld) return;
  pttHeld = false;
  store.set('ptt', false);
  sendJson({ type: 'ptt', down: false });
}

let started = false;
export function startVoice() {
  if (started) return;
  started = true;
  setMic('off');
  store.set('muted', muted);
  store.set('playing', false);
  connect();
  // The first gesture anywhere creates the AudioContext, so his voice may play.
  const first = () => { if (ensureContext()) { removeEventListener('pointerdown', first, true); removeEventListener('keydown', first, true); } };
  addEventListener('pointerdown', first, true);
  addEventListener('keydown', first, true);
}
