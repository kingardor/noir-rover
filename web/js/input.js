// Driving input: keys, a gamepad and the phone's thumb sticks, merged and sent as
// {type: "drive", forward, right, turn_left} (each -1..1) at 30 Hz while anything is held.
// When everything is let go we simply stop sending: the server's 0.4 s hold stops the wheels.
//
// Keys are matched by physical position (event.code), so WASD works on any layout. They are
// ignored while you type, and all released when the window loses focus, is hidden or unloads
// (the old dashboard kept driving after the window lost focus).

import { send } from './api.js';
import { store } from './store.js';
import { typing } from './ui.js';

const RATE_MS = 1000 / 30;
const DEAD = 0.08;            // stick dead zone, from the controller driver

const KEYS = {
  KeyW: ['forward', 1], KeyS: ['forward', -1],
  KeyD: ['right', 1], KeyA: ['right', -1],
  KeyQ: ['turn_left', 1], KeyE: ['turn_left', -1],
};

const held = new Set();       // codes held down
const sticks = new Map();     // name -> {forward, right, turn_left} (touch sticks)
let pad = { forward: 0, right: 0, turn_left: 0 };
let padName = null;
let padStopLatch = false;     // a face button stays pressed: don't send Stop every frame
let enabled = false;          // Drive is showing
let timer = 0;
let onStop = () => {};

/** Why driving is off right now, or '' when it's allowed. */
export function blockedReason() {
  if (!store.get('frame')?.ok) return 'picture';
  if (store.get('motion')?.latched) return 'stopped';
  if (store.get('conn')?.state !== 'open') return 'offline';
  return '';
}

function vector() {
  const v = { forward: 0, right: 0, turn_left: 0 };
  for (const code of held) { const [axis, sign] = KEYS[code]; v[axis] += sign; }
  for (const s of [pad, ...sticks.values()]) { v.forward += s.forward; v.right += s.right; v.turn_left += s.turn_left; }
  for (const k of Object.keys(v)) v[k] = Math.max(-1, Math.min(1, Math.round(v[k] * 1000) / 1000));
  return v;
}
const active = (v) => v.forward !== 0 || v.right !== 0 || v.turn_left !== 0;

function tick() {
  pollPad();
  const v = vector();
  store.set('driveInput', v);
  if (!active(v)) { stopLoop(); return; }
  if (!enabled || blockedReason()) return;
  send({ type: 'drive', ...v });
}

function startLoop() {
  if (timer) return;
  tick();
  timer = setInterval(tick, RATE_MS);
}
function stopLoop() { clearInterval(timer); timer = 0; }

/** Forget everything held (blur, hidden, Stop). */
export function releaseAll() {
  held.clear();
  sticks.clear();
  pad = { forward: 0, right: 0, turn_left: 0 };
  store.set('driveInput', vector());
  store.set('keysHeld', new Set(held));
}

/** Drive is visible (true) or not. Input elsewhere doesn't drive. */
export function setEnabled(on) {
  enabled = on;
  if (!on) releaseAll();
}

/** A touch stick moved: name is 'move' or 'turn'; values -1..1. Zero = let go. */
export function setStick(name, v) {
  if (!v || (!v.forward && !v.right && !v.turn_left)) sticks.delete(name);
  else sticks.set(name, { forward: v.forward || 0, right: v.right || 0, turn_left: v.turn_left || 0 });
  if (sticks.size) startLoop();
  else store.set('driveInput', vector());
}

// ── Gamepad: left stick moves, right stick X turns, any face button is Stop ──
function dz(x) { return Math.abs(x) < DEAD ? 0 : (x - Math.sign(x) * DEAD) / (1 - DEAD); }
function pollPad() {
  const pads = navigator.getGamepads ? [...navigator.getGamepads()].filter(Boolean) : [];
  const p = pads[0];
  const name = p ? shortName(p.id) : null;
  if (name !== padName) { padName = name; store.set('pad', name); }
  if (!p) { pad = { forward: 0, right: 0, turn_left: 0 }; return; }
  const face = [0, 1, 2, 3].some((i) => p.buttons[i]?.pressed);
  if (face && !padStopLatch) { padStopLatch = true; onStop(); }
  if (!face) padStopLatch = false;
  pad = { forward: -dz(p.axes[1] || 0), right: dz(p.axes[0] || 0), turn_left: -dz(p.axes[2] || 0) };
}
function shortName(id) {
  if (/dualsense|054c.*0ce6/i.test(id)) return 'DualSense';
  if (/dualshock|054c/i.test(id)) return 'DualShock';
  if (/xbox|045e/i.test(id)) return 'Xbox controller';
  return 'Controller';
}
// Poll the pad slowly while idle so a stick push or a face button is noticed.
setInterval(() => { if (!timer) { pollPad(); if (active(pad) && enabled) startLoop(); } }, 100);

// ── Keys ──────────────────────────────────────────────────────────────────
addEventListener('keydown', (e) => {
  if (!enabled || !(e.code in KEYS) || typing() || e.metaKey || e.ctrlKey || e.altKey) return;
  e.preventDefault();
  if (held.has(e.code)) return;
  held.add(e.code);
  store.set('keysHeld', new Set(held));
  startLoop();
});
addEventListener('keyup', (e) => {
  if (!held.delete(e.code)) return;
  store.set('keysHeld', new Set(held));
  store.set('driveInput', vector());
});
addEventListener('blur', releaseAll);
addEventListener('pagehide', releaseAll);
document.addEventListener('visibilitychange', () => { if (document.hidden) releaseAll(); });

/** What Stop should do when a pad face button is pressed. */
export function onPadStop(fn) { onStop = fn; }
