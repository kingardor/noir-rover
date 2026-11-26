// Every request in docs/API.md as a function, plus the /ws/events client.
//
// Requests never throw. On success they return the parsed JSON; on failure they return
// {ok: false, why} with the server's own sentence (or a plain one if the app can't be reached),
// so callers check `res.ok === false` and show `why` as it is.

const wsUrl = (path) => `${location.protocol === 'https:' ? 'wss' : 'ws'}://${location.host}${path}`;

async function req(method, path, body) {
  let res;
  try {
    res = await fetch(path, {
      method,
      headers: body === undefined ? {} : { 'Content-Type': 'application/json' },
      body: body === undefined ? undefined : JSON.stringify(body),
      credentials: 'same-origin',
    });
  } catch {
    return { ok: false, why: 'Can’t reach the app. Is it running?' };
  }
  let data = null;
  try { data = await res.json(); } catch { /* an empty or non-JSON answer */ }
  if (!res.ok) {
    const why = (data && (data.why || (typeof data.detail === 'string' && data.detail))) ||
      (res.status === 404 ? 'The app doesn’t know that request yet.' : `The app answered ${res.status}.`);
    return { ok: false, why, status: res.status };
  }
  return data ?? { ok: true };
}
const get = (path) => req('GET', path);
const post = (path, body = {}) => req('POST', path, body);
const q = (params) => {
  const s = new URLSearchParams();
  for (const [k, v] of Object.entries(params)) if (v != null && v !== '') s.set(k, v);
  const str = s.toString();
  return str ? `?${str}` : '';
};
const seg = encodeURIComponent;

export const failed = (res) => !res || res.ok === false;

// ── State and driving ─────────────────────────────────────────────────────
export const getState = () => get('/api/state');
export const stop = () => post('/api/stop');
export const release = () => post('/api/release');
export const cancel = () => post('/api/cancel');
export const answer = (id, allow, always = false) => post('/api/answer', { id, allow, always });
export const home = () => post('/api/home');
/** The old raw shape, for scripts: x = right, y = forward (m/s), rotate = turn units, positive left. */
export const robotMove = (x, y, rotate, duration_ms) => post('/robot/move', { x, y, rotate, duration_ms });
export const robotStop = () => post('/robot/stop');

// ── Talking ───────────────────────────────────────────────────────────────
export const say = (text) => post('/api/say', { text });
export const turns = (limit = 20) => get(`/api/turns${q({ limit })}`);
export const turn = (id) => get(`/api/turns/${seg(id)}`);
export const resetTurns = () => post('/api/turns/reset');

// ── Memory (Case file) ────────────────────────────────────────────────────
export const things = (range = 'week', kinds = 'thing,person,event') => get(`/api/memory/things${q({ range, kinds })}`);
export const graph = (range = 'week') => get(`/api/memory/graph${q({ range })}`);
export const thing = (id) => get(`/api/memory/things/${seg(id)}`);
export const search = (text) => get(`/api/memory/search${q({ q: text })}`);
export const forgetThing = (id) => post(`/api/memory/things/${seg(id)}/forget`);
/** URL of a saved frame; crop is [x1, y1, x2, y2] in fractions. */
export const frameUrl = (frameId, crop) =>
  `/api/frames/${seg(frameId)}.jpg${crop ? `?crop=${crop.map((v) => Number(v).toFixed(4)).join(',')}` : ''}`;

// ── Casebook ──────────────────────────────────────────────────────────────
export const diaryDays = () => get('/api/diary/days');
export const diary = (date) => get(`/api/diary${q({ date })}`);
export const diaryWrite = (date) => post('/api/diary/write', { date });
export const diaryListen = (date) => post('/api/diary/listen', { date });

// ── People ────────────────────────────────────────────────────────────────
export const people = () => get('/api/people');
export const introduce = (name) => post('/api/people/introduce', { name });
export const namePerson = (id, name) => post(`/api/people/${seg(id)}/name`, { name });
export const forgetPerson = (id) => post(`/api/people/${seg(id)}/forget`);

// ── Missions ──────────────────────────────────────────────────────────────
export const missions = () => get('/api/missions');
export const startMission = (name, params = {}) => post(`/api/missions/${seg(name)}/start`, params);
export const stopMission = (name) => post(`/api/missions/${seg(name)}/stop`);
export const recordRoute = (name) => post('/api/routes/record', { name });

// ── Lab and Setup ─────────────────────────────────────────────────────────
export const lab = () => get('/api/lab');
export const runEvals = () => post('/api/evals/run');
export const settings = () => get('/api/settings');
export const saveSettings = (partial) => post('/api/settings', partial);
export const setup = () => get('/api/setup');
/** retry · reconnect · speaker_test · turn_check · turn_answer {went} */
export const setupAction = (action, body = {}) => post(`/api/setup/${seg(action)}`, body);
/** Simulator only: obstacle {ahead_m} · drain {to_pct} · drop_link {seconds} · room {name} · reset */
export const simAction = (action, body = {}) => post(`/api/sim/${seg(action)}`, body);

// ── Access ────────────────────────────────────────────────────────────────
export const pairStart = () => post('/api/pair/start');
export const pair = (code) => post('/api/pair', { code });
export const pairDevices = () => get('/api/pair/devices');
export const forgetDevice = (id) => post(`/api/pair/devices/${seg(id)}/forget`);

// ── /ws/events ────────────────────────────────────────────────────────────
// One socket for the whole app. Reconnects with a growing delay; subscribers survive reconnects.

const listeners = new Map();   // type -> Set(fn); '*' gets everything
const statusFns = new Set();
let sock = null;
let delay = 500;
let retryTimer = 0;
let retryAt = 0;
let pingTimer = 0;
let rtt = null;
let status = 'connecting';
// Server time minus local time, estimated from the events' own timestamps (the smallest gap
// seen recently = clock skew plus the shortest delivery delay). Frame age uses it, so a phone
// whose clock is off still judges the picture's age right.
let offsets = [];
let offset = 0;

export const serverNow = () => Date.now() / 1000 + offset;
export const linkRtt = () => rtt;
export const eventsStatus = () => ({ state: status, retryIn: status === 'open' ? 0 : Math.max(0, retryAt - Date.now()) });

function setStatus(s) {
  status = s;
  const st = eventsStatus();
  for (const fn of statusFns) fn(st);
}

function dispatch(ev) {
  if (typeof ev.ts === 'number') {
    const now = Date.now() / 1000;
    offsets.push([now, ev.ts - now]);
    offsets = offsets.filter(([t]) => now - t < 30);
    offset = Math.max(...offsets.map(([, o]) => o));
  }
  for (const fn of listeners.get(ev.type) || []) {
    try { fn(ev); } catch (err) { console.warn('event handler failed', ev.type, err); }
  }
  for (const fn of listeners.get('*') || []) {
    try { fn(ev); } catch (err) { console.warn('event handler failed', err); }
  }
}

function connect() {
  clearTimeout(retryTimer);
  setStatus('connecting');
  try {
    sock = new WebSocket(wsUrl('/ws/events'));
  } catch {
    scheduleRetry();
    return;
  }
  sock.onopen = () => {
    delay = 500;
    setStatus('open');
    ping();
    clearInterval(pingTimer);
    pingTimer = setInterval(ping, 2000);
  };
  sock.onmessage = (e) => {
    let ev;
    try { ev = JSON.parse(e.data); } catch { return; }
    if (ev.type === 'pong') {
      if (typeof ev.t === 'number') rtt = Math.max(0, performance.now() - ev.t);
      dispatch({ type: 'pong', rtt });
      return;
    }
    dispatch(ev);
  };
  sock.onclose = () => {
    clearInterval(pingTimer);
    sock = null;
    rtt = null;
    scheduleRetry();
  };
  sock.onerror = () => { try { sock?.close(); } catch { /* already closed */ } };
}

function scheduleRetry() {
  retryAt = Date.now() + delay;
  setStatus('closed');
  retryTimer = setTimeout(connect, delay);
  delay = Math.min(delay * 2, 10000);
}

function ping() { send({ type: 'ping', t: performance.now() }); }

/** Send a JSON message on /ws/events. False if the socket isn't open. */
export function send(msg) {
  if (!sock || sock.readyState !== WebSocket.OPEN) return false;
  sock.send(JSON.stringify(msg));
  return true;
}

/** Subscribe to one event type ('*' for all). Returns an unsubscribe function. */
export function on(type, fn) {
  if (!listeners.has(type)) listeners.set(type, new Set());
  listeners.get(type).add(fn);
  return () => listeners.get(type)?.delete(fn);
}

/** Watch the socket's state: fn({state: 'connecting' | 'open' | 'closed', retryIn}). */
export function onStatus(fn) { statusFns.add(fn); fn(eventsStatus()); return () => statusFns.delete(fn); }

/** Try again now instead of waiting out the delay. */
export function reconnectNow() { if (status !== 'open') { delay = 500; connect(); } }

let started = false;
export function startEvents() { if (!started) { started = true; connect(); } }

export { wsUrl };
