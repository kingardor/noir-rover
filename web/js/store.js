// The app's shared state: what the server last told us, plus what the browser measures itself.
// One value per key; watchers run on every set. No framework, no diffing.
//
// Keys: robot ("sim" | "scout"), link, sensors, motion, voice, missions, model, settings, version,
//       conn ({state, retryIn}), videoConn, audioConn, rtt (ms), frame ({ts, age, fps, ok}),
//       latchedAt (local time Stop was seen to latch), screen, layout.

const data = new Map();
const watchers = new Map();

export const store = {
  get: (key) => data.get(key),
  set(key, value) {
    data.set(key, value);
    for (const fn of watchers.get(key) || []) {
      try { fn(value); } catch (err) { console.warn('watcher failed', key, err); }
    }
  },
  /** Merge a partial object into an object value. */
  patch(key, partial) { store.set(key, { ...(data.get(key) || {}), ...partial }); },
  /** Call fn(value) on every change; with now=true also once immediately. Returns an unsubscribe. */
  watch(key, fn, now = false) {
    if (!watchers.has(key)) watchers.set(key, new Set());
    watchers.get(key).add(fn);
    if (now) fn(data.get(key));
    return () => watchers.get(key).delete(fn);
  },
};
