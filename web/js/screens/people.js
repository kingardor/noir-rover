// People: faces he knows, strangers he has seen, and a guided "Introduce someone".
// Data from GET /api/people; names via /api/people/{id}/name, forgetting via .../forget,
// capture via POST /api/people/introduce, and the threshold and greeting via POST /api/settings.

import { h, icon, fill, empty, act, setFrame, when, plural, fixed } from '../ui.js';

let ctx = null;
let el = {};
let data = { people: [], recent: [], threshold: null, greet: null };
let filter = 'all';
let query = '';
let faces = [];               // who is in view now, from `faces` events
let capture = { captured: 0, wanted: 0, name: '' };
let token = 0;

export async function mount(root, c) {
  ctx = c;

  // ── Tool row ──
  el.find = h('input', { placeholder: 'Find a person', 'aria-label': 'Find a person', type: 'search',
    oninput: (e) => { query = e.target.value.trim().toLowerCase(); renderCards(); } });
  el.seg = h('div.seg.plain', { role: 'group', 'aria-label': 'Show' });
  const intro = h('button.btn.primary', { type: 'button', onclick: focusIntro }, icon('plus'), 'Introduce someone');
  const tools = h('div.tools', null, h('label.field', null, icon('magnifying-glass', 'sm'), el.find), el.seg, intro);

  // ── Cards and recent sightings ──
  el.cards = h('section.people.scroll', { 'aria-label': 'People' });
  el.recentNote = h('span.dim.when', null, '');
  el.strip = h('ol.strip');
  const sightings = h('section.panel.sightings', { 'aria-labelledby': 'pp-sight-h' },
    h('div.panel-h', null, icon('clock-counter-clockwise'), h('h2.h2', { id: 'pp-sight-h' }, 'Recent sightings'), h('span.sp'), el.recentNote),
    el.strip);

  // ── Introduce someone ──
  el.canvas = h('canvas.cam-canvas', { 'aria-hidden': 'true' });
  el.box = h('div.box.person', { hidden: true });
  el.faceTag = h('span.tagline', null, icon('scan', 'sm'), h('span', null, 'No face in view'));
  el.cam = h('div.cam', { role: 'img', 'aria-label': 'Live camera' }, el.canvas, el.box, el.faceTag);
  el.camChip = h('span.chip', null, icon('camera'), h('span', null, 'Camera'));
  el.name = h('input', { 'aria-label': 'Name', placeholder: 'Their name', maxlength: 40, autocomplete: 'off',
    oninput: () => renderSteps(), onkeydown: (e) => { if (e.key === 'Enter') remember(); } });
  el.st1 = h('li.st');
  el.st2 = h('li.st');
  el.st3 = h('li.st');
  el.angles = h('span.track.ice', { role: 'progressbar', 'aria-label': 'Angles captured', 'aria-valuemin': '0' }, h('i'));
  el.anglesText = h('span.num', null, '');
  el.remember = h('button.btn.primary.wide', { type: 'button', onclick: remember }, icon('check'), h('span', null, 'Remember this face'));

  el.thrNum = h('span.num', null, '–');
  el.thr = h('input.range', { type: 'range', min: '0', max: '1', step: '0.01', 'aria-label': 'How sure he must be',
    oninput: () => { setThrUi(+el.thr.value); renderCards(); },
    onchange: () => saveSetting({ face_threshold: +el.thr.value }) });
  el.greet = h('button.set-row', { type: 'button', role: 'switch', 'aria-checked': 'false', onclick: toggleGreet },
    h('span', null, 'Greet people he knows'), h('span.sp'), h('span.dim.state', null, 'Off'), h('span.switch', { 'aria-hidden': 'true' }));

  const introPanel = h('aside.panel.intro', { 'aria-labelledby': 'pp-intro-h' },
    h('div.panel-h', null, icon('user-focus'), h('h2.h2', { id: 'pp-intro-h' }, 'Introduce someone'), h('span.sp'), el.camChip),
    h('div.intro-b.scroll', null,
      el.cam,
      h('ol.steps', null, el.st1, el.st2, el.st3),
      el.remember,
      h('div.settings', null,
        h('label.set-row', null, h('span', null, 'How sure he must be'), el.thr, el.thrNum),
        el.greet),
      h('p.privacy', null, icon('lock-simple', 'sm'),
        h('span', null, 'Faces stay on this computer. Forget deletes the photos and the match data.'))));
  el.intro = introPanel;

  fill(root, h('h1.sr', null, 'People'),
    h('div.left', null, tools, el.cards, sightings),
    introPanel);

  ctx.video.attach(el.canvas, placeFace);
  ctx.store.watch('faces', (snapshot) => {
    faces = snapshot?.faces || [];
    placeFace();
    renderSteps();
  }, true);
  ctx.store.watch('frame', renderCam, true);
  renderSteps();
}

export async function show() {
  const my = ++token;
  if (!data.people.length) fill(el.cards, empty(null, null, 'Loading…', 'fill'));
  const res = await ctx.api.people();
  if (my !== token) return;
  if (res.ok === false) {
    data = { people: [], recent: [], threshold: null, greet: null };
    fill(el.cards, empty('wifi-slash', 'Can’t load people', res.why, 'fill'));
    fill(el.strip, h('li.none', null, empty(null, null, 'Nothing to show until the app answers.')));
    renderSeg();
    ctx.setSub('people', 'Not connected');
    return;
  }
  data = { people: res.people || [], recent: res.recent || [], threshold: res.threshold ?? null, greet: res.greet ?? null };
  setThrUi(data.threshold);
  setGreetUi(data.greet);
  renderSeg();
  renderCards();
  renderRecent();
  const known = data.people.filter((p) => p.known).length;
  const strangers = data.people.length - known;
  ctx.setSub('people', data.people.length ? `${known} known · ${plural(strangers, 'stranger')}` : 'Nobody yet');
  ctx.video.redraw();
}

export function hide() { token++; }

// ── Tool row ──────────────────────────────────────────────────────────────
function renderSeg() {
  const known = data.people.filter((p) => p.known).length;
  const opts = [['known', 'Known', known], ['strangers', 'Strangers', data.people.length - known], ['all', 'All', null]];
  fill(el.seg, opts.map(([v, label, n]) => h('button', {
    type: 'button', 'aria-pressed': String(filter === v),
    onclick: () => { filter = v; renderSeg(); renderCards(); },
  }, label, n != null ? h('span.num', null, String(n)) : null)));
}

function focusIntro() {
  el.intro.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
  el.name.focus();
}

// ── Cards ─────────────────────────────────────────────────────────────────
function shown() {
  return data.people.filter((p) => {
    if (filter === 'known' && !p.known) return false;
    if (filter === 'strangers' && p.known) return false;
    if (!query) return true;
    const name = (p.name || (p.known ? '' : 'unknown stranger')).toLowerCase();
    return name.includes(query);
  });
}

function renderCards() {
  if (!data.people.length) {
    fill(el.cards, empty('users', 'Nobody yet', 'He hasn’t met anyone. Introduce someone on the right and he’ll know them next time.', 'fill'));
    return;
  }
  const list = shown();
  if (!list.length) {
    fill(el.cards, empty('magnifying-glass', null, query ? `Nobody matches “${query}”.` : filter === 'strangers' ? 'No strangers seen.' : 'Nobody known yet.', 'fill'));
    return;
  }
  fill(el.cards, list.map(card));
}

function card(p) {
  const stranger = !p.known;
  const name = p.name || 'Unknown';
  const pic = h('div.thumb', { role: 'img', 'aria-label': p.frame_id != null ? `${name}, as the camera saw them` : `${name}, no photo kept` });
  setFrame(pic, p.frame_id);
  if (p.frame_id == null) pic.append(icon(stranger ? 'user-focus' : 'user'), h('span.label', null, stranger ? 'Not named' : 'No photo kept'));

  const body = h('div.pb');
  const article = h(`article.panel.person${stranger ? '.dashed' : ''}`, null, pic, body);
  const actions = h('div.acts');

  const head = h('div.p-head', null, h('h2.h2', null, name));
  if (!stranger) {
    head.append(h('button.ghost', {
      type: 'button', 'aria-label': `Rename or forget ${name}`, 'aria-haspopup': 'true',
      onclick: () => { actions.hidden = !actions.hidden; },
    }, icon('pencil-simple')));
    actions.hidden = true;
  }
  body.append(head);

  if (stranger) {
    body.append(h('span.chip.warn', null, icon('warning-circle'), `Stranger · ${when(p.last_seen)}`));
  } else {
    body.append(h('p.stat', null, icon('check-circle'), `Known · seen ${plural(p.count ?? 0, 'time')}`,
      p.last_seen ? ` · ${when(p.last_seen)}` : ''));
  }
  if (p.best_match != null) {
    const thr = data.threshold;
    body.append(h('div.match', null, h('span.label', null, 'Match'),
      h('span.track', { 'aria-hidden': 'true', style: `--v:${clamp01(p.best_match)}` }, h('i'),
        thr != null ? h('b', { style: `left:${clamp01(thr) * 100}%` }) : null),
      h('span.num', null, fixed(p.best_match, 2))));
  }
  if (!stranger) {
    body.append(h('p.facts', null,
      h('span', null, icon(p.photos ? 'image' : 'graph'), p.photos ? plural(p.photos, 'reference photo') : 'Match data only'),
      data.greet != null ? h('span', null, icon(data.greet ? 'speaker-high' : 'speaker-slash'), data.greet ? 'Greets by name' : 'Doesn’t greet') : null));
  }

  const nameIt = h('button.btn', { type: 'button', onclick: () => askName(p, actions) }, icon('pencil-simple'), stranger ? 'Name them' : 'Rename');
  const forget = h('button.btn', { type: 'button', onclick: () => confirmForget(p, actions) }, icon('trash'), 'Forget');
  fill(actions, nameIt, forget);
  body.append(actions);
  return article;
}

function askName(p, actions) {
  const input = h('input', { 'aria-label': 'Name', placeholder: 'Their name', value: p.name || '', maxlength: 40, autocomplete: 'off' });
  const save = h('button.btn.sm.primary', { type: 'button' }, 'Save');
  const cancel = h('button.btn.sm.quiet', { type: 'button', onclick: () => renderCards() }, 'Cancel');
  const go = async () => {
    const name = input.value.trim();
    if (!name) { input.focus(); return; }
    const res = await act(save, () => ctx.api.namePerson(p.id, name), `Saved as ${name}.`);
    if (res) show();
  };
  save.addEventListener('click', go);
  input.addEventListener('keydown', (e) => { if (e.key === 'Enter') go(); if (e.key === 'Escape') renderCards(); });
  actions.hidden = false;
  actions.classList.add('editing');
  fill(actions, h('label.field.sm', null, input), save, cancel);
  input.focus();
}

function confirmForget(p, actions) {
  const name = p.name || 'this stranger';
  const yes = h('button.btn.sm.danger', { type: 'button' }, icon('trash', 'sm'), 'Forget');
  const no = h('button.btn.sm.quiet', { type: 'button', onclick: () => renderCards() }, 'Keep');
  yes.addEventListener('click', async () => {
    const res = await act(yes, () => ctx.api.forgetPerson(p.id), `Forgot ${p.name || 'them'}.`);
    if (res) show();
  });
  actions.hidden = false;
  actions.classList.add('editing');
  fill(actions, h('p.confirm', null, `Forget ${name}? Photos and match data are deleted.`), yes, no);
  yes.focus();
}

// ── Recent sightings ──────────────────────────────────────────────────────
function renderRecent() {
  const items = data.recent.slice(0, 6);
  el.recentNote.textContent = items.length ? `last ${plural(items.length, 'sighting')}` : '';
  if (!items.length) {
    fill(el.strip, h('li.none', null, empty('user-focus', null, 'Nobody seen yet. Faces he notices show up here.')));
    return;
  }
  fill(el.strip, items.map((r) => {
    const stranger = !r.name;
    const t = h(`div.thumb${stranger ? '.unknown' : ''}`, { role: 'img', 'aria-label': r.frame_id != null ? `${r.name || 'Someone'} at ${r.place || 'an unknown place'}` : `${r.name || 'Unknown person'}, no picture kept` });
    setFrame(t, r.frame_id);
    if (r.frame_id == null) t.append(icon(stranger ? 'user-focus' : 'user'));
    return h('li', null, t,
      h('p.cap', null, h('b', null, r.name || 'Unknown'), h('span.num', null, when(r.ts))),
      h('small', null, r.place || 'somewhere', ' · ', r.match != null ? h('span', null, 'match ', h('span.num', null, fixed(r.match, 2))) : 'no match'));
  }));
}

// ── Introduce someone ─────────────────────────────────────────────────────
function renderCam(f) {
  const ok = !!f?.ok;
  el.cam.classList.toggle('stale', !ok);
  el.camChip.lastChild.textContent = ok ? 'Camera on' : f?.ts ? 'Picture frozen' : 'No picture';
  el.camChip.classList.toggle('warn', !ok);
  placeFace();
}

function placeFace() {
  const f = faces[0];
  const ok = !!ctx.store.get('frame')?.ok;
  const w = el.cam.clientWidth, hgt = el.cam.clientHeight;
  if (!f?.box || !ok || !w) {
    el.box.hidden = true;
    el.faceTag.lastChild.textContent = ok ? 'No face in view' : 'Waiting for the picture';
    el.faceTag.classList.remove('found');
    return;
  }
  const r = ctx.video.coverRect(w, hgt);
  const b = f.box;
  Object.assign(el.box.style, {
    left: `${r.x + b.x1 * r.w}px`, top: `${r.y + b.y1 * r.h}px`,
    width: `${(b.x2 - b.x1) * r.w}px`, height: `${(b.y2 - b.y1) * r.h}px`,
  });
  el.box.hidden = false;
  el.faceTag.lastChild.textContent = f.name ? `${f.name} in view` : 'Face found';
  el.faceTag.classList.add('found');
}

function step(li, n, text, state, extra) {
  const ic = state === 'done' ? 'check-circle' : state === 'now' ? 'circle-notch' : 'clock';
  li.className = `st ${state}`;
  fill(li, icon(ic), h('span', null, h('span.n', null, String(n)), text), h('span.state', null, state === 'done' ? 'Done' : state === 'now' ? 'Now' : 'Next'),
    extra || null);
}

function renderSteps() {
  if (!el.st1) return;
  const inView = faces.length > 0;
  const named = el.name.value.trim().length > 0;
  const started = capture.captured > 0;
  step(el.st1, 1, 'Stand where he can see you', inView || started ? 'done' : 'now');
  // The field lives in step 2; keep the same input element so typing isn't interrupted.
  step(el.st2, 2, 'Type their name', named ? 'done' : inView ? 'now' : 'next', h('label.field.more', null, icon('pencil-simple', 'sm'), el.name));
  const wanted = capture.wanted || 0;
  el.angles.style.setProperty('--v', wanted ? capture.captured / wanted : 0);
  el.angles.setAttribute('aria-valuemax', String(wanted || 1));
  el.angles.setAttribute('aria-valuenow', String(capture.captured));
  el.anglesText.textContent = wanted ? `${capture.captured} of ${wanted} angles` : 'not started';
  step(el.st3, 3, 'Turn your head a little between captures', started ? (capture.captured >= wanted ? 'done' : 'now') : 'next',
    h('div.angles.more', null, el.angles, el.anglesText));
  el.remember.lastChild.textContent = started && capture.captured < wanted ? 'Capture another angle' : 'Remember this face';
}

async function remember() {
  const name = el.name.value.trim();
  if (!name) { ctx.toast('Type their name first.', 'warn'); el.name.focus(); return; }
  if (capture.name && capture.name !== name) capture = { captured: 0, wanted: 0, name };
  const res = await act(el.remember, () => ctx.api.introduce(name));
  if (!res) return;
  capture = { captured: res.captured ?? 0, wanted: res.wanted ?? 0, name };
  if (capture.wanted && capture.captured >= capture.wanted) {
    ctx.toast(`He’ll know ${name} now.`);
    capture = { captured: 0, wanted: 0, name: '' };
    el.name.value = '';
    show();
  } else if (capture.wanted) {
    ctx.toast(`Got ${capture.captured} of ${capture.wanted}. Turn a little, then capture again.`);
  }
  renderSteps();
}

// ── Settings: threshold and greeting ──────────────────────────────────────
function clamp01(v) { return Math.max(0, Math.min(1, Number(v) || 0)); }

function setThrUi(v) {
  if (v == null) { el.thr.disabled = true; el.thrNum.textContent = '–'; return; }
  el.thr.disabled = false;
  if (document.activeElement !== el.thr) el.thr.value = String(v);
  el.thr.style.setProperty('--v', clamp01(v));
  el.thrNum.textContent = fixed(v, 2);
  data.threshold = v;
}

function setGreetUi(on) {
  el.greet.disabled = on == null;
  el.greet.setAttribute('aria-checked', String(!!on));
  el.greet.querySelector('.state').textContent = on == null ? '–' : on ? 'On' : 'Off';
}

async function toggleGreet() {
  const next = !data.greet;
  setGreetUi(next);
  const ok = await saveSetting({ greet: next });
  if (ok) { data.greet = next; renderCards(); } else setGreetUi(data.greet);
}

async function saveSetting(partial) {
  const res = await ctx.api.saveSettings(partial);
  if (res.ok === false) { ctx.toast(res.why, 'warn'); return false; }
  if (res && typeof res === 'object' && !Array.isArray(res)) ctx.store.patch('settings', partial);
  return true;
}
