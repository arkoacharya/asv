// The console shell: one event stream from the boat, a store, the status rail, the header,
// the control lease, and a router that mounts one view at a time.
//
// Everything that changes the boat goes through op(), which the boat checks again whatever
// this page shows (authority.py): greyed-out buttons are a courtesy, not the safety.

import { h, $, clear, fmt, fmtDur, isNum, DASH, LEVEL_TEXT, held } from './ui.js';
import { recLabel } from './widgets/videorec.js';
import conn from './views/conn.js';
import camera from './views/camera.js';
import chart from './views/chart.js';
import nav from './views/nav.js';
import missions from './views/missions.js';
import hold from './views/hold.js';
import tune from './views/tune.js';
import system from './views/system.js';
import logs from './views/logs.js';
import record from './views/record.js';
import vehicle from './views/vehicle.js';

const VIEWS = [conn, camera, chart, nav, missions, hold, tune, system, logs, record, vehicle];
const KEYS = ['1', '2', '3', '4', '5', '6', '7', '8', '9', '0', '-'];

// ------------------------------------------------------------------ store
function newClientId() {
  try {
    let id = sessionStorage.getItem('asv-client');
    if (!id) { id = Math.random().toString(36).slice(2) + Date.now().toString(36); sessionStorage.setItem('asv-client', id); }
    return id;
  } catch (e) { return Math.random().toString(36).slice(2); }
}

export const store = {
  client: newClientId(),
  hello: null, state: null, map: null, course: null, nodes: null, diag: null, missions: null, hold: null, vehicle: null,
  logs: [], audit: [], series: {},
  lastEvent: 0, connected: false,
  listeners: new Set(),
  emit(kind) { for (const fn of this.listeners) { try { fn(kind); } catch (e) { console.error(e); } } },
  on(fn) { this.listeners.add(fn); return () => this.listeners.delete(fn); },
  get auth() { return (this.state && this.state.authority) || {}; },
  leaseId: (() => { try { return sessionStorage.getItem('asv-lease') || ''; } catch (e) { return ''; } })(),
  setLease(id) { this.leaseId = id || ''; try { sessionStorage.setItem('asv-lease', this.leaseId); } catch (e) {} },
  // the state frame is broadcast: this page holds control when the lease shown is the one it took
  get mine() { return !!this.auth.lease_id && this.auth.lease_id === this.leaseId; },
  get runLock() { return !!this.auth.run_lock; },
  can(op) {
    // what the page offers; the boat decides
    const cls = this.hello && this.hello.ops && this.hello.ops[op];
    if (!cls || cls === 'read' || cls === 'lease') return true;
    if (!this.mine) return false;
    if (cls === 'shore') return true;
    if (this.runLock) return false;
    return true;
  },
};

const SERIES_KEEP_S = 900;

function connect() {
  const es = new EventSource(`api/events?client=${encodeURIComponent(store.client)}`);
  const on = (kind, fn) => es.addEventListener(kind, ev => {
    store.lastEvent = performance.now();
    let data;
    try { data = JSON.parse(ev.data); } catch (e) { return; }
    fn(data);
  });
  on('hello', d => { store.hello = d; store.emit('hello'); markRail(); renderHeader(); });
  on('state', d => {
    const mineBefore = store.mine;
    store.state = d;
    if (d.authority && d.authority.holder && !mineBefore) {/* nothing */ }
    store.emit('state');
  });
  on('map', d => { store.map = d; store.emit('map'); });
  on('course', d => { store.course = d; store.emit('course'); });
  on('nodes', d => { store.nodes = d; store.emit('nodes'); });
  on('diag', d => { store.diag = d; store.emit('diag'); });
  on('missions', d => { store.missions = d; store.emit('missions'); });
  on('hold', d => { store.hold = d; store.emit('hold'); });
  on('vehicle', d => { store.vehicle = d; store.emit('vehicle'); });
  on('series', d => {
    for (const [name, pts] of Object.entries(d.series || {})) {
      const arr = store.series[name] || (store.series[name] = []);
      for (const p of pts) arr.push(p);
      const cut = arr.length ? arr[arr.length - 1][0] - SERIES_KEEP_S : 0;
      let i = 0; while (i < arr.length && arr[i][0] < cut) i++;
      if (i) arr.splice(0, i);
    }
    store.emit('series');
  });
  on('log', d => {
    if (d.replay) store.logs = [];
    store.logs.push(...d.items);
    if (store.logs.length > 3000) store.logs.splice(0, store.logs.length - 3000);
    store.emit('log');
  });
  on('audit', d => {
    if (d.replay) store.audit = [];
    store.audit.push(...d.items);
    if (store.audit.length > 1000) store.audit.splice(0, store.audit.length - 1000);
    for (const a of d.replay ? [] : d.items) if (!a.ok && a.who && a.who.startsWith(myName() + '@')) {/* shown by op() */ }
    store.emit('audit');
  });
  on('ping', () => {});
  es.onopen = () => { store.connected = true; store.series = {}; };
  es.onerror = () => { store.connected = false; };
}

// ------------------------------------------------------------------ operations
export async function op(name, args = {}, opts = {}) {
  let res;
  try {
    const r = await fetch('api/op', { method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(Object.assign({ op: name, client: store.client }, args)) });
    res = await r.json();
  } catch (e) {
    res = { ok: false, msg: `no answer from the boat (${e.message})` };
  }
  if (!opts.quiet && (res.msg || !res.ok)) toast(res.msg || (res.ok ? 'done' : 'refused'), res.ok ? 'ok' : 'bad');
  return res;
}

// ------------------------------------------------------------------ control lease
function myName() { try { return localStorage.getItem('asv-name') || ''; } catch (e) { return ''; } }

async function takeControl(force) {
  let name = myName();
  if (!name) {
    name = await promptText('Your name', 'Shown to anyone else looking at the console and written in the audit log.', 'operator');
    if (!name) return;
    try { localStorage.setItem('asv-name', name); } catch (e) {}
  }
  if (force) {
    const ok = await confirmDialog('Take over control?',
      `${store.auth.holder} has control. Taking over is logged; their next change will be refused.`, 'Take over');
    if (!ok) return;
  }
  const r = await op('lease_take', { name, force: !!force });
  if (r.ok && r.data) { store.setLease(r.data.lease_id); store.emit('state'); }
}

setInterval(async () => {
  if (!store.leaseId) return;
  const r = await op('lease_renew', {}, { quiet: true });
  if (!r.ok && store.leaseId) { store.setLease(''); toast('Control lost: ' + r.msg, 'bad'); store.emit('state'); }
}, 3000);

// ------------------------------------------------------------------ dialogs and toasts
export function toast(text, kind = '') {
  const t = h('div', { class: `toast ${kind}` }, text);
  $('#toasts').append(t);
  setTimeout(() => t.remove(), kind === 'bad' ? 9000 : 4500);
}

export function confirmDialog(title, body, okText = 'Continue', danger = false) {
  return new Promise(resolve => {
    const d = $('#dlg');
    clear(d);
    const done = v => { d.close(); resolve(v); };
    d.append(h('h3', {}, title), typeof body === 'string' ? h('p', {}, body) : body,
      h('div', { class: 'acts' },
        h('button', { class: 'btn', onclick: () => done(false) }, 'Cancel'),
        h('button', { class: `btn ${danger ? 'stop' : 'primary'}`, onclick: () => done(true) }, okText)));
    d.onclose = () => resolve(false);
    d.showModal();
  });
}

export function promptText(title, body, placeholder = '', minLen = 1) {
  return new Promise(resolve => {
    const d = $('#dlg');
    clear(d);
    const inp = h('input', { type: 'text', placeholder, style: { width: '100%' } });
    const done = v => { d.close(); resolve(v); };
    const ok = () => { const v = inp.value.trim(); if (v.length >= minLen) done(v); else inp.focus(); };
    inp.addEventListener('keydown', e => { if (e.key === 'Enter') ok(); });
    d.append(h('h3', {}, title), body ? h('p', { class: 'muted' }, body) : null, inp,
      h('div', { class: 'acts' }, h('button', { class: 'btn', onclick: () => done(null) }, 'Cancel'),
        h('button', { class: 'btn primary', onclick: ok }, 'OK')));
    d.onclose = () => resolve(null);
    d.showModal();
    inp.focus();
  });
}

// ------------------------------------------------------------------ header, tiles, banners
const MODES = ['day', 'dusk', 'night'];
function setMode(m) {
  document.documentElement.setAttribute('data-mode', m);
  try { localStorage.setItem('asv-mode', m); } catch (e) {}
  for (const b of document.querySelectorAll('#modes button')) b.classList.toggle('on', b.dataset.mode === m);
  store.emit('mode');
}

function renderHeader() {
  const s = store.state, hello = store.hello;
  if (hello) {
    $('#boatname').firstChild.textContent = hello.boat;
    $('#backend').textContent = hello.backend.simulated ? 'simulator' : 'boat';
    document.title = hello.title;
  }
  const a = store.auth;
  const chip = $('#modechip');
  chip.textContent = a.competition_mode ? 'competition mode' : 'practice mode';
  chip.className = 'mode-chip' + (a.competition_mode ? ' comp' : '');
  chip.title = a.competition_mode
    ? 'No command reaches the boat while it is autonomous (handbook 5.3). Preflight cannot be overridden.'
    : 'Practice: the operator may abort and tune during a run; every change is logged.';
  // run clock: elapsed of the current mission, else local time
  const m = s && s.mission;
  const clock = $('#clock'), sub = $('#clocksub');
  if (m && isNum(m.elapsed_s) && ['RUNNING', 'WAITING_RUN_START', 'HOLDING'].includes(m.state)) {
    clock.firstChild.textContent = fmtDur(m.elapsed_s);
    sub.textContent = m.budget_s ? `of ${fmtDur(m.budget_s)}` : '';
  } else {
    clock.firstChild.textContent = new Date().toLocaleTimeString([], { hour12: false, hour: '2-digit', minute: '2-digit' });
    sub.textContent = '';
  }
  // recording sign: on every view while a camera video records, and in the tab title
  const rec = recLabel(s && s.video), sign = $('#recsign');
  sign.hidden = !rec;
  const time = rec.replace(/^REC /, '');
  if (rec && sign.lastChild.textContent !== time) sign.lastChild.textContent = time;
  if (hello) document.title = (rec ? '● REC ' : '') + hello.title;
  // control: rebuilt only when it changes hands (a button replaced mid-click loses the click)
  const ctl = $('#control');
  const key = `${store.mine}|${a.holder || ''}`;
  if (ctl.dataset.key === key || held(ctl)) return;
  ctl.dataset.key = key;
  const c = clear(ctl);
  if (store.mine) {
    c.append(h('button', { class: 'btn small primary', title: 'Others can watch; only you can change things. Click to release.',
      onclick: async () => { await op('lease_release'); store.setLease(''); store.emit('state'); } }, `You have control`));
  } else if (a.holder) {
    c.append(h('span', { class: 'muted', style: { fontSize: '12.5px', marginRight: '6px' } }, `${a.holder} has control`),
      h('button', { class: 'btn small', onclick: () => takeControl(true) }, 'Take over'));
  } else {
    c.append(h('button', { class: 'btn small', onclick: () => takeControl(false),
      title: 'Watching is free; changing anything needs control (one operator at a time)' }, 'Take control'));
  }
}

function renderLink() {
  const age = (performance.now() - store.lastEvent) / 1000;
  const el = $('#link');
  const up = store.lastEvent && age < 2.5;
  el.className = up ? 'ok' : 'bad';
  el.textContent = up ? `link ${store.state ? Math.max(0, Date.now() / 1000 - store.state.t).toFixed(1) : '?'} s` : (store.lastEvent ? `LINK LOST ${age.toFixed(0)} s` : 'connecting');
  el.title = up ? 'age of the newest state frame (boat clock vs this laptop)' : 'no frames from the boat: Wi-Fi down, or the console stopped';
  document.body.classList.toggle('lost', !up);
  renderBanners(up, age);
}

function renderBanners(up, age) {
  if (held($('#banners'))) return;
  const b = clear($('#banners'));
  const s = store.state;
  if (!up && store.lastEvent) {
    b.append(h('div', { class: 'banner lost' }, h('b', {}, 'Link lost'),
      h('span', {}, `No frames for ${age.toFixed(0)} s. The boat keeps running: autonomy never depends on this link. Values below are frozen.`)));
  }
  if (store.runLock) {
    b.append(h('div', { class: 'banner lock' }, h('b', {}, 'RUN LOCK'),
      h('span', {}, `${store.auth.autonomous_why}. No command reaches the boat (handbook 5.3). To stop it: RC takeover switch or wireless e-stop.`)));
  }
  const m = s && s.mission;
  if (m && m.state === 'WAITING_RUN_START') {
    b.append(h('div', { class: 'banner wait' }, h('b', {}, `${m.mission} is waiting for RunStart`),
      h('span', { class: 'grow' }, 'The executive holds the run until the course server starts it.'),
      h('button', { class: 'btn small', disabled: !store.can('mission_release'),
        onclick: async () => {
          if (await confirmDialog('Release without RoboCommand?', 'Bench or practice only: starts the run now, without the course server.', 'Release'))
            op('mission_release');
        } }, 'Release (bench)')));
  }
}

function renderTiles() {
  const s = store.state;
  const box = $('#tiles');
  if (!s) { box.replaceChildren(h('div', { class: 'tile off' }, h('div', { class: 'v' }, 'Waiting for the boat'))); return; }
  const kids = s.tiles.map(t => h('div', { class: `tile ${t.level}`, title: `${t.label}: ${LEVEL_TEXT[t.level] || ''}\n${t.why || ''}` },
    h('div', { class: 'k' }, h('span', {}, t.label), t.age_s ? h('span', {}, `${t.age_s.toFixed(0)} s`) : null),
    h('div', { class: 'v' }, t.value || DASH), h('div', { class: 's' }, t.sub || '')));
  box.replaceChildren(...kids);
}

// ------------------------------------------------------------------ router
const ICONS = {
  conn: '<path d="M3 12h4l3-7 4 14 3-7h4"/>',
  camera: '<rect x="3" y="7" width="18" height="12" rx="2"/><circle cx="12" cy="13" r="3.5"/><path d="M8 7l2-3h4l2 3"/>',
  chart: '<circle cx="12" cy="12" r="9"/><path d="M12 3v3M12 18v3M3 12h3M18 12h3"/><path d="M12 8l2.5 6.5L12 13l-2.5 1.5z"/>',
  nav: '<path d="M4 17a8 8 0 1 1 16 0"/><path d="M12 17l4-6"/><circle cx="12" cy="17" r="1.3"/>',
  missions: '<path d="M6 21V4"/><path d="M6 4h11l-2.5 4L17 12H6"/>',
  hold: '<circle cx="12" cy="5" r="2"/><path d="M12 7v14"/><path d="M8 11h8"/><path d="M4 14a8 7 0 0 0 16 0"/>',
  tune: '<path d="M5 4v16M12 4v16M19 4v16"/><circle cx="5" cy="9" r="2"/><circle cx="12" cy="15" r="2"/><circle cx="19" cy="7" r="2"/>',
  system: '<rect x="5" y="5" width="14" height="14" rx="1.5"/><rect x="9" y="9" width="6" height="6"/><path d="M9 2v3M15 2v3M9 19v3M15 19v3M2 9h3M2 15h3M19 9h3M19 15h3"/>',
  logs: '<path d="M5 6h14M5 10h14M5 14h10M5 18h7"/>',
  record: '<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="3.5" fill="currentColor"/>',
  vehicle: '<path d="M12 3 C16 5 18 8 18 11 V20 H6 V11 C6 8 8 5 12 3 Z"/><circle cx="7" cy="8" r="1.8"/><circle cx="17" cy="8" r="1.8"/><circle cx="7" cy="18" r="1.8"/><circle cx="17" cy="18" r="1.8"/>',
};

let current = null, currentEl = null, unsub = null;

// The rail is built once; switching views only moves the highlight. Rebuilding it reset a
// scrolled rail to its start, so the view just clicked vanished from it (E-040).
function buildRail() {
  const rail = clear($('#rail'));
  VIEWS.forEach((v, i) => {
    const b = h('button', { title: `${v.title} (key ${KEYS[i] || ''})`, onclick: () => go(v.id) },
      h('span', { html: `<svg viewBox="0 0 24 24">${ICONS[v.id] || ''}</svg>` }), h('span', {}, v.short || v.title));
    b.dataset.view = v.id;
    rail.append(b);
  });
  rail.append(h('div', { class: 'sp' }), h('div', { class: 'key', style: { textAlign: 'center' } }, 'keys 1-9, 0, -'));
}

function markRail() {
  const rail = $('#rail');
  let on = null;
  for (const b of rail.querySelectorAll('button')) {
    const is = !!current && b.dataset.view === current.id;
    b.classList.toggle('on', is);
    if (is) { on = b; b.setAttribute('aria-current', 'page'); } else b.removeAttribute('aria-current');
  }
  if (on) keepInView(rail, on);
}

// Scroll the rail only (never the page) so that a button is fully visible.
function keepInView(box, el, pad = 6) {
  if (box.scrollHeight > box.clientHeight + 1) {
    const top = el.offsetTop, bottom = top + el.offsetHeight;
    if (top < box.scrollTop + pad) box.scrollTop = Math.max(0, top - pad);
    else if (bottom > box.scrollTop + box.clientHeight - pad) box.scrollTop = bottom - box.clientHeight + pad;
  }
  if (box.scrollWidth > box.clientWidth + 1) {
    const left = el.offsetLeft, right = left + el.offsetWidth;
    if (left < box.scrollLeft + pad) box.scrollLeft = Math.max(0, left - pad);
    else if (right > box.scrollLeft + box.clientWidth - pad) box.scrollLeft = right - box.clientWidth + pad;
  }
}

function go(id) {
  const v = VIEWS.find(x => x.id === id) || VIEWS[0];
  if (current && current.unmount) current.unmount();
  if (unsub) unsub();
  current = v;
  currentEl = clear($('#view'));
  v.mount(currentEl, { store, op, toast, confirmDialog, promptText });
  unsub = store.on(kind => { if (v.update) v.update(kind); });
  markRail();
  if (location.hash !== '#' + v.id) history.replaceState(null, '', '#' + v.id);
}

document.addEventListener('keydown', e => {
  if (e.target.matches('input, textarea, select') || e.metaKey || e.ctrlKey || e.altKey) return;
  const n = KEYS.indexOf(e.key);
  if (n >= 0 && n < VIEWS.length) go(VIEWS[n].id);
});
window.addEventListener('hashchange', () => go(location.hash.slice(1)));
window.addEventListener('resize', () => { const on = $('#rail button.on'); if (on) keepInView($('#rail'), on); });

// ------------------------------------------------------------------ boot
for (const b of document.querySelectorAll('#modes button')) b.onclick = () => setMode(b.dataset.mode);
$('#recsign').onclick = () => go('record');
setMode(document.documentElement.getAttribute('data-mode') || 'day');
store.on(kind => { if (kind === 'state') { renderTiles(); renderHeader(); } });
setInterval(() => { renderLink(); if (!store.state) renderHeader(); }, 500);
renderTiles();
buildRail();
connect();
go(location.hash.slice(1) || 'conn');
