// Vehicle view (T-414, D-027, C-023): the motor and controller configuration panel, the only
// place the thruster and RC mapping is set. The OmniX top view shows where each thruster sits;
// for each one: which Pixhawk output drives it, its direction, the team's label, a spin test.
// The transmitter table maps turn, forward, sideways, mode, takeover and arm to channels with
// live values ("Detect" learns a channel from a stick move). Apply writes the Pixhawk, reboots
// and reads back; only then is it the active mapping every program reads.
//
// The boat checks every operation again (core/vehicle.py); disabled buttons say why on hover.
// Controls are built once and only updated per frame (E-023).

import { h, clear, fmt, isNum, DASH, held } from '../ui.js';

const POS = { front_right: [214, 104], rear_right: [214, 276], rear_left: [86, 276], front_left: [86, 104] };
const PUSH = { front_right: [-1, -1], rear_left: [-1, -1], rear_right: [1, -1], front_left: [1, -1] };  // positive push, screen
const SHORT = { front_right: 'FR', rear_right: 'RR', rear_left: 'RL', front_left: 'FL' };
const DEF = { pct: 10, seconds: 2 };
let ctx, el = {}, timer = null, sel = 'front_right', opts = loadOpts(), answer = { key: '', seen: null };

function loadOpts() {
  try { return Object.assign({}, DEF, JSON.parse(localStorage.getItem('asv-vehicle') || '{}')); } catch (e) { return { ...DEF }; }
}
function saveOpts() { try { localStorage.setItem('asv-vehicle', JSON.stringify(opts)); } catch (e) {} }
const F = () => ctx.store.vehicle;
const can = op => ctx.store.can(op);
const svg = (tag, attrs = {}) => {
  const e = document.createElementNS('http://www.w3.org/2000/svg', tag);
  for (const [k, v] of Object.entries(attrs)) e.setAttribute(k, v);
  return e;
};
const cornerText = c => (F() && F().tables.corner_text[c]) || c.replace('_', ' ');

function seg(items, get, set, cls = '') {
  const box = h('div', { class: 'seg ' + cls });
  for (const [v, label] of items) box.append(h('button', { 'data-v': String(v), onclick: () => { set(v); paint(); } }, label));
  const paint = () => { for (const b of box.children) b.classList.toggle('on', b.dataset.v === String(get())); };
  box.paint = paint;
  paint();
  return box;
}
function guard(btn, ok, why, extraOp) {
  const allowed = ok && (!extraOp || can(extraOp));
  btn.disabled = !allowed;
  btn.title = allowed ? '' : (!can(extraOp || 'vehicle_read') ? 'take control first' : (why || ''));
}

// ------------------------------------------------------------------ build (once)
function mount(root, c) {
  ctx = c;
  el = {};
  answer = { key: '', seen: null };
  // status + main actions
  el.linkLine = h('div', { class: 'vline' });
  el.mapLine = h('div', { class: 'vline' });
  el.activeLine = h('div', { class: 'muted vsmall' });
  el.read = h('button', { class: 'btn', onclick: () => ctx.op('vehicle_read') }, 'Read Pixhawk');
  el.apply = h('button', { class: 'btn primary', onclick: apply }, 'Apply to Pixhawk…');
  el.job = h('div', { class: 'vjob' });
  el.texts = h('div', { class: 'vtexts mono' });
  el.status = h('div', { class: 'panel vstatus' },
    h('header', {}, h('h3', {}, 'Vehicle setup'), h('span', { class: 'muted vsmall' }, 'thrusters and transmitter: set only here')),
    el.linkLine, el.mapLine, el.activeLine,
    h('div', { class: 'row', style: { marginTop: '8px', gap: '6px' } }, el.read, el.apply), el.job, el.texts);

  // thrusters: diagram + table
  el.svg = buildDiagram();
  el.diagNote = h('div', { class: 'muted vsmall' },
    'Top view, bow up. Arrows: the way each thruster must push for a forward command (ArduPilot OmniX). '
    + 'Thrusters mounted at other angles cannot be fixed by wiring.');
  el.rows = {};
  const tbody = h('tbody');
  for (const c of ['front_left', 'front_right', 'rear_left', 'rear_right']) {
    const out = h('select', { onchange: e => ctx.op('vehicle_edit', { path: `thruster.${c}.output`, value: +e.target.value }) },
      ...Array.from({ length: 16 }, (_, i) => h('option', { value: i + 1 }, `output ${i + 1}`)));
    const dir = seg([[false, 'Normal'], [true, 'Reversed']], () => rowDraft(c).reversed,
      v => ctx.op('vehicle_edit', { path: `thruster.${c}.reversed`, value: v }), 'small');
    const label = h('input', { type: 'text', maxlength: 16, placeholder: 'label', class: 'vlabel',
      onchange: e => ctx.op('vehicle_edit', { path: `thruster.${c}.label`, value: e.target.value }) });
    const spin = h('button', { class: 'btn small go', onclick: () => spinCorner(c) }, 'Spin');
    const ver = h('span', { class: 'vsmall' });
    const live = h('span', { class: 'mono vsmall' });
    const motor = h('b', {});
    const tr = h('tr', { onclick: e => { if (e.target === tr || e.target.tagName === 'TD') { sel = c; update('vehicle'); } } },
      h('td', {}, h('b', {}, cornerTitle(c))), h('td', {}, motor), h('td', {}, out), h('td', {}, dir), h('td', {}, label),
      h('td', {}, live), h('td', {}, ver), h('td', {}, spin));
    el.rows[c] = { tr, out, dir, label, spin, ver, live, motor };
    tbody.append(tr);
  }
  el.table = h('table', { class: 'vtable' },
    h('thead', {}, h('tr', {}, ...['Thruster', 'Motor', 'Output pin', 'Direction', 'Label', 'Live', 'Spin-checked', ''].map(t => h('th', {}, t)))),
    tbody);
  el.thrusters = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Thrusters'), h('span', { class: 'muted vsmall' }, 'motor number = corner (OmniX); you set the pin')),
    h('div', { class: 'vdiag' }, el.svg, el.diagNote), h('div', { class: 'scroll' }, el.table));

  // spin test
  el.clear = h('input', { type: 'checkbox', onchange: e => ctx.op('vehicle_clear', { on: e.target.checked }) });
  el.clearText = h('span', { class: 'muted vsmall' });
  el.pctSeg = seg([[5, '5 %'], [10, '10 %'], [15, '15 %'], [20, '20 %']], () => opts.pct, v => { opts.pct = v; saveOpts(); });
  el.secSeg = seg([[1, '1 s'], [2, '2 s'], [3, '3 s'], [5, '5 s']], () => opts.seconds, v => { opts.seconds = v; saveOpts(); });
  el.spinSel = h('button', { class: 'btn go', onclick: () => spinCorner(sel) }, 'Spin');
  el.stop = h('button', { class: 'btn stop vstop', onclick: () => ctx.op('vehicle_stop') }, 'STOP');
  el.spinState = h('div', { class: 'vspinstate' });
  el.ask = h('div', { class: 'vask' });
  el.answers = h('div', { class: 'vanswers' });
  el.fix = h('div', { class: 'vfix' });
  el.spin = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Spin test'), h('span', { class: 'muted vsmall' }, 'one thruster, low throttle; the Pixhawk times it')),
    h('label', { class: 'check vclear' }, el.clear, h('span', {}, 'Thrusters clear: props free, hands and lines away '), el.clearText),
    h('div', { class: 'row vopts' }, h('span', { class: 'muted vsmall' }, 'Throttle'), el.pctSeg,
      h('span', { class: 'muted vsmall' }, 'for'), el.secSeg),
    h('div', { class: 'row', style: { gap: '8px', marginTop: '8px' } }, el.spinSel, el.stop),
    el.spinState, el.ask, el.answers, el.fix,
    h('p', { class: 'muted vsmall', style: { margin: '8px 0 0' } },
      'STOP sends ArduPilot\'s stop. The arm switch does NOT stop a motor test (SITL); thruster power and the e-stop always do.'));

  // transmitter
  el.detect = h('div', { class: 'vdetect' });
  el.fn = {};
  const fbody = h('tbody');
  for (const f of ['steering', 'throttle', 'lateral', 'mode', 'takeover', 'arm']) {
    const opt = n => h('option', { value: n }, n ? `ch ${n}` : 'none');
    const chans = (f === 'mode' || f === 'arm') ? [0, ...Array.from({ length: 16 }, (_, i) => i + 1)] : Array.from({ length: 16 }, (_, i) => i + 1);
    const ch = h('select', { onchange: e => ctx.op('vehicle_edit', { path: `rc.${f}.channel`, value: +e.target.value }) }, ...chans.map(opt));
    const stick = ['steering', 'throttle', 'lateral'].includes(f);
    const rev = stick ? seg([[false, 'Normal'], [true, 'Reversed']], () => !!(F() && F().draft.vehicle.rc[f].reversed),
      v => ctx.op('vehicle_edit', { path: `rc.${f}.reversed`, value: v }), 'small')
      : h('span', { class: 'muted vsmall', title: 'control_switch.lua reads switches raw: reverse them on the FS-i6 (Functions → Reverse)' }, 'on the transmitter');
    const live = h('div', { class: 'vlive' });
    const det = h('button', { class: 'btn small', onclick: () => ctx.op('vehicle_detect', { function: f }) }, 'Detect');
    const name = h('div', {}, h('b', {}, '…'), h('div', { class: 'muted vtiny' }, ''));
    fbody.append(h('tr', {}, h('td', {}, name), h('td', {}, ch), h('td', {}, rev), h('td', { class: 'vlivecell' }, live), h('td', {}, det)));
    el.fn[f] = { ch, rev, live, det, name, stick };
  }
  el.raw = h('div', { class: 'vraw' });
  el.rxLine = h('div', { class: 'muted vsmall' });
  el.simTx = h('div', { class: 'vsimtx', hidden: true });
  el.tx = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Transmitter'), h('span', { class: 'muted vsmall' }, 'FS-i6 → i-BUS receiver → Pixhawk RC IN')),
    el.detect, h('div', { class: 'scroll' }, h('table', { class: 'vtable vtx' },
      h('thead', {}, h('tr', {}, ...['Function', 'Channel', 'Direction', 'Live', ''].map(t => h('th', {}, t)))), fbody)),
    el.rxLine, el.raw, el.simTx);

  // checks
  el.checks = h('div', { class: 'panel' });
  // files
  el.edState = h('div', { class: 'vline' });
  el.name = h('input', { type: 'text', placeholder: 'name, e.g. bench 25 Dec', maxlength: 40, class: 'vname' });
  el.files = h('div', { class: 'vfiles' });
  el.cfg = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Configurations')),
    el.edState,
    h('div', { class: 'row', style: { gap: '6px', flexWrap: 'wrap', margin: '6px 0' } },
      h('button', { class: 'btn small', onclick: () => ctx.op('vehicle_revert') }, 'Back to active'),
      h('button', { class: 'btn small', onclick: reset }, 'Reset to design default'),
      h('button', { class: 'btn small', onclick: () => ctx.op('vehicle_take_pixhawk') }, 'Take the Pixhawk\'s')),
    h('div', { class: 'row', style: { gap: '6px' } }, el.name, h('button', { class: 'btn small', onclick: save }, 'Save')),
    el.files);
  el.compare = h('details', { class: 'panel vcompare' }, h('summary', {}, 'Parameters: Pixhawk vs editor'), h('div', {}));

  root.append(h('div', { class: 'vgrid' },
    h('div', { class: 'stack' }, el.status, el.thrusters, el.spin),
    h('div', { class: 'stack' }, el.tx, el.checks, el.cfg, el.compare)));
  watch();
  timer = setInterval(watch, 4000);
  ctx.op('vehicle_saved', {}, { quiet: true }).then(r => { if (r.ok) { el.savedItems = r.data.items; paintFiles(); } });
  update('all');
}

function unmount() { if (timer) clearInterval(timer); timer = null; }

async function watch() {
  const r = await ctx.op('vehicle_watch', {}, { quiet: true });
  if (r && r.data) { ctx.store.vehicle = r.data; update('vehicle'); }
}

function cornerTitle(c) { return { front_right: 'Front right', rear_right: 'Rear right', rear_left: 'Rear left', front_left: 'Front left' }[c]; }
function rowDraft(c) { const f = F(); return (f && f.draft.vehicle.thrusters[c]) || {}; }

function buildDiagram() {
  const s = svg('svg', { viewBox: '0 0 300 380', class: 'vsvg' });
  s.append(svg('path', { class: 'hull', d: 'M150 18 C 205 40 236 70 240 120 L 240 330 Q 240 352 218 352 L 82 352 Q 60 352 60 330 L 60 120 C 64 70 95 40 150 18 Z' }));
  s.append(svg('line', { class: 'keel', x1: 150, y1: 40, x2: 150, y2: 340 }));
  const bow = svg('text', { x: 150, y: 14, class: 'bowtxt', 'text-anchor': 'middle' }); bow.textContent = 'BOW';
  s.append(bow);
  el.g = {};
  for (const c of Object.keys(POS)) {
    const [x, y] = POS[c], [dx, dy] = PUSH[c];
    const ang = Math.atan2(dy, dx) * 180 / Math.PI;
    const g = svg('g', { class: 'thr', transform: `translate(${x} ${y})` });
    const body = svg('g', { transform: `rotate(${ang + 90})` });
    body.append(svg('rect', { class: 'tbody', x: -13, y: -24, width: 26, height: 40, rx: 7 }));
    body.append(svg('line', { class: 'tprop', x1: -16, y1: 18, x2: 16, y2: 18 }));
    g.append(body);
    const L = 46;
    g.append(svg('line', { class: 'tarrow', x1: 0, y1: 0, x2: dx / Math.SQRT2 * L, y2: dy / Math.SQRT2 * L, 'marker-end': 'url(#vhead)' }));
    const ring = svg('circle', { class: 'tring', r: 34 });
    g.append(ring);
    const t1 = svg('text', { class: 'tmotor', y: 4, 'text-anchor': 'middle' });
    const t2 = svg('text', { class: 'tout', y: 54, 'text-anchor': 'middle' });
    const t3 = svg('text', { class: 'tlabel', y: 68, 'text-anchor': 'middle' });
    const tv = svg('text', { class: 'tver', x: 26, y: -24, 'text-anchor': 'middle' });
    const sim = svg('text', { class: 'tsim', y: -40, 'text-anchor': 'middle' });
    g.append(t1, t2, t3, tv, sim);
    g.addEventListener('click', () => { sel = c; update('vehicle'); });
    s.append(g);
    el.g[c] = { g, t1, t2, t3, tv, sim, ring };
  }
  const defs = svg('defs');
  const mk = svg('marker', { id: 'vhead', viewBox: '0 0 10 10', refX: 8, refY: 5, markerWidth: 6, markerHeight: 6, orient: 'auto-start-reverse' });
  mk.append(svg('path', { d: 'M0 0 L10 5 L0 10 z', class: 'theadp' }));
  defs.append(mk);
  s.prepend(defs);
  return s;
}

// ------------------------------------------------------------------ actions
async function spinCorner(c) {
  sel = c;
  await ctx.op('vehicle_spin', { corner: c, pct: opts.pct, seconds: opts.seconds });
}

async function apply() {
  const f = F();
  if (!f) return;
  const chk = h('input', { type: 'checkbox' });
  const n = f.pixhawk ? f.pixhawk.differs : null;
  const body = h('div', {},
    h('p', {}, n === null ? 'The Pixhawk will be read, the differences written, the Pixhawk rebooted and read back.'
      : n === 0 ? 'The Pixhawk already has this mapping: it will be read back and recorded as active.'
        : `${n} parameter(s) will be written, then the Pixhawk reboots (about 10 s, MAVROS reconnects) and is read back.`),
    h('label', { class: 'check' }, chk, ' Thruster power is OFF (ESCs unpowered): outputs twitch while the Pixhawk reboots'),
    h('p', { class: 'muted vsmall' }, 'Afterwards spin each thruster to confirm the wiring: a moved or reversed thruster loses its check.'));
  if (!await ctx.confirmDialog('Apply this mapping to the Pixhawk?', body, 'Apply')) return;
  await ctx.op('vehicle_apply', { power_off: chk.checked });
}

async function reset() {
  if (await ctx.confirmDialog('Reset the editor?', 'The design default (outputs 3-6, FS-i6 mode 2 sticks, arm 5, takeover 6) goes into the editor. Nothing changes on the Pixhawk until you Apply.', 'Reset'))
    ctx.op('vehicle_reset');
}

async function save() {
  const name = el.name.value.trim();
  if (!name) { el.name.focus(); return; }
  let r = await ctx.op('vehicle_save', { name }, { quiet: true });
  if (!r.ok && /exists/.test(r.msg)) {
    if (!await ctx.confirmDialog('Overwrite?', `${name} exists.`, 'Overwrite')) return;
    r = await ctx.op('vehicle_save', { name, overwrite: true }, { quiet: true });
  }
  ctx.toast(r.msg, r.ok ? 'ok' : 'bad');
  refreshFiles();
}

async function refreshFiles() {
  const r = await ctx.op('vehicle_saved', {}, { quiet: true });
  if (r.ok) { el.savedItems = r.data.items; paintFiles(); }
}

// ------------------------------------------------------------------ paint
function update(kind) {
  if (!['vehicle', 'all', 'state'].includes(kind) || !el.status) return;
  const f = F();
  if (!f) { el.linkLine.textContent = 'Waiting for the boat…'; return; }
  const done = f.job && f.job.done;
  if (done && done !== el.jobDone) { el.jobDone = done; if (f.job.kind === 'apply') refreshFiles(); }
  paintStatus(f);
  paintDiagram(f);
  paintRows(f);
  paintSpin(f);
  paintTx(f);
  paintChecks(f);
  paintEditor(f);
  paintCompare(f);
}

function paintStatus(f) {
  const L = f.link || {};
  const v = L.version || {};
  const st = !f.open ? ['bad', f.closed_why || 'link closed']
    : L.connected ? ['ok', `Pixhawk via ${({ mavros: 'MAVROS tools port', usb: 'USB', sim: 'simulator', url: L.url })[L.transport] || L.transport}`]
      : ['warn', L.error || 'connecting…'];
  if (!held(el.linkLine)) el.linkLine.replaceChildren(h('span', { class: `dot ${st[0]}` }), h('span', {}, st[1]),
    L.connected ? h('span', { class: 'muted' }, ` · ArduRover ${v.firmware || '?'} · ${L.armed ? 'ARMED' : 'disarmed'} · ${L.mode || ''}`) : null,
    L.connected && L.armed ? h('span', { class: 'pill bad', style: { marginLeft: '6px' } }, 'ARMED') : null);
  const px = f.pixhawk;
  let m;
  if (!px) m = [h('span', { class: 'dot' }), 'Pixhawk not read yet: press Read Pixhawk'];
  else if (px.refused && px.refused.length) m = [h('span', { class: 'dot bad' }), `Pixhawk lacks ${px.refused.slice(0, 3).join(', ')}: not Rover 4.7?`];
  else if (px.matches_active && !f.draft.dirty) m = [h('span', { class: 'dot ok' }), `Pixhawk = active mapping`, h('span', { class: 'muted' }, ` (read ${fmt(px.age_s, 0)} s ago)`)];
  else if (px.matches_draft) m = [h('span', { class: 'dot info' }), 'Pixhawk = editor (not yet the active file: Apply records it)'];
  else m = [h('span', { class: 'dot warn' }), `Pixhawk differs from the editor: ${px.differs} parameter(s)`, h('span', { class: 'muted' }, ` (read ${fmt(px.age_s, 0)} s ago)`)];
  el.mapLine.replaceChildren(...m);
  const a = f.active;
  el.activeLine.textContent = a.applied && a.applied.at
    ? `Active mapping ${a.fingerprint}, applied ${a.applied.at}${a.applied.firmware ? ' on ' + a.applied.firmware : ''}`
    : `Active mapping ${a.fingerprint}: never applied from here (${(a.problems[0] || '').replace(/^no .* yet: /, '')})`;
  guard(el.read, f.guards.read.ok, f.guards.read.why, 'vehicle_read');
  guard(el.apply, f.guards.apply.ok, f.guards.apply.why, 'vehicle_apply');
  const j = f.job || {};
  el.job.className = 'vjob' + (j.running ? ' run' : j.ok === false ? ' bad' : j.ok ? ' ok' : '');
  el.job.textContent = j.kind ? (j.running ? `${j.kind}: ${j.step || '…'}` : `${j.kind}: ${j.msg}`) : '';
  const bad = (f.texts || []).filter(t => t.severity <= 4 || /otor|PreArm|Arm/.test(t.text)).slice(-3);
  el.texts.replaceChildren(...bad.map(t => h('div', {}, `Pixhawk: ${t.text}`)));
}

function paintDiagram(f) {
  const d = f.draft.vehicle, live = f.live || {}, spin = f.spin, sim = f.sim;
  for (const c of Object.keys(POS)) {
    const g = el.g[c], t = d.thrusters[c];
    const out = t.output, pwm = (live.servo || [])[out - 1];
    g.t1.textContent = `M${f.draft.motor[c]}`;
    g.t2.textContent = `OUT ${out}${t.reversed ? ' · REV' : ''}`;
    g.t3.textContent = t.label || '';
    g.tv.textContent = f.active.verified[c] ? '✓' : '';
    const simSpin = sim && sim.spinning.find(s => s.corner === c);
    g.sim.textContent = simSpin ? `you'd see this spin, pushing ${simSpin.push}` : '';
    g.g.classList.toggle('sel', sel === c);
    g.g.classList.toggle('spinning', !!(spin && spin.corner === c));
    g.g.classList.toggle('simspin', !!simSpin);
    g.g.classList.toggle('active', isNum(pwm) && pwm && Math.abs(pwm - 1500) > 25);
    g.g.classList.toggle('verified', !!f.active.verified[c]);
  }
}

function paintRows(f) {
  const d = f.draft.vehicle, live = f.live || {}, ver = f.active.verified, act = f.active.outputs;
  for (const [c, r] of Object.entries(el.rows)) {
    const t = d.thrusters[c];
    r.tr.classList.toggle('sel', sel === c);
    r.motor.textContent = `M${f.draft.motor[c]}`;
    if (!held(r.out)) r.out.value = String(t.output);
    r.dir.paint();
    if (!held(r.label) && document.activeElement !== r.label) r.label.value = t.label || '';
    const pwm = (live.servo || [])[t.output - 1];
    r.live.textContent = isNum(pwm) && pwm ? `${pwm} µs` : DASH;
    r.live.classList.toggle('hot', isNum(pwm) && Math.abs(pwm - 1500) > 25);
    const changed = act[c] && (act[c][0] !== t.output || act[c][1] !== !!t.reversed);
    r.ver.textContent = changed ? 'changed: Apply' : ver[c] ? '✓ ' + ver[c].split(',')[0] : 'not yet';
    r.ver.className = 'vsmall ' + (changed ? 'warnc' : ver[c] ? 'okc' : 'muted');
    r.ver.title = ver[c] || '';
    guard(r.spin, f.guards.spin.ok, f.guards.spin.why, 'vehicle_spin');
  }
}

function paintSpin(f) {
  const L = f.limits;
  el.clear.checked = f.clear_s > 0;
  el.clearText.textContent = f.clear_s > 0 ? `(${Math.ceil(f.clear_s / 60)} min left)` : '';
  for (const b of el.pctSeg.children) b.disabled = +b.dataset.v > L.pct_max || +b.dataset.v < L.pct_min;
  for (const b of el.secSeg.children) b.disabled = +b.dataset.v > L.s_max || +b.dataset.v < L.s_min;
  el.spinSel.textContent = `Spin ${cornerTitle(sel).toLowerCase()}`;
  guard(el.spinSel, f.guards.spin.ok, f.guards.spin.why, 'vehicle_spin');
  const sp = f.spin;
  el.stop.hidden = !sp;
  el.stop.disabled = !can('vehicle_stop');
  el.spinState.replaceChildren(sp ? h('div', { class: 'vspinning' },
    h('b', {}, `Spinning ${cornerText(sp.corner)}`), ` · Motor${sp.motor} on output ${sp.output} at ${sp.pct} % · ${fmt(sp.left_s, 1)} s left`) : '');
  // the question after a spin
  const p = f.pending;
  const key = p ? `${p.started}` : '';
  if (key !== answer.key) answer = { key, seen: null };
  if (held(el.ask)) return;
  if (!p) el.ask.replaceChildren();
  else if (!answer.seen) {
    el.ask.replaceChildren(h('div', { class: 'vq' },
      h('b', {}, `Which thruster moved?`),
      h('div', { class: 'muted vsmall' }, `Motor${p.motor} on output ${p.output} should be ${cornerText(p.corner)}.` +
        (p.moved && p.moved.length ? ` The Pixhawk drove output ${p.moved.join(', ')}.` : ' The Pixhawk reported no output moving.')),
      h('div', { class: 'row vqbtns' },
        ...['front_left', 'front_right', 'rear_left', 'rear_right'].map(c => h('button', {
          class: 'btn small' + (c === p.corner ? ' primary' : ''),
          onclick: () => { answer.seen = c; paintSpin(F()); } }, cornerTitle(c))),
        h('button', { class: 'btn small', onclick: () => ctx.op('vehicle_observe', { seen: 'none', push: 'unknown' }) }, 'None moved'),
        h('button', { class: 'btn small ghost', onclick: () => ctx.op('vehicle_observe', { seen: 'skip' }) }, 'Skip'))));
  } else {
    const send = push => ctx.op('vehicle_observe', { seen: answer.seen, push });
    el.ask.replaceChildren(h('div', { class: 'vq' },
      h('b', {}, `${cornerTitle(answer.seen)}: which way did the water (or air) go?`),
      h('div', { class: 'row vqbtns' },
        h('button', { class: 'btn small go', onclick: () => send('forward') }, 'Toward the stern (pushes forward)'),
        h('button', { class: 'btn small stop', onclick: () => send('backward') }, 'Toward the bow (pushes back)'),
        h('button', { class: 'btn small', onclick: () => send('unknown') }, 'Could not tell'),
        h('button', { class: 'btn small ghost', onclick: () => { answer.seen = null; paintSpin(F()); } }, '‹ back'))));
  }
  const ans = f.answers || [];
  el.answers.replaceChildren(...ans.map(a => h('div', { class: 'vans ' + (a.seen === a.tested && a.push > 0 ? 'okc' : 'warnc') }, a.text)));
  const s = f.solution;
  if (!ans.length) { el.fix.replaceChildren(); return; }
  const kids = [];
  if (s.all_match) kids.push(h('div', { class: 'okc' }, h('b', {}, 'All four thrusters match the diagram.')));
  else {
    for (const p2 of s.problems) kids.push(h('div', { class: 'badc' }, p2));
    const lines = Object.entries(s.thrusters).map(([c, [o, rev, known]]) =>
      h('div', {}, `${cornerTitle(c)} → output ${o}${rev ? ', reversed' : ''}${known ? '' : ' (direction not seen)'}`));
    if (lines.length) kids.push(h('div', { class: 'vfixlist' }, h('b', {}, s.complete ? 'Corrected wiring:' : 'So far:'), ...lines));
    kids.push(h('div', { class: 'row', style: { gap: '6px', marginTop: '6px' } },
      h('button', { class: 'btn small primary', disabled: !lines.length || !can('vehicle_use_fix'), onclick: () => ctx.op('vehicle_use_fix') },
        'Put the fix in the editor'),
      h('button', { class: 'btn small ghost', onclick: () => ctx.op('vehicle_forget') }, 'Forget answers')));
  }
  el.fix.replaceChildren(...kids);
}

function paintTx(f) {
  const d = f.draft.vehicle, live = f.live || {}, T = f.tables;
  for (const [fn, r] of Object.entries(el.fn)) {
    const ch = d.rc[fn], lv = (live.functions || {})[fn] || {};
    r.name.firstChild.textContent = T.titles[fn];
    r.name.lastChild.textContent = T.ardupilot[fn];
    if (!held(r.ch)) r.ch.value = String(ch.channel);
    if (r.stick) r.rev.paint();
    let w;
    if (r.stick) {
      const v = lv.value;
      w = h('div', { class: 'vbar' }, h('i', { style: isNum(v) ? (v >= 0 ? { left: '50%', width: `${v * 50}%` } : { left: `${50 + v * 50}%`, width: `${-v * 50}%` }) : { width: 0 } }),
        h('span', { class: 'mono' }, isNum(lv.pwm) && lv.pwm ? `${lv.pwm} · ${v >= 0 ? '+' : ''}${fmt(v, 2)}` : DASH));
    } else if (fn === 'mode') {
      w = h('span', { class: 'mono vsmall' }, isNum(lv.pwm) && lv.pwm ? `${lv.pwm} µs · slot ${lv.slot || DASH}` : (ch.channel ? DASH : 'no mode switch'));
    } else {
      const pos = lv.position;
      w = h('span', {}, h('span', { class: `pill ${pos === 'HIGH' ? 'info' : pos === 'LOW' ? 'ok' : ''}` }, pos || DASH),
        h('span', { class: 'mono vsmall' }, ` ${lv.meaning || ''}${isNum(lv.pwm) && lv.pwm ? ' · ' + lv.pwm : ''}`));
    }
    r.live.replaceChildren(w);
    r.det.disabled = !can('vehicle_detect') || !live.rc || !live.rc.length;
  }
  // detect prompt
  const dt = f.detect || {};
  el.detect.className = 'vdetect' + (dt.state ? ' on ' + dt.state : '');
  el.detect.replaceChildren(dt.state ? h('div', { class: 'row', style: { gap: '8px', alignItems: 'center' } },
    h('b', {}, dt.state === 'waiting' ? `Detect ${dt.title}:` : dt.state === 'done' ? `${dt.title}:` : 'Detect failed:'),
    h('span', { class: 'grow' }, dt.state === 'waiting' ? dt.text : dt.state === 'done' ? `${dt.text}. ${dt.changed || ''}` : dt.text),
    h('button', { class: 'btn small', onclick: () => ctx.op('vehicle_detect', { cancel: true }, { quiet: true }) }, dt.state === 'waiting' ? 'Cancel' : 'OK')) : '');
  // raw receiver channels
  const rc = live.rc || [], n = Math.min(16, Math.max(live.chancount || 0, rc.findLastIndex ? rc.findLastIndex(v => v > 0) + 1 : 8));
  el.rxLine.textContent = rc.length ? `Receiver: ${live.chancount || 0} channel(s)${isNum(live.rc_age) ? `, ${fmt(live.rc_age, 1)} s old` : ''}. Move a stick: its channel moves below.` : 'No RC values from the Pixhawk.';
  const used = {};
  for (const [fn, c] of Object.entries(d.rc)) if (c.channel) used[c.channel] = T.titles[fn];
  el.raw.replaceChildren(...Array.from({ length: n }, (_, i) => {
    const v = rc[i] || 0, x = Math.max(0, Math.min(1, (v - 1000) / 1000));
    return h('div', { class: 'vrawch', title: used[i + 1] || 'unused' }, h('span', { class: 'mono' }, `${i + 1}`),
      h('div', { class: 'vrawbar' }, h('i', { style: { width: `${x * 100}%` } })), h('span', { class: 'mono vtiny' }, v ? String(v) : DASH),
      h('span', { class: 'vtiny muted' }, used[i + 1] || ''));
  }));
  // simulator's pretend transmitter
  if (f.sim) {
    el.simTx.hidden = false;
    if (!el.simTx.firstChild) {
      el.simTx.append(h('div', { class: 'muted vsmall' }, f.sim.note + '. Pretend transmitter:'));
      el.simSl = [];
      for (let i = 0; i < 8; i++) {
        const sl = h('input', { type: 'range', min: 1000, max: 2000, step: 10, value: f.sim.rc[i] || 1500 });
        let tmr = null;
        sl.oninput = () => { clearTimeout(tmr); tmr = setTimeout(() => ctx.op('sim_rc', { channel: i + 1, pwm: +sl.value }, { quiet: true }), 60); };
        el.simSl.push(sl);
        el.simTx.append(h('label', { class: 'vsimch' }, h('span', { class: 'mono' }, `ch ${i + 1}`), sl));
      }
    }
    el.simSl.forEach((sl, i) => { if (document.activeElement !== sl && !held(sl)) sl.value = f.sim.rc[i] || 1500; });
  }
}

function paintChecks(f) {
  if (held(el.checks)) return;
  const probs = f.draft.problems || [];
  const px = f.pixhawk, live = f.live || {};
  const kids = [h('header', {}, h('h3', {}, 'Checks'))];
  if (!probs.length) kids.push(h('div', { class: 'okc' }, '✓ The editor\'s mapping passes every rule.'));
  for (const p of probs) kids.push(h('div', { class: p.level === 'error' ? 'badc' : 'warnc' }, (p.level === 'error' ? '✗ ' : '! ') + p.text));
  for (const n of (px && px.notes) || []) kids.push(h('div', { class: 'warnc' }, '! ' + n));
  for (const n of (px && px.problems) || []) kids.push(h('div', { class: 'muted vsmall' }, 'Pixhawk now: ' + n));
  for (const n of f.notes || []) kids.push(h('div', { class: 'muted vsmall' }, n));
  if (live.check && live.check.length) {
    const bad = live.check.filter(c => !c.ok);
    kids.push(h('div', { class: bad.length ? 'badc' : 'okc' }, bad.length
      ? `✗ Outputs ${bad.map(c => c.output).join(', ')} do not follow the sticks as the mapping says (want ${bad.map(c => c.want).join(', ')}, got ${bad.map(c => c.got).join(', ')})`
      : '✓ Armed in MANUAL: every thruster output follows the sticks as the mapping says.'));
  }
  el.checks.replaceChildren(...kids);
}

function paintEditor(f) {
  el.edState.replaceChildren(f.draft.dirty
    ? h('span', {}, h('span', { class: 'dot warn' }), `Editor differs from the active mapping (${f.draft.fingerprint} vs ${f.active.fingerprint}): Apply to use it`)
    : h('span', {}, h('span', { class: 'dot ok' }), `Editor = active mapping ${f.active.fingerprint}`));
  if (!el.savedItems) return;
  paintFiles();
}

function paintFiles() {
  if (!el.savedItems || held(el.files)) return;
  const items = el.savedItems;
  if (!items.length) { el.files.replaceChildren(h('div', { class: 'muted vsmall' }, 'No saved configurations yet.')); return; }
  el.files.replaceChildren(h('table', { class: 'vtable' }, h('tbody', {}, ...items.map(it => h('tr', {},
    h('td', {}, h('b', {}, it.name.replace(/^history\//, '')), h('div', { class: 'muted vtiny' },
      it.kind === 'history' ? `applied ${it.applied || it.name.slice(8)}` : `saved ${it.saved}`, it.note ? ' · ' + it.note : '')),
    h('td', { class: 'mono vtiny' }, it.fingerprint),
    h('td', {}, h('button', { class: 'btn small', disabled: !can('vehicle_load'), onclick: () => ctx.op('vehicle_load', { name: it.name }) }, 'Load'),
      it.kind === 'saved' ? h('button', { class: 'btn small ghost', disabled: !can('vehicle_delete'),
        onclick: async () => { if (await ctx.confirmDialog('Delete?', it.name, 'Delete', true)) { await ctx.op('vehicle_delete', { name: it.name }); refreshFiles(); } } }, '✕') : null))))));
}

function paintCompare(f) {
  const box = el.compare.lastChild, px = f.pixhawk;
  if (!el.compare.open || held(box)) return;
  if (!px) { box.replaceChildren(h('div', { class: 'muted vsmall' }, 'Read the Pixhawk first.')); return; }
  box.replaceChildren(h('table', { class: 'vtable vcmp' },
    h('thead', {}, h('tr', {}, ...['Parameter', 'Pixhawk', 'Editor', 'Why'].map(t => h('th', {}, t)))),
    h('tbody', {}, ...px.rows.map(r => h('tr', { class: r.same ? '' : 'diff' }, h('td', { class: 'mono' }, r.name),
      h('td', { class: 'mono' }, r.pixhawk === null || r.pixhawk === undefined ? DASH : String(r.pixhawk)),
      h('td', { class: 'mono' }, String(r.want)), h('td', { class: 'vsmall muted' }, r.why))))));
}

export default { id: 'vehicle', title: 'Vehicle setup', short: 'Vehicle', mount, unmount, update };
