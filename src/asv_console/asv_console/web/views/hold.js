// Hold view (T-413, C-022): hold the boat where it is from the console, watch it hold, and on
// the simulator push it. The console asks guidance for a hold the way a mission task does (a
// station_keep lease as holder `console` and one HoldPosition goal): it never sends thrust, and
// the actuator gate stays the only writer of the RC override.
//
// The hand-push test: Hold here, push the boat, watch the distance leave and re-enter the
// margin circle, and the controller's estimated push (disturbance) rise and fall.
//
// Controls are built once and only enabled or disabled per frame (a button rebuilt under the
// mouse loses its click, E-023); the read-outs around them are rebuilt freely.

import { h, clear, fmt, fmtDur, isNum, DASH, held, fitCanvas, cssVar } from '../ui.js';

const DEF = { position: true, heading: true, margin_m: 1.0, heading_lock: true, stiff: false, limit_min: 15,
              force: 80, seconds: 2 };
const TRAIL_S = 120;
let ctx, el = {}, trail = [], opts = loadOpts();

function loadOpts() {
  try { return Object.assign({}, DEF, JSON.parse(localStorage.getItem('asv-hold') || '{}')); } catch (e) { return { ...DEF }; }
}
function saveOpts() { try { localStorage.setItem('asv-hold', JSON.stringify(opts)); } catch (e) {} }

const compass = yaw => isNum(yaw) ? ((90 - yaw * 180 / Math.PI) % 360 + 360) % 360 : null;
const deg = v => isNum(v) ? `${v.toFixed(0).padStart(3, '0')}°` : DASH;

// ------------------------------------------------------------------ build (once)
function seg(items, get, set) {
  const box = h('div', { class: 'seg' });
  const paint = () => { for (const b of box.children) b.classList.toggle('on', b.dataset.v === String(get())); };
  for (const [v, label] of items) {
    box.append(h('button', { 'data-v': String(v), onclick: () => { set(v); paint(); } }, label));
  }
  paint();
  box.paint = paint;
  return box;
}

function check(label, key, after) {
  const inp = h('input', { type: 'checkbox' });
  inp.checked = !!opts[key];
  inp.onchange = () => { opts[key] = inp.checked; saveOpts(); if (after) after(); };
  return h('label', { class: 'check' }, inp, label);
}

function mount(root, c) {
  ctx = c;
  trail = [];
  el = {};
  el.status = h('div', { class: 'panel holdstatus' });

  // hold settings + buttons
  el.hold = h('button', { class: 'btn go holdbtn', onclick: holdHere }, 'Hold here');
  el.release = h('button', { class: 'btn stop holdbtn', onclick: release }, 'Release');
  el.note = h('div', { class: 'muted', style: { fontSize: '12.5px', minHeight: '1.2em' } });
  const marginSeg = seg([[0.5, '0.5'], [1, '1'], [2, '2'], [3, '3']], () => opts.margin_m, v => { opts.margin_m = v; saveOpts(); });
  const filterSeg = seg([[false, 'Smooth'], [true, 'Stiff']], () => opts.stiff, v => { opts.stiff = v; saveOpts(); });
  const limitSeg = seg([[1, '1 min'], [5, '5 min'], [15, '15 min']], () => opts.limit_min, v => { opts.limit_min = v; saveOpts(); });
  el.lockBox = check('Heading lock once settled', 'heading_lock');
  const axes = () => {
    el.lockBox.classList.toggle('faint', !opts.heading);
    marginSeg.classList.toggle('faint', !opts.position);
    if (!opts.position && !opts.heading) el.note.textContent = 'Pick position, heading or both.';
  };
  el.controls = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Hold'), h('span', { class: 'muted', style: { fontSize: '12px' } }, 'at the boat\'s position now')),
    h('div', { class: 'row' }, check('Position', 'position', axes), check('Heading', 'heading', axes)),
    h('div', { class: 'holdopt' }, h('span', { class: 'muted' }, 'Margin, m'), marginSeg),
    h('div', { class: 'holdopt' }, h('span', { class: 'muted' }, 'Waves'), filterSeg),
    h('div', { class: 'holdopt' }, h('span', { class: 'muted' }, 'Time limit'), limitSeg),
    h('div', { class: 'holdopt' }, el.lockBox),
    h('div', { class: 'row', style: { marginTop: '10px' } }, el.hold, el.release),
    el.note);
  axes();

  // auto-hold
  el.autoText = h('div', { style: { fontSize: '13px', minHeight: '2.4em' } });
  el.autoSeg = h('div', { class: 'seg' },
    h('button', { 'data-v': 'false', onclick: () => setAuto(false) }, 'Off'),
    h('button', { 'data-v': 'true', onclick: () => setAuto(true) }, 'On'));
  el.auto = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Auto-hold'), el.autoSeg),
    h('p', { class: 'muted', style: { fontSize: '12px', margin: '0 0 6px' } },
      'Holds station whenever no task moves the boat; steps aside for any task, this console included.'),
    el.autoText);

  // push pad (simulator only)
  const dirs = [[315, '↖'], [0, '↑'], [45, '↗'], [270, '←'], null, [90, '→'], [225, '↙'], [180, '↓'], [135, '↘']];
  el.pad = h('div', { class: 'pad' }, ...dirs.map(d => d
    ? h('button', { class: 'btn', title: `push toward ${deg(d[0])}`, onclick: () => push(d[0], 0) }, d[1])
    : h('div', { class: 'spin' },
      h('button', { class: 'btn small', title: 'twist the bow to port (counter-clockwise)', onclick: () => push(null, 20) }, '↺'),
      h('button', { class: 'btn small', title: 'twist the bow to starboard (clockwise)', onclick: () => push(null, -20) }, '↻'))));
  el.pushWhy = h('div', { class: 'muted', style: { fontSize: '12px', minHeight: '1.2em' } });
  el.push = h('div', { class: 'panel' },
    h('header', {}, h('h3', {}, 'Push the boat'), h('span', { class: 'muted', style: { fontSize: '12px' } }, 'simulator only')),
    h('div', { class: 'row', style: { alignItems: 'flex-start' } }, el.pad,
      h('div', { class: 'stack', style: { gap: '6px' } },
        h('span', { class: 'muted', style: { fontSize: '12px' } }, 'Force'),
        seg([[40, '40 N'], [80, '80 N'], [160, '160 N']], () => opts.force, v => { opts.force = v; saveOpts(); }),
        h('span', { class: 'muted', style: { fontSize: '12px' } }, 'For'),
        seg([[2, '2 s'], [6, '6 s'], [15, '15 s']], () => opts.seconds, v => { opts.seconds = v; saveOpts(); }))),
    h('p', { class: 'muted', style: { fontSize: '12px', margin: '8px 0 0' } },
      'Arrows are map directions (north up). The thrusters answer about 130-145 N straight ahead or sideways '
      + 'but only about 85 N on a diagonal (GUESS numbers until T-401): a long push above that overpowers the hold.'),
    el.pushWhy);

  el.ready = h('div', { class: 'panel' });

  // right column
  el.cv = h('canvas', {});
  el.plotNote = h('div', { class: 'plotnote' });
  el.plot = h('div', { class: 'panel flush holdplot' }, el.cv, el.plotNote);
  el.read = h('div', { class: 'grid3 holdread' });
  el.ctl = h('div', { class: 'panel' });
  el.events = h('div', { class: 'panel' });

  root.append(h('div', { class: 'holdgrid' },
    h('div', { class: 'stack' }, el.status, el.controls, el.auto, el.push, el.ready),
    h('div', { class: 'stack' }, el.plot, el.read, h('div', { class: 'grid2' }, el.ctl, el.events))));
  window.addEventListener('resize', draw);
  update('all');
}

function unmount() { window.removeEventListener('resize', draw); }

// ------------------------------------------------------------------ actions
async function holdHere() {
  const f = ctx.store.hold;
  if (!opts.position && !opts.heading) { ctx.toast('Pick position, heading or both', 'bad'); return; }
  const live = f && f.profile !== 'sim' && (f.ready || []).some(r => r.id === 'output' && r.level === 'ok');
  if (live && !await ctx.confirmDialog('Hold with live thrusters?',
    'The thrusters will run to hold the boat here. Keep hands and lines clear of the propellers; push on the hull, '
    + 'away from the thrusters. The RC takeover switch and the e-stop stop it at any time.', 'Hold here')) return;
  const limit = Math.min(opts.limit_min * 60, (f && f.console && f.console.max_s) || 900);
  await ctx.op('hold_start', { position: opts.position, heading: opts.heading, margin_m: opts.margin_m,
    heading_lock: opts.heading_lock && opts.heading, stiff: opts.stiff, duration_s: limit });
}

async function release() { await ctx.op('hold_stop'); }
async function setAuto(on) { await ctx.op('auto_hold_set', { on }); }
async function push(toward, moment) {
  await ctx.op('sim_push', { toward_deg: toward, force_n: toward === null ? 0 : opts.force, moment_nm: moment,
    seconds: opts.seconds }, { quiet: false });
}

// ------------------------------------------------------------------ update (5 Hz)
function update(kind) {
  if (kind === 'mode') { draw(); return; }
  if (!['hold', 'state', 'all'].includes(kind)) return;
  const f = ctx.store.hold;
  if (kind === 'hold' && f) addTrail(f);
  paintControls(f);
  if (kind === 'state') return;
  if (!f) { clear(el.status).append(h('div', { class: 'empty' }, 'Waiting for the boat')); return; }
  renderStatus(f);
  renderAuto(f);
  renderPush(f);
  renderReady(f);
  renderRead(f);
  renderCtl(f);
  renderEvents(f);
  draw();
}

function addTrail(f) {
  const o = f.odom;
  if (!o || !isNum(o.x)) return;
  const t = f.t;
  const last = trail[trail.length - 1];
  if (!last || last.t !== t) trail.push({ t, x: o.x, y: o.y, yaw: o.yaw });
  const cut = t - TRAIL_S;
  let i = 0; while (i < trail.length && trail[i].t < cut) i++;
  if (i) trail.splice(0, i);
}

function paintControls(f) {
  const s = ctx.store, con = (f && f.console) || {};
  const busy = ['starting', 'stopping'].includes(con.state);
  const holding = con.state === 'holding';
  el.hold.disabled = !s.can('hold_start') || busy || !(f && con.can);
  el.hold.textContent = holding ? 'Re-anchor here' : con.state === 'starting' ? 'Starting…' : 'Hold here';
  el.hold.title = holding ? 'Hold again at the boat\'s position now, with the settings above' : 'Hold the boat where it is now';
  el.release.disabled = !s.can('hold_stop') || !['holding', 'starting'].includes(con.state);
  let note = '';
  if (!s.mine) note = 'Take control (top right) to use the buttons.';
  else if (s.runLock) note = 'Run lock: no command reaches the boat during a run.';
  else if (f && f.movers && f.movers.length) note = `${f.movers.join(', ')} is moving the boat.`;
  else if (f && !con.can) note = 'This console\'s backend cannot hold.';
  if (el.note.textContent !== note) el.note.textContent = note;
  const auto = f && f.auto;
  for (const b of el.autoSeg.children) {
    b.classList.toggle('on', !!auto && String(auto.enabled) === b.dataset.v);
    b.disabled = !s.can('auto_hold_set') || !auto;
  }
  const pushOk = f && f.push && f.push.ok;
  for (const b of el.pad.querySelectorAll('button')) b.disabled = !pushOk || !s.can('sim_push');
}

function pill(text, level, title) { return h('span', { class: `pill ${level || ''}`, title: title || '' }, text); }

function holders(f) {
  const g = (f.station && f.station.guidance) || null;
  return g ? (g.holders || []) : [];
}

function renderStatus(f) {
  if (held(el.status)) return;
  const con = f.console || {}, g = f.guidance, a = f.auto;
  const who = holders(f);
  const consoleHolds = con.state === 'holding';
  const autoHolds = a && a.state === 'holding';
  let title, level;
  if (consoleHolds) { title = 'Holding (console)'; level = 'ok'; }
  else if (con.state === 'starting') { title = 'Starting the hold…'; level = 'info'; }
  else if (con.state === 'stopping') { title = 'Releasing…'; level = 'info'; }
  else if (autoHolds) { title = 'Holding (auto-hold)'; level = 'ok'; }
  else if (g && g.mode === 'HOLD') { title = `Holding (${g.goal_id || 'another task'})`; level = 'ok'; }
  else if (g && g.mode === 'FOLLOW') { title = 'Following a path'; level = 'info'; }
  else if (con.state === 'failed') { title = 'Hold failed'; level = 'bad'; }
  else { title = 'Not holding'; level = ''; }
  if (g && g.overpowered) level = 'bad';
  else if (g && g.mode === 'HOLD' && g.hold_position && !g.inside) level = 'warn';
  el.status.className = `panel holdstatus ${level}`;
  const lines = [];
  if (consoleHolds) {
    lines.push(h('div', {}, con.describe),
      h('div', { class: 'muted' }, `${fmtDur(con.elapsed_s)} of ${fmtDur(con.limit_s)}: ends by itself at the limit, `
        + 'or with Release, the RC takeover or the e-stop'));
  } else if (con.reason) {
    lines.push(h('div', { class: con.state === 'failed' ? '' : 'muted', style: con.state === 'failed' ? { color: 'var(--port)' } : {} },
      `console hold: ${con.reason}`));
  }
  lines.push(h('div', { class: 'muted', style: { fontSize: '12px' } },
    `guidance leased by: ${who.length ? who.join(', ') : 'nobody'}${f.profile ? ` · profile ${f.profile}` : ''}`));
  const r = con.result;
  if (r && r.outcome && !consoleHolds) {
    lines.push(h('div', { class: 'muted', style: { fontSize: '12px' } },
      `last console hold: ${r.outcome}, position RMS ${fmt(r.position_rms, 2, ' m')}, farthest ${fmt(r.max_excursion, 2, ' m')}, `
      + `${r.excursions ?? 0} excursion(s), ${fmt(r.time_outside_s, 0, ' s')} outside`));
  }
  clear(el.status).append(h('div', { class: 'big', style: { fontSize: '22px', marginBottom: '4px' } }, title), ...lines);
}

function renderAuto(f) {
  const a = f.auto;
  const text = !a ? 'auto-hold not running (/guidance/auto_hold)'
    : `${a.enabled ? 'On' : 'Off'} · ${a.state.replace('_', ' ')}: ${a.reason}`;
  if (el.autoText.textContent !== text) el.autoText.textContent = text;
  el.autoText.style.color = a && a.state === 'blocked' ? 'var(--amber)' : '';
}

function renderPush(f) {
  const why = f.push && !f.push.ok ? f.push.why : '';
  if (el.pushWhy.textContent !== why) el.pushWhy.textContent = why;
  el.push.classList.toggle('dim', !(f.push && f.push.ok));
}

function renderReady(f) {
  if (held(el.ready)) return;
  const rows = (f.ready || []).map(r => h('div', { class: 'readyrow' },
    h('span', { class: `dot ${r.level}` }), h('b', {}, r.label), h('span', {}, r.why)));
  clear(el.ready).append(h('header', {}, h('h3', {}, 'Can a hold move the boat?')), ...rows);
}

function tile(label, value, sub, level) {
  return h('div', { class: `panel holdtile ${level || ''}` }, h('div', { class: 'muted', style: { fontSize: '12px' } }, label),
    h('div', { class: 'big' }, value), h('div', { class: 'muted', style: { fontSize: '12px', minHeight: '1.2em' } }, sub || ''));
}

function renderRead(f) {
  const g = f.guidance, o = f.odom, holding = g && g.mode === 'HOLD';
  const kids = [];
  if (holding && g.hold_position) {
    const lv = g.overpowered ? 'bad' : g.inside ? 'ok' : 'warn';
    kids.push(tile('Distance from the hold point', fmt(g.position_error, 2, ' m'),
      `${g.overpowered ? 'OVERPOWERED: not getting back' : g.inside ? 'inside' : 'outside, recovering'} the ${fmt(g.margin, 1)} m margin`, lv));
  } else {
    kids.push(tile('Distance from the hold point', DASH, holding ? 'position free (heading only)' : 'no hold'));
  }
  if (holding && g.hold_heading) {
    const e = g.heading_error_deg;
    kids.push(tile('Heading error', fmt(e, 1, '°'),
      `holding ${deg(compass(g.target && g.target.yaw))}, now ${deg(o && compass(o.yaw))} · ${g.lock === 'LOCKED' ? 'LOCKED' : 'not locked'}`,
      isNum(e) && Math.abs(e) > 10 ? 'warn' : 'ok'));
  } else {
    kids.push(tile('Heading', deg(o && compass(o.yaw)), holding ? 'free: the bow may swing' : 'no hold'));
  }
  kids.push(tile('Excursions', holding && g.hold_position ? String(g.excursions ?? 0) : DASH,
    holding && g.hold_position ? `farthest ${fmt(g.max_excursion, 2, ' m')}, ${fmt(g.time_outside, 0, ' s')} outside` : ''));
  el.read.replaceChildren(...kids);
}

function bar(label, v, note) {
  const x = isNum(v) ? Math.max(-1, Math.min(1, v)) : 0;
  const fill = h('i', { style: { left: x < 0 ? `${50 + x * 50}%` : '50%', width: `${Math.abs(x) * 50}%` } });
  return h('div', { class: 'cbar' }, h('span', { class: 'muted' }, label), h('div', { class: 'track' }, fill, h('b', {})),
    h('span', { class: 'num' }, isNum(v) ? (v >= 0 ? '+' : '') + v.toFixed(2) : DASH), h('span', { class: 'faint' }, note || ''));
}

function renderCtl(f) {
  const c = f.control, cmd = f.cmd;
  const head = h('header', {}, h('h3', {}, 'Controller'),
    c ? (c.shadow ? pill('SHADOW: not sent', 'warn', 'commands are logged, nothing reaches the thrusters')
      : pill(f.profile === 'sim' ? 'to the simulator' : 'live', 'ok')) : pill('idle', ''));
  if (!c) {
    clear(el.ctl).append(head, h('div', { class: 'muted' }, 'The controller runs only while a hold or a path is active.'));
    return;
  }
  const d = c.disturbance || [];
  const push = isNum(d[0]) && isNum(d[1]) ? Math.hypot(d[0], d[1]) : null;
  clear(el.ctl).append(head,
    h('dl', { class: 'kv' },
      h('dt', {}, 'Push it feels'), h('dd', {}, `${fmt(push, 0, ' N')} (${fmt(d[0], 0)}, ${fmt(d[1], 0)} N, ${fmt(d[2], 1)} N m, body)`),
      h('dt', {}, 'Thrust used'), h('dd', {}, `${fmt(isNum(c.thrust_used) ? c.thrust_used * 100 : null, 0, ' %')}${c.saturated ? ' · SATURATED' : ''}`),
      h('dt', {}, 'Wave filter'), h('dd', {}, c.wave_filter || DASH)),
    h('div', { class: 'stack', style: { gap: '4px', marginTop: '8px' } },
      bar('Surge', cmd && cmd.surge, 'fwd +'), bar('Sway', cmd && cmd.sway, 'left +'), bar('Yaw', cmd && cmd.yaw, 'ccw +')));
}

const SEV = ['', '', 'warn', 'bad'];
function renderEvents(f) {
  if (held(el.events)) return;
  const items = (f.events || []).slice().reverse();
  clear(el.events).append(h('header', {}, h('h3', {}, 'Events')),
    items.length ? h('div', { class: 'evlist' }, ...items.map(e => h('div', { class: `ev ${SEV[e.severity] || ''}` },
      h('span', { class: 'faint num' }, new Date(e.t * 1000).toLocaleTimeString([], { hour12: false })),
      h('b', {}, e.kind), h('span', {}, e.message))))
      : h('div', { class: 'muted' }, 'Hold events appear here: left the margin, recovered, overpowered, locked.'));
}

// ------------------------------------------------------------------ plot
function niceStep(range) {
  for (const s of [0.25, 0.5, 1, 2, 5, 10, 20]) if (range / s <= 5) return s;
  return 50;
}

function draw() {
  if (!el.cv || !el.cv.isConnected) return;
  const f = ctx.store.hold;
  const { ctx: g, w, h: hh } = fitCanvas(el.cv);
  g.clearRect(0, 0, w, hh);
  g.fillStyle = cssVar('--sea');
  g.fillRect(0, 0, w, hh);
  const o = f && f.odom, gd = f && f.guidance;
  if (!o || !isNum(o.x)) {
    g.fillStyle = cssVar('--ink-2'); g.font = '14px ' + cssVar('--font'); g.textAlign = 'center';
    g.fillText('no odometry (/odometry/local)', w / 2, hh / 2);
    el.plotNote.textContent = '';
    return;
  }
  const holding = gd && gd.mode === 'HOLD' && gd.target && isNum(gd.target.x);
  const cx0 = holding && gd.hold_position ? gd.target.x : o.x, cy0 = holding && gd.hold_position ? gd.target.y : o.y;
  const margin = holding && gd.hold_position ? gd.margin : 0;
  let far = 0;
  for (const p of trail) far = Math.max(far, Math.hypot(p.x - cx0, p.y - cy0));
  const R = Math.max(3, margin * 2.2, Math.min(far, 60) * 1.15);
  const k = Math.min(w, hh) / 2 / R;
  const X = x => w / 2 + (x - cx0) * k, Y = y => hh / 2 - (y - cy0) * k;
  // grid rings
  const step = niceStep(R);
  g.strokeStyle = cssVar('--grid'); g.lineWidth = 1; g.fillStyle = cssVar('--ink-3'); g.font = '11px ' + cssVar('--font');
  g.textAlign = 'left';
  for (let r = step; r <= R * 1.5; r += step) {
    g.beginPath(); g.arc(w / 2, hh / 2, r * k, 0, Math.PI * 2); g.stroke();
    g.fillText(`${r} m`, w / 2 + r * k * 0.71 + 3, hh / 2 - r * k * 0.71 - 3);
  }
  g.beginPath(); g.moveTo(w / 2, 0); g.lineTo(w / 2, hh); g.moveTo(0, hh / 2); g.lineTo(w, hh / 2); g.stroke();
  g.fillStyle = cssVar('--ink-2'); g.textAlign = 'center'; g.fillText('N', w / 2, 13);
  // margin
  if (margin > 0) {
    const col = gd.overpowered ? cssVar('--port') : gd.inside ? cssVar('--stbd') : cssVar('--amber');
    g.beginPath(); g.arc(w / 2, hh / 2, margin * k, 0, Math.PI * 2);
    g.globalAlpha = 0.12; g.fillStyle = col; g.fill(); g.globalAlpha = 1;
    g.lineWidth = 2; g.strokeStyle = col; g.stroke();
  }
  // held heading and lock
  if (holding && gd.hold_heading && isNum(gd.target.yaw)) {
    const L = Math.min(w, hh) * 0.42, a = gd.target.yaw;
    g.setLineDash([6, 5]); g.strokeStyle = gd.lock === 'LOCKED' ? cssVar('--accent') : cssVar('--ink-2'); g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(X(o.x), Y(o.y)); g.lineTo(X(o.x) + Math.cos(a) * L, Y(o.y) - Math.sin(a) * L); g.stroke();
    g.setLineDash([]);
  }
  // trail
  g.lineWidth = 2;
  for (let i = 1; i < trail.length; i++) {
    const a = trail[i - 1], b = trail[i];
    g.globalAlpha = 0.15 + 0.75 * (i / trail.length);
    g.strokeStyle = cssVar('--track');
    g.beginPath(); g.moveTo(X(a.x), Y(a.y)); g.lineTo(X(b.x), Y(b.y)); g.stroke();
  }
  g.globalAlpha = 1;
  // hold point
  if (holding && gd.hold_position) {
    g.strokeStyle = cssVar('--ink'); g.lineWidth = 2;
    g.beginPath(); g.moveTo(w / 2 - 8, hh / 2); g.lineTo(w / 2 + 8, hh / 2); g.moveTo(w / 2, hh / 2 - 8); g.lineTo(w / 2, hh / 2 + 8); g.stroke();
  }
  // boat: 0.9 x 0.6 m hull (GUESS), never smaller than 18 px
  const s = Math.max(1, 18 / (0.9 * k));
  const Lh = 0.45 * s, Bh = 0.3 * s, c = Math.cos(o.yaw), sn = Math.sin(o.yaw);
  const pts = [[Lh * 1.25, 0], [Lh * 0.5, Bh], [-Lh, Bh], [-Lh, -Bh], [Lh * 0.5, -Bh]];
  g.beginPath();
  pts.forEach(([bx, by], i) => {
    const x = o.x + bx * c - by * sn, y = o.y + bx * sn + by * c;
    if (i) g.lineTo(X(x), Y(y)); else g.moveTo(X(x), Y(y));
  });
  g.closePath(); g.fillStyle = cssVar('--accent'); g.fill(); g.strokeStyle = cssVar('--panel'); g.lineWidth = 1.5; g.stroke();
  el.plotNote.textContent = holding && gd.hold_position
    ? `hold point (${fmt(gd.target.x, 2)}, ${fmt(gd.target.y, 2)}) m odom · trail ${TRAIL_S / 60} min · rings every ${step} m`
    : `boat (${fmt(o.x, 2)}, ${fmt(o.y, 2)}) m odom · not holding position · rings every ${step} m`;
}

export default { id: 'hold', title: 'Hold', short: 'Hold', mount, unmount, update };
