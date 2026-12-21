// Conning view: the one screen to run the boat from. Camera with the heading tape, the chart,
// the four instruments, the mission timeline and what the boat sees right now.

import { h, $, clear, fmt, fmtDur, isNum, DASH, classColour, deg3 } from '../ui.js';
import { CamFeed } from '../widgets/camfeed.js';
import { recLabel } from '../widgets/videorec.js';
import { ChartCanvas } from '../widgets/map.js';
import { drawAttitude, drawCompass, drawSpark } from '../widgets/instruments.js';

let ctx, el, cam, chart, inst = {};

function instrument(id, label) {
  const cv = h('canvas');
  const val = h('span', { class: 'num' });
  const box = h('div', { class: 'inst' }, h('div', { class: 'lbl' }, h('span', {}, label), val), cv);
  inst[id] = { cv, val, box };
  return box;
}

function mount(root, c) {
  ctx = c; el = root;
  inst = {};
  const left = h('div', { class: 'left' });
  const right = h('div', { class: 'right' });
  root.append(h('div', { class: 'conn' }, left, right));
  const camPanel = h('div', { class: 'panel flush' });
  left.append(camPanel);
  cam = new CamFeed(camPanel, { view: 'annotated', width: 960, fps: 10, hfov: 80.1 });
  const ins = h('div', { class: 'instruments' },
    instrument('compass', 'Heading'), instrument('att', 'Roll / pitch'), instrument('speed', 'Speed over ground'), instrument('gnss', 'Position'));
  left.append(ins);
  inst.gnss.cv.replaceWith(inst.gnss.body = h('div', { class: 'kv', style: { marginTop: '4px' } }));
  const chartBox = h('div', { class: 'chartbox' });
  const cv = h('canvas');
  chartBox.append(cv);
  right.append(h('div', { class: 'panel flush' }, chartBox));
  chart = new ChartCanvas(cv, { scale: 4, compact: true });
  right.append(el.mission = h('div', { class: 'panel' }));
  right.append(el.dets = h('div', { class: 'panel' }));
  update('all');
}

function unmount() { cam && cam.close(); chart && chart.destroy(); }

function update(kind) {
  const s = ctx.store.state;
  if (kind === 'map' || kind === 'course' || kind === 'all') {
    chart.set(ctx.store.map, ctx.store.course, s && s.detections);
  }
  if (kind === 'series' || kind === 'all') {
    drawSpark(inst.speed.cv, (ctx.store.series.speed || []).map(p => [p[0], p[1].sog]), { window: 90, min: 0 });
  }
  if (kind !== 'state' && kind !== 'all' && kind !== 'mode') return;
  if (!s) return;
  const n = s.nav || {};
  cam.drawHud(s);
  cam.setRec(recLabel(s.video));
  cam.note.textContent = `${(s.detections || []).length} detections`;
  const hdg = n.hdg_valid ? n.hdg : n.yaw_vn;
  drawCompass(inst.compass.cv, { heading: hdg, valid: n.hdg_valid, vn: n.yaw_vn, mag: n.mag_hdg, cog: n.cog, sog: n.sog });
  inst.compass.val.textContent = n.hdg_valid ? `σ ${fmt(n.hdg_sd, 2, '°')}` : 'IMU yaw (GNSS invalid)';
  inst.compass.val.style.color = n.hdg_valid ? '' : 'var(--amber)';
  drawAttitude(inst.att.cv, n.roll, n.pitch);
  inst.att.val.textContent = `${fmt(n.roll, 1, '°')} / ${fmt(n.pitch, 1, '°')}`;
  inst.speed.val.innerHTML = '';
  inst.speed.val.append(h('b', { style: { fontSize: '17px' } }, fmt(n.sog, 2)), ' m/s  ', h('span', { class: 'muted' }, `COG ${deg3(n.cog)}`));
  const g = inst.gnss.body;
  clear(g).append(
    h('dt', {}, 'Lat'), h('dd', {}, isNum(n.lat) ? n.lat.toFixed(7) : DASH),
    h('dt', {}, 'Lon'), h('dd', {}, isNum(n.lon) ? n.lon.toFixed(7) : DASH),
    h('dt', {}, 'Fix'), h('dd', {}, `${n.ptype_name || DASH}, ${n.sats ?? DASH} sats`),
    h('dt', {}, 'σ / clock'), h('dd', {}, `${fmt(Math.max(n.sig_e || 0, n.sig_n || 0) || null, 2, ' m')}, ${fmt(n.clock_ms, 1, ' ms')}`));
  inst.gnss.val.textContent = isNum(n.e) ? `${fmt(n.e, 1)} E, ${fmt(n.n, 1)} N m` : '';
  renderMission(s);
  renderDets(s);
}

function renderMission(s) {
  const box = clear(el.mission);
  const m = s.mission, run = s.run;
  const header = h('header', {}, h('h3', {}, 'Mission'), h('span', { class: 'muted' }, m ? m.state : 'idle'));
  box.append(header);
  if (!m || (!m.tasks && !run)) {
    box.append(h('div', { class: 'empty' }, s.executive ? 'No mission running. Pick one in Missions (5).' : 'Mission executive not running (T-701). Missions can still be prepared and checked.'));
    return;
  }
  box.append(h('div', { style: { fontWeight: 600 } }, run && run.title ? run.title : m.mission));
  const tasks = m.tasks || [];
  if (tasks.length) {
    box.append(h('div', { class: 'timeline' }, ...tasks.map(t => h('div', { class: `tseg ${t.state}`, title: `${t.name}: ${t.state}${t.detail ? ' (' + t.detail + ')' : ''}` },
      h('b', {}, t.id), h('span', {}, t.state.toLowerCase())))));
  }
  const el_ = m.elapsed_s, bud = m.budget_s;
  if (isNum(el_) && bud) {
    const frac = Math.min(1, el_ / bud);
    box.append(h('div', { class: 'budget' + (el_ > bud ? ' over' : '') }, h('i', { style: { width: (100 * frac).toFixed(1) + '%' } })),
      h('div', { class: 'row muted', style: { fontSize: '12.5px', marginTop: '4px' } },
        h('span', { class: 'grow' }, m.node || m.task || ''), h('span', {}, `${fmtDur(el_)} of ${fmtDur(bud)}`)));
  }
  if (m.message) box.append(h('div', { class: 'muted', style: { marginTop: '4px' } }, m.message));
  const active = ['RUNNING', 'WAITING_RUN_START', 'HOLDING'].includes(m.state);
  if (active) {
    const can = ctx.store.can('mission_abort');
    box.append(h('div', { class: 'row', style: { marginTop: '8px' } },
      h('button', { class: 'btn stop', disabled: !can, title: can ? 'Cancel the mission: the executive holds position (SafeHold)' : 'RUN LOCK or no control: use the RC takeover switch or the e-stop',
        onclick: async () => { if (await ctx.confirmDialog('Abort the mission?', 'The executive cancels the run and holds position. The RC takeover switch is faster and never depends on Wi-Fi.', 'Abort', true)) ctx.op('mission_abort'); } }, 'Abort mission'),
      h('span', { class: 'muted', style: { fontSize: '12px' } }, 'Fastest stop: RC takeover switch or e-stop')));
  }
}

function renderDets(s) {
  const box = clear(el.dets);
  const d = s.detections || [];
  box.append(h('header', {}, h('h3', {}, 'Seen now'), h('span', { class: 'muted' }, `${d.length} detections`)));
  if (!d.length) { box.append(h('div', { class: 'empty' }, 'Nothing detected in this frame')); return; }
  const rows = [...d].sort((a, b) => (a.range_m ?? 99) - (b.range_m ?? 99)).slice(0, 14);
  box.append(h('div', { class: 'detlist' }, h('table', { class: 't' },
    h('tr', {}, h('th', {}, 'Class'), h('th', { class: 'r' }, 'Range'), h('th', { class: 'r' }, 'Bearing'), h('th', { class: 'r' }, 'Conf')),
    ...rows.map(x => h('tr', {}, h('td', {}, h('span', { class: 'swatch', style: { background: classColour(x.colour || x.cls) } }), x.cls),
      h('td', { class: 'r' }, fmt(x.range_m, 1, ' m')), h('td', { class: 'r' }, isNum(x.bearing_deg) ? `${x.bearing_deg > 0 ? '+' : ''}${x.bearing_deg.toFixed(0)}°` : DASH),
      h('td', { class: 'r' }, fmt(x.conf, 2)))))));
}

export default { id: 'conn', title: 'Conning', short: 'Conn', mount, unmount, update };
