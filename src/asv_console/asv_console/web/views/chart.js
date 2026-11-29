// Chart view: the whole course in metres from the datum, with every track the boat holds.

import { h, clear, fmt, isNum, DASH, classColour, fmtLat, fmtLon } from '../ui.js';
import { ChartCanvas, enuToGeo } from '../widgets/map.js';

let ctx, chart, cursorEl, side, trackBox;

function mount(root, c) {
  ctx = c;
  const cv = h('canvas');
  cursorEl = h('div', { class: 'cursor' }, 'cursor');
  const ctl = h('div', { class: 'chartctl' },
    h('div', { class: 'panel row' },
      h('button', { class: 'btn small', onclick: () => { chart.follow = true; chart.draw(); } }, 'Follow boat'),
      h('button', { class: 'btn small', onclick: () => chart.fit() }, 'Whole course'),
      h('button', { class: 'btn small ghost', onclick: () => { chart.scale *= 1.5; chart.draw(); } }, '+'),
      h('button', { class: 'btn small ghost', onclick: () => { chart.scale /= 1.5; chart.draw(); } }, '−')));
  const box = h('div', { class: 'chartfull' }, cv, ctl, cursorEl);
  trackBox = h('div', { class: 'panel' });
  side = h('div', { class: 'stack' }, legend(), trackBox, courseBox());
  root.append(h('div', { class: 'camgrid' }, box, side));
  chart = new ChartCanvas(cv, { scale: 6, onCursor: showCursor });
  update('all');
}

function legend() {
  const item = (sw, t) => h('div', { class: 'row', style: { gap: '6px' } }, sw, h('span', {}, t));
  const line = (col, dash) => h('span', { style: { display: 'inline-block', width: '22px', borderTop: `2px ${dash ? 'dashed' : 'solid'} var(${col})` } });
  return h('div', { class: 'panel' }, h('h3', {}, 'Key'),
    h('div', { class: 'stack', style: { gap: '4px', fontSize: '13px' } },
      item(line('--port', true), 'Geofence (course file)'), item(line('--path', true), 'Planned path'), item(line('--track'), 'Trail and course over ground (10 s)'),
      item(h('span', { class: 'swatch', style: { background: 'var(--ink)' } }), 'Boat: dark = GNSS heading, amber = IMU yaw only'),
      item(h('span', { class: 'swatch', style: { borderRadius: '50%', background: 'var(--port)' } }), 'Track (faded: not confirmed yet)'),
      item(h('span', { style: { color: 'var(--accent)', fontWeight: 700 } }, '◇'), 'Task hint (±10 m: aims a search, nothing more)'),
      h('div', { class: 'muted', style: { fontSize: '12px' } }, 'Wheel: zoom. Drag: pan. Shift-drag: measure. Double-click: follow the boat.')));
}

function courseBox() {
  const b = h('div', { class: 'panel', id: 'coursebox' });
  return b;
}

function showCursor(w, measure) {
  const map = ctx.store.map;
  const g = map && map.datum ? enuToGeo(map.datum, w[0], w[1]) : null;
  cursorEl.textContent = `${w[0].toFixed(1)} E  ${w[1].toFixed(1)} N m` + (g ? `   ${g[0].toFixed(7)}, ${g[1].toFixed(7)}` : '');
}

function unmount() { chart && chart.destroy(); }

function update(kind) {
  const s = ctx.store.state;
  if (['map', 'course', 'all', 'state', 'mode'].includes(kind)) chart.set(ctx.store.map, ctx.store.course, s && s.detections);
  if (kind === 'map' || kind === 'all') renderTracks();
  if (kind === 'course' || kind === 'all') renderCourse();
}

function renderTracks() {
  const map = ctx.store.map;
  const tr = (map && map.tracks) || [];
  clear(trackBox).append(h('header', {}, h('h3', {}, 'Tracks'), h('span', { class: 'muted' }, `${tr.length}, ${tr.filter(t => t.confirmed).length} confirmed`)));
  if (!tr.length) { trackBox.append(h('div', { class: 'empty' }, 'No tracks (tracker not running, or nothing seen yet)')); return; }
  const b = map.boat;
  trackBox.append(h('div', { class: 'scroll', style: { maxHeight: '340px' } }, h('table', { class: 't' },
    h('tr', {}, h('th', {}, '#'), h('th', {}, 'Class'), h('th', { class: 'r' }, 'E, N m'), h('th', { class: 'r' }, 'σ'), h('th', { class: 'r' }, 'Dist')),
    ...tr.slice().sort((a, c) => a.id - c.id).map(t => h('tr', { style: { opacity: t.confirmed === false ? 0.55 : 1 } },
      h('td', {}, t.id), h('td', {}, h('span', { class: 'swatch', style: { background: classColour(t.colour || t.cls) } }), t.cls),
      h('td', { class: 'r' }, `${fmt(t.e, 1)}, ${fmt(t.n, 1)}`), h('td', { class: 'r' }, fmt(t.sd, 2)),
      h('td', { class: 'r' }, b && isNum(b.e) ? fmt(Math.hypot(t.e - b.e, t.n - b.n), 1, ' m') : DASH))))));
}

function renderCourse() {
  const box = document.getElementById('coursebox');
  if (!box) return;
  const c = ctx.store.course;
  clear(box).append(h('h3', {}, 'Course'));
  if (!c || !c.course) { box.append(h('div', { class: 'empty' }, 'No course file: select a mission (its course: key) to show the geofence and task hints.')); return; }
  const map = ctx.store.map;
  box.append(h('div', { class: 'kv' }, h('dt', {}, 'File'), h('dd', {}, c.file), h('dt', {}, 'Name'), h('dd', {}, c.course.name),
    h('dt', {}, 'For mission'), h('dd', {}, c.mission || DASH),
    h('dt', {}, 'Datum'), h('dd', {}, map && map.datum ? `${fmtLat(map.datum.lat)} ${fmtLon(map.datum.lon)}` : DASH)),
    c.course.note ? h('p', { class: 'muted', style: { fontSize: '12px' } }, c.course.note) : null,
    h('div', { class: 'row', style: { marginTop: '6px' } }, h('button', { class: 'btn small', disabled: !ctx.store.can('datum_reset'),
      title: 'The next good fix becomes the map origin (display only; the localization datum is separate, D-005)',
      onclick: () => ctx.op('datum_reset') }, 'Reset map datum')));
}

export default { id: 'chart', title: 'Chart', short: 'Chart', mount, unmount, update };
