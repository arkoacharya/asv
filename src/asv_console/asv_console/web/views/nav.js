// Navigation view: GNSS, dual-antenna heading, the VN-200, and the plots that answer the
// questions this stack keeps asking: does the UM982 heading agree with the VN-200 and the
// magnetometer (T-111, D-004)? Is the clock disciplined (D-019)? How hard is the hull rolling?

import { h, clear, fmt, isNum, DASH, fmtLat, fmtLon, deg3, sourceName } from '../ui.js';
import { Plot } from '../widgets/plot.js';
import { drawAttitude, drawCompass } from '../widgets/instruments.js';

let ctx, boxes = {}, plots = {}, win = 120;

function mount(root, c) {
  ctx = c;
  boxes = { gnss: h('div', { class: 'panel' }), heading: h('div', { class: 'panel' }), imu: h('div', { class: 'panel' }) };
  root.append(h('div', { class: 'grid3' }, boxes.gnss, boxes.heading, boxes.imu));
  const plotsBox = h('div', { class: 'grid2', style: { marginTop: '10px' } });
  const winSel = h('div', { class: 'seg' }, ...[[60, '1 min'], [120, '2 min'], [300, '5 min'], [900, '15 min']].map(([s, t]) =>
    h('button', { class: s === win ? 'on' : '', onclick: e => { win = s; for (const p of Object.values(plots)) p.setWindow(s); for (const b of winSel.children) b.classList.toggle('on', b === e.currentTarget); draw(); } }, t)));
  root.append(h('div', { class: 'row', style: { margin: '12px 0 0' } }, h('h3', { style: { margin: 0 } }, 'History'), h('span', { class: 'grow' }), winSel), plotsBox);
  const mk = (title, note, opts) => {
    const p = h('div', { class: 'panel' }, h('header', {}, h('h3', {}, title), h('span', { class: 'muted', style: { fontSize: '12px' } }, note)));
    plotsBox.append(p);
    return new Plot(p, Object.assign({ window: win }, opts));
  };
  plots.heading = mk('Heading: UM982 vs VN-200 vs magnetic', 'T-111 heading study', { circular: true, unit: '°', digits: 1, minSpan: 4,
    lines: [{ key: 'gnss', label: 'UM982', colour: '--ink' }, { key: 'vn200', label: 'VN-200 yaw', colour: '--path' }, { key: 'mag', label: 'magnetic', colour: '--amber' }] });
  plots.heading_diff = mk('Heading differences', 'minus UM982, deg (D-004 evidence)', { unit: '°', digits: 1, minSpan: 4,
    lines: [{ key: 'vn200', label: 'VN-200 - UM982', colour: '--path' }, { key: 'mag', label: 'magnetic - UM982', colour: '--amber' }] });
  plots.attitude = mk('Roll and pitch', 'VN-200, deg', { unit: '°', digits: 1, minSpan: 2,
    lines: [{ key: 'roll', label: 'roll', colour: '--port' }, { key: 'pitch', label: 'pitch', colour: '--stbd' }] });
  plots.speed = mk('Speed over ground', 'position in use, m/s', { unit: ' m/s', digits: 2, min: 0, minSpan: 0.5, lines: [{ key: 'sog', label: 'SOG', colour: '--accent' }] });
  plots.yawrate = mk('Yaw rate', 'VN-200 gyro, deg/s', { unit: '°/s', digits: 1, minSpan: 2, lines: [{ key: 'r', label: 'yaw rate', colour: '--path' }] });
  plots.gnss = mk('Satellites', 'UM982', { digits: 0, minSpan: 4, lines: [{ key: 'sats', label: 'used', colour: '--accent' }, { key: 'tracked', label: 'tracked', colour: '--ink-3' }] });
  plots.sigma = mk('Position sigma', 'UM982, 1 sigma, m', { digits: 2, min: 0, minSpan: 0.5, unit: ' m', lines: [{ key: 'h', label: 'horizontal', colour: '--accent' }, { key: 'v', label: 'vertical', colour: '--amber' }] });
  plots.clock = mk('Clock offset (host minus GNSS)', 'chrony + PPS: under 2 ms (D-019)', { unit: ' ms', digits: 2, minSpan: 1, lines: [{ key: 'offset_ms', label: 'offset', colour: '--accent' }] });
  update('all');
}

function draw() {
  for (const [k, p] of Object.entries(plots)) p.draw(ctx.store.series[k] || []);
}

function kv(...pairs) {
  const dl = h('dl', { class: 'kv' });
  for (let i = 0; i < pairs.length; i += 2) dl.append(h('dt', {}, pairs[i]), h('dd', {}, pairs[i + 1]));
  return dl;
}

// which sensor is in use, and what each one says about itself (T-301)
function sourceRow(src, sel) {
  return h('b', { style: { color: src === sel ? '' : 'var(--amber)' } }, sourceName(src) + (src === sel ? '' : ` (selected: ${sourceName(sel)})`));
}

function sourceRows(list) {
  return (list || []).flatMap(s => [`· ${sourceName(s.name)}`, h('span', { class: 'muted' }, s.reason)]);
}

function update(kind) {
  if (kind === 'series' || kind === 'all' || kind === 'mode') draw();
  const s = ctx.store.state;
  if (!s || !['state', 'all', 'mode'].includes(kind)) return;
  const n = s.nav || {};
  const tiles = Object.fromEntries((s.tiles || []).map(t => [t.id, t]));
  const head = (box, title, tile) => clear(box).append(h('header', {}, h('h3', {}, title),
    tile ? h('span', { class: `pill ${tile.level === 'ok' ? 'ok' : tile.level === 'warn' ? 'warn' : tile.level === 'bad' ? 'bad' : ''}`, title: tile.why }, tile.value) : null));
  head(boxes.gnss, 'Position in use', tiles.gnss);
  boxes.gnss.append(h('div', { class: 'big', style: { fontSize: '20px', margin: '2px 0 6px' } }, `${fmtLat(n.lat)}  ${fmtLon(n.lon)}`),
    kv('From', sourceRow(n.pos_src, n.pos_sel), ...sourceRows(n.pos), 'Decimal', isNum(n.lat) ? `${n.lat.toFixed(7)}, ${n.lon.toFixed(7)}` : DASH, 'Map E, N', isNum(n.e) ? `${n.e.toFixed(2)}, ${n.n.toFixed(2)} m` : DASH,
      'σ', fmt(n.sig, 2, ' m'), 'UM982 solution', `${n.ptype_name || DASH}${n.diff_age ? `, corrections ${n.diff_age} s old` : ''}`,
      'UM982 satellites', `${n.sats ?? DASH} used of ${n.tracked ?? DASH}`,
      'UM982 σ e / n / up', `${fmt(n.sig_e, 2)} / ${fmt(n.sig_n, 2)} / ${fmt(n.sig_u, 2)} m`,
      'Ellipsoid height', fmt(n.alt, 2, ' m'), 'Speed / course', `${fmt(n.sog, 2, ' m/s')}, ${deg3(n.cog)}`,
      'Rates', `position ${fmt(n.pos_hz, 1, ' Hz')}, heading ${fmt(n.hdg_hz, 1, ' Hz')}`,
      'Clock', `${fmt(n.clock_ms, 2, ' ms')} ${tiles.time ? '(' + tiles.time.sub + ')' : ''}`));
  head(boxes.heading, 'Heading', tiles.heading);
  const cv = h('canvas', { style: { width: '130px', height: '130px', flex: '0 0 130px' } });
  boxes.heading.append(h('div', { class: 'row', style: { alignItems: 'flex-start', flexWrap: 'nowrap' } }, cv,
    kv('In use', isNum(n.hdg) ? `${fmt(n.hdg, 1, '°')}${n.hdg_valid ? '' : ' (compass only)'}` : 'none', 'From', sourceRow(n.hdg_src, n.hdg_sel),
      ...sourceRows(n.hdgs), 'UM982', n.um_valid ? `${fmt(n.um_hdg, 2, '°')} ± ${fmt(n.um_sd, 2, '°')}` : h('span', { style: { color: 'var(--port)' } }, 'invalid'),
      'Solution', n.hdg_type || DASH, 'Why not valid', n.um_valid ? DASH : (n.hdg_reason || DASH),
      'Baseline', `${fmt(n.baseline_m, 3, ' m')} (expected ${fmt(n.baseline_expected_m, 3, ' m')})`,
      'VN-200 yaw', `${fmt(n.yaw_vn, 1, '°')}`, 'Magnetic', `${fmt(n.mag_hdg, 1, '°')}, |B| ${fmt(n.b_ut, 1, ' µT')}`,
      'UM982 - VN-200', isNum(n.um_hdg) && isNum(n.yaw_vn) ? fmt(((n.um_hdg - n.yaw_vn + 540) % 360) - 180, 1, '°') : DASH)));
  drawCompass(cv, { heading: n.hdg, valid: n.hdg_valid, vn: n.yaw_vn, mag: n.mag_hdg, cog: n.cog, sog: n.sog });
  head(boxes.imu, 'Attitude (VN-200)', tiles.imu);
  const av = h('canvas', { style: { width: '130px', height: '130px', flex: '0 0 130px' } });
  boxes.imu.append(h('div', { class: 'row', style: { alignItems: 'flex-start', flexWrap: 'nowrap' } }, av,
    kv('Roll', fmt(n.roll, 2, '°'), 'Pitch', fmt(n.pitch, 2, '°'), 'Rates (deg/s)', `${fmt(n.gx, 1)}, ${fmt(n.gy, 1)}, ${fmt(n.gz, 1)}`,
      'Accel (m/s²)', `${fmt(n.ax, 2)}, ${fmt(n.ay, 2)}, ${fmt(n.az, 2)}`, 'Status', tiles.imu ? tiles.imu.why : DASH)));
  drawAttitude(av, n.roll, n.pitch);
}

export default { id: 'nav', title: 'Navigation', short: 'Nav', mount, update };
