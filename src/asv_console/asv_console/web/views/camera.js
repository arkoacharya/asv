// Camera view: the feed in any of its four forms, depth under the cursor, a snapshot for the
// dataset, display brightness for glare, and every camera control the driver exposes, with
// named profiles per light condition.

import { h, $, clear, fmt, isNum, DASH, classColour } from '../ui.js';
import { CamFeed } from '../widgets/camfeed.js';
import { panelControl } from '../widgets/params.js';
import { VideoButton } from '../widgets/videorec.js';

const PANEL_IDS = ['cam_exposure', 'cam_colour', 'cam_stream', 'cam_stereo', 'horizon_ae'];
let ctx, cam, side, detBox, statusBox, vidBtn, panels = [], profiles = {}, timer = null;

function mount(root, c) {
  ctx = c;
  const left = h('div', {});
  side = h('div', { class: 'stack' });
  root.append(h('div', { class: 'camgrid' }, left, side));
  const views = [['annotated', 'Detections'], ['colour', 'Colour'], ['blend', 'Colour + depth'], ['depth', 'Depth']];
  const seg = h('div', { class: 'seg', role: 'group' }, ...views.map(([v, t]) => h('button', { 'data-v': v, class: v === 'annotated' ? 'on' : '',
    onclick: e => { cam.set(v); for (const b of seg.children) b.classList.toggle('on', b === e.currentTarget); } }, t)));
  const width = h('select', { title: 'Stream width: smaller costs less Wi-Fi' }, ...[640, 960, 1280, 1920].map(w => h('option', { value: w, selected: w === 960 }, `${w} px`)));
  width.onchange = () => cam.set(null, +width.value);
  const fps = h('select', { title: 'Stream rate' }, ...[2, 5, 10].map(f => h('option', { value: f, selected: f === 10 }, `${f} fps`)));
  fps.onchange = () => cam.set(null, null, +fps.value);
  const bright = h('input', { type: 'range', min: 50, max: 200, value: 100, style: { width: '110px' }, title: 'Display only: the camera does not change' });
  const contrast = h('input', { type: 'range', min: 50, max: 200, value: 100, style: { width: '110px' }, title: 'Display only' });
  const applyFilter = () => cam.setFilter(+bright.value, +contrast.value);
  let vidHolder;
  bright.oninput = contrast.oninput = applyFilter;
  left.append(h('div', { class: 'camtools' }, seg, width, fps,
    h('span', { class: 'muted', style: { fontSize: '12.5px' } }, 'Display'), bright, contrast,
    h('button', { class: 'btn small ghost', onclick: () => { bright.value = 100; contrast.value = 100; applyFilter(); } }, 'Reset'),
    h('span', { class: 'grow' }),
    vidHolder = h('span', {}),
    h('button', { class: 'btn small', onclick: () => ctx.op('snapshot', { label: 'frame' }), title: 'Full-resolution JPEG + detections + pose, for the dataset' }, 'Snapshot'),
    h('button', { class: 'btn small', onclick: restartCamera, title: 'Stop and start the camera so i_ parameters take effect (10-20 s dark)' }, 'Restart camera')));
  vidBtn = new VideoButton(vidHolder, ctx);
  cam = new CamFeed(left, { view: 'annotated', width: 960, fps: 10 });
  left.append(h('p', { class: 'muted', style: { fontSize: '12.5px' } },
    'Hover for the depth under the cursor (7 x 7 median, aligned to colour); click to pin a point. Display brightness and contrast change only this screen.'));
  statusBox = h('div', { class: 'panel' });
  detBox = h('div', { class: 'panel' });
  left.append(h('div', { class: 'grid2', style: { marginTop: '10px' } }, statusBox, detBox));
  loadPanels();
  timer = setInterval(loadPanels, 5000);
  update('state');
}

function unmount() { cam && cam.close(); clearInterval(timer); }

async function restartCamera() {
  if (!(await ctx.confirmDialog('Restart the camera?', 'The camera stops and starts again with its i_ parameters: no images for 10-20 s. Refused while a mission runs.', 'Restart')))
    return;
  ctx.op('camera_restart');
}

async function loadPanels(force = false) {
  const r = await ctx.op('panels', { ids: PANEL_IDS }, { quiet: true });
  if (!r.ok) return;
  panels = r.data.panels;
  for (const g of new Set(panels.map(p => p.profiles).filter(Boolean))) {
    const pr = await ctx.op('profiles', { group: g }, { quiet: true });
    profiles[g] = pr.ok ? pr.data.items : [];
  }
  const a = document.activeElement;
  if (a && side.contains(a) && a.matches('input, select') && !force) return;   // do not yank a control from under the mouse
  renderSide();
}

function enabledBy(panel) {
  return name => {
    for (const p of panels) for (const it of p.items) if (it.param === name && it.row) return !!it.row.value;
    return null;
  };
}

async function send(node, name, value, warn) {
  if (warn && !(await ctx.confirmDialog('Change this setting?', warn, 'Change'))) return false;
  const r = await ctx.op('params_set', { node, values: { [name]: value } });
  setTimeout(() => loadPanels(true), 300);
  return r.ok;
}

function renderSide() {
  clear(side);
  const can = ctx.store.can('params_set');
  const groups = new Set();
  for (const p of panels) {
    const box = h('div', { class: 'panel' });
    box.append(h('header', {}, h('h3', {}, p.title), h('span', { class: 'faint', style: { fontSize: '12px' } }, p.node)));
    if (p.profiles && !groups.has(p.profiles)) {
      groups.add(p.profiles);
      box.append(profileBar(p.profiles, can));
    }
    if (p.node_missing) {
      box.append(h('div', { class: 'empty' }, `${p.node} is not running`));
      side.append(box);
      continue;
    }
    if (p.note) box.append(h('p', { class: 'muted', style: { fontSize: '12px', margin: '0 0 4px' } }, p.note));
    for (const it of p.items) box.append(panelControl(it, { can, enabledBy: enabledBy(p), send: (n, v, w) => send(p.node, n, v, w) }));
    side.append(box);
  }
  if (!can) side.prepend(h('div', { class: 'empty' }, ctx.store.runLock ? 'RUN LOCK: settings are frozen during the run.' : 'Take control (top right) to change camera settings.'));
}

function profileBar(group, can) {
  const list = profiles[group] || [];
  const sel = h('select', {}, ...list.map(p => h('option', { value: p.name, title: p.about }, `${p.name}${p.origin === 'stock' ? '' : ' (' + p.origin + ')'}`)));
  const about = h('div', { class: 'muted', style: { fontSize: '12px' } }, list[0] ? list[0].about : 'no profiles');
  sel.onchange = () => { const p = list.find(x => x.name === sel.value); about.textContent = p ? p.about : ''; };
  return h('div', { style: { padding: '6px 0 8px', borderBottom: '1px solid var(--rule-2)', marginBottom: '4px' } },
    h('div', { class: 'row' }, h('span', { class: 'muted' }, 'Profile'), sel,
      h('button', { class: 'btn small primary', disabled: !can, onclick: async () => { await ctx.op('profile_apply', { group, name: sel.value }); loadPanels(); } }, 'Apply'),
      h('button', { class: 'btn small', disabled: !can, onclick: async () => {
        const name = await ctx.promptText('Save the live settings as a profile', 'Letters, digits, - and _. Saving over a stock name keeps the stock one in git.', 'e.g. sarasota_noon');
        if (!name) return;
        const about = await ctx.promptText('What is it for?', 'One line: the light, the place, what you checked.', '', 0);
        const r = await ctx.op('profile_save', { group, name, about: about || '' });
        if (r.ok) { profiles[group] = r.data.items; renderSide(); }
      } }, 'Save as'),
      h('button', { class: 'btn small ghost', disabled: !can, onclick: async () => {
        const r = await ctx.op('profile_delete', { group, name: sel.value });
        if (r.ok) { profiles[group] = r.data.items; renderSide(); }
      } }, 'Delete')), about);
}

function update(kind) {
  const s = ctx.store.state;
  if (!s || (kind !== 'state' && kind !== 'mode')) return;
  vidBtn && vidBtn.update();
  cam.drawHud(s);
  const cs = s.cam;
  clear(statusBox).append(h('header', {}, h('h3', {}, 'Camera health'), cs ? h('span', { class: `pill ${['ok', 'warn', 'bad'][cs.level] || 'bad'}` }, ['OK', 'WARN', 'ERROR'][cs.level] || '?') : null));
  if (!cs) statusBox.append(h('div', { class: 'empty' }, 'No camera status (camera_monitor not running)'));
  else {
    statusBox.append(h('div', { class: 'muted', style: { marginBottom: '6px' } }, cs.message),
      h('table', { class: 't' }, h('tr', {}, h('th', {}, 'Stream'), h('th', { class: 'r' }, 'Rate'), h('th', { class: 'r' }, 'Expected'), h('th', { class: 'r' }, 'Age p50'), h('th', { class: 'r' }, 'p95')),
        ...(cs.streams || []).map(x => h('tr', {}, h('td', {}, x.name), h('td', { class: 'r' }, fmt(x.rate_hz, 1, ' Hz')), h('td', { class: 'r' }, fmt(x.expected_hz, 0, ' Hz')),
          h('td', { class: 'r' }, fmt(x.age_p50_ms, 0, ' ms')), h('td', { class: 'r' }, fmt(x.age_p95_ms, 0, ' ms'))))),
      h('div', { class: 'kv', style: { marginTop: '8px' } }, h('dt', {}, 'Chip temperature'), h('dd', {}, fmt(cs.chip_c, 0, ' °C')),
        h('dt', {}, 'Restarts / outages'), h('dd', {}, `${cs.restarts ?? DASH} / ${cs.outages ?? DASH}`)));
  }
  const d = s.detections || [];
  clear(detBox).append(h('header', {}, h('h3', {}, 'Detections'), h('span', { class: 'muted' }, `${d.length} in the last frame`)));
  if (!d.length) detBox.append(h('div', { class: 'empty' }, 'None'));
  else detBox.append(h('div', { class: 'detlist' }, h('table', { class: 't' },
    h('tr', {}, h('th', {}, 'Class'), h('th', { class: 'r' }, 'Range'), h('th', { class: 'r' }, 'Bearing'), h('th', { class: 'r' }, 'Conf'), h('th', { class: 'r' }, 'Box px')),
    ...[...d].sort((a, b) => (a.range_m ?? 99) - (b.range_m ?? 99)).map(x => h('tr', {},
      h('td', {}, h('span', { class: 'swatch', style: { background: classColour(x.colour || x.cls) } }), x.cls),
      h('td', { class: 'r' }, fmt(x.range_m, 2, ' m')), h('td', { class: 'r' }, fmt(x.bearing_deg, 1, '°')), h('td', { class: 'r' }, fmt(x.conf, 2)),
      h('td', { class: 'r' }, isNum(x.w) ? `${Math.round(x.w * 1920)} x ${Math.round(x.h * 1200)}` : DASH))))));
}

export default { id: 'camera', title: 'Camera', short: 'Camera', mount, unmount, update };
