// Record view: start and stop a rosbag2 session (MCAP, zstd) with a preset, see the sessions
// on the boat. Missions with `record: {auto: true}` record themselves while RUNNING.
// Below: camera video for a chosen length (widgets/videorec.js, core/video.py).

import { h, clear, fmt, fmtDur, isNum, DASH } from '../ui.js';
import { VideoPanel } from '../widgets/videorec.js';

let ctx, cur, list, timer, video;

function mount(root, c) {
  ctx = c;
  cur = h('div', { class: 'panel' });
  list = h('div', { class: 'panel' });
  root.append(h('div', { class: 'grid2' }, cur, list));
  video = new VideoPanel(root, ctx);
  renderCurrent();
  loadList();
  timer = setInterval(() => { loadList(); video.load(); }, 5000);
}

function unmount() { clearInterval(timer); }

let label = '', preset = 'full';
function renderCurrent() {
  const s = ctx.store.state;
  const r = s && s.rec;
  const presets = (ctx.store.hello && ctx.store.hello.presets) || {};
  const can = ctx.store.can('record_start');
  clear(cur).append(h('h3', {}, 'Recording'));
  if (r && r.recording) {
    cur.append(h('div', { class: 'big', style: { color: 'var(--port)', fontSize: '20px', wordBreak: 'break-all' } }, '● ', r.name),
      h('dl', { class: 'kv', style: { marginTop: '8px' } }, h('dt', {}, 'Preset'), h('dd', {}, r.preset), h('dt', {}, 'Started by'), h('dd', {}, r.auto ? `mission ${r.auto}` : r.who),
        h('dt', {}, 'Elapsed'), h('dd', {}, fmtDur(r.elapsed_s)), h('dt', {}, 'Size'), h('dd', {}, fmt(r.size_mb, 0, ' MB')),
        h('dt', {}, 'Free disk'), h('dd', {}, fmt(r.free_gb, 1, ' GB'))),
      r.error ? h('div', { style: { color: 'var(--port)' } }, r.error) : null,
      r.tail && r.tail.length ? h('div', { class: 'mono muted', style: { whiteSpace: 'pre-wrap', marginTop: '6px' } }, r.tail.join('\n')) : null,
      h('div', { class: 'row', style: { marginTop: '10px' } }, h('button', { class: 'btn stop', disabled: !can, onclick: () => ctx.op('record_stop') }, 'Stop recording')));
    return;
  }
  const sel = h('select', {}, ...Object.entries(presets).map(([k, p]) => h('option', { value: k, selected: k === preset }, p.title)));
  const note = h('div', { class: 'muted', style: { fontSize: '12.5px' } });
  const showNote = () => { const p = presets[sel.value]; note.textContent = p ? (p.note || '') + (p.all ? ' Every topic except decoded images.' : ` ${p.topics.length} topics.`) : ''; };
  sel.onchange = () => { preset = sel.value; showNote(); };
  showNote();
  const lab = h('input', { type: 'text', placeholder: 'label, e.g. heading_study_thrusters_on', value: label, style: { width: '100%' } });
  lab.oninput = () => { label = lab.value; };
  cur.append(h('div', { class: 'stack' }, h('div', { class: 'row' }, h('span', { class: 'muted' }, 'Preset'), sel), note, lab,
    h('div', { class: 'row' }, h('button', { class: 'btn primary', disabled: !can, onclick: () => ctx.op('record_start', { label, preset }) }, 'Start recording'),
      h('span', { class: 'muted' }, r ? `free ${fmt(r.free_gb, 1, ' GB')}${r.last ? ', last: ' + r.last : ''}` : '')),
    r && r.error ? h('div', { style: { color: 'var(--port)' } }, r.error) : null,
    h('p', { class: 'muted', style: { fontSize: '12.5px' } }, 'A console.json beside each bag records who started it, the mission, and every parameter change and note made during it.')));
}

async function loadList() {
  const r = await ctx.op('record_list', {}, { quiet: true });
  clear(list).append(h('header', {}, h('h3', {}, 'Sessions on the boat'), r.ok ? h('span', { class: 'muted mono' }, r.data.dir) : null));
  if (!r.ok || !r.data.items.length) { list.append(h('div', { class: 'empty' }, 'No sessions yet')); return; }
  list.append(h('div', { class: 'scroll', style: { maxHeight: '70vh' } }, h('table', { class: 't' },
    h('tr', {}, h('th', {}, 'Session'), h('th', {}, 'Preset'), h('th', { class: 'r' }, 'Length'), h('th', { class: 'r' }, 'Size'), h('th', {}, 'By')),
    ...r.data.items.map(s => h('tr', {}, h('td', {}, s.name), h('td', { class: 'muted' }, s.preset || DASH), h('td', { class: 'r' }, isNum(s.duration_s) ? fmtDur(s.duration_s) : DASH),
      h('td', { class: 'r' }, fmt(s.size_mb, 0, ' MB')), h('td', { class: 'muted' }, s.auto ? 'mission' : s.who || DASH))))));
}

function update(kind) {
  if (kind === 'state') video && video.update();
  if (kind === 'state') {
    const a = document.activeElement;
    if (a && cur.contains(a) && a.matches('input, select')) return;
    renderCurrent();
  }
}

export default { id: 'record', title: 'Record', short: 'Record', mount, unmount, update };
