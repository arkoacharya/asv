// Tuning view: the curated panels that are not camera panels (controller, detector, tracker),
// and the generic parameter browser: every parameter of every node in the ROS graph, from the
// node's own descriptors. Set live, revert to what the console first saw, export as YAML.

import { h, clear, fmt, isNum, DASH, debounce } from '../ui.js';
import { panelControl, valueEditor, rangeText } from '../widgets/params.js';

const CURATED = ['dp', 'detector', 'tracker'];
let ctx, nodesBox, tableBox, panelsBox, node = null, rows = [], filter = '', profiles = {}, timer = null, protectedNode = false, onlyChanged = false;

function mount(root, c) {
  ctx = c;
  panelsBox = h('div', { class: 'grid3' });
  nodesBox = h('div', { class: 'nodelist' });
  tableBox = h('div', {});
  root.append(h('h2', {}, 'Tuning'), panelsBox,
    h('h2', { style: { marginTop: '18px' } }, 'All parameters'),
    h('div', { class: 'tgrid' }, h('div', { class: 'panel flush' }, nodesBox), h('div', { class: 'panel' }, tableBox)));
  renderNodes();
  tableBox.append(h('div', { class: 'empty' }, 'Pick a node on the left: every parameter it declares, with its type, range and description, from the node itself.'));
  loadPanels();
  timer = setInterval(() => { loadPanels(); if (node) loadRows(false); }, 4000);
}

function unmount() { clearInterval(timer); }

function busy(el) { const a = document.activeElement; return a && el.contains(a) && a.matches('input, select'); }

async function loadPanels() {
  const r = await ctx.op('panels', { ids: CURATED }, { quiet: true });
  if (!r.ok || busy(panelsBox)) return;
  for (const g of new Set(r.data.panels.map(p => p.profiles).filter(Boolean))) {
    const pr = await ctx.op('profiles', { group: g }, { quiet: true });
    profiles[g] = pr.ok ? pr.data.items : [];
  }
  const can = ctx.store.can('params_set');
  clear(panelsBox);
  for (const p of r.data.panels) {
    const box = h('div', { class: 'panel' }, h('header', {}, h('h3', {}, p.title), h('span', { class: 'faint', style: { fontSize: '12px' } }, p.node)));
    if (p.profiles) box.append(profileRow(p.profiles, can));
    if (p.note) box.append(h('p', { class: 'muted', style: { fontSize: '12px', margin: '0 0 4px' } }, p.note));
    if (p.node_missing) box.append(h('div', { class: 'empty' }, `${p.node} is not running yet`));
    else for (const it of p.items) box.append(panelControl(it, { can, enabledBy: () => null, send: async (n, v, w) => {
      if (w && !(await ctx.confirmDialog('Change this setting?', w, 'Change'))) return false;
      const res = await ctx.op('params_set', { node: p.node, values: { [n]: v } });
      setTimeout(loadPanels, 300);
      return res.ok;
    } }));
    panelsBox.append(box);
  }
}

function profileRow(group, can) {
  const list = profiles[group] || [];
  const sel = h('select', {}, ...list.map(p => h('option', { value: p.name, title: p.about }, p.name + (p.origin === 'stock' ? '' : ` (${p.origin})`))));
  return h('div', { class: 'row', style: { marginBottom: '6px' } }, h('span', { class: 'muted' }, 'Gain set'), sel,
    h('button', { class: 'btn small primary', disabled: !can, onclick: async () => { await ctx.op('profile_apply', { group, name: sel.value }); loadPanels(); } }, 'Apply'),
    h('button', { class: 'btn small', disabled: !can, onclick: async () => {
      const name = await ctx.promptText('Save the live gains as', 'e.g. lake_chop_0930', '');
      if (name) { const about = await ctx.promptText('What is it for?', '', '', 0); await ctx.op('profile_save', { group, name, about: about || '' }); loadPanels(); }
    } }, 'Save as'));
}

function renderNodes() {
  const graph = (ctx.store.nodes && ctx.store.nodes.graph) || [];
  clear(nodesBox);
  nodesBox.append(h('div', { style: { padding: '8px', borderBottom: '1px solid var(--rule)' } }, h('b', {}, `${graph.length} nodes`), h('div', { class: 'muted', style: { fontSize: '12px' } }, 'from the live ROS graph')));
  for (const n of graph) nodesBox.append(h('button', { class: n === node ? 'on' : '', onclick: () => { node = n; renderNodes(); loadRows(true); } }, h('span', {}, n)));
  if (!graph.length) nodesBox.append(h('div', { class: 'empty' }, 'No nodes'));
}

async function loadRows(reset) {
  if (busy(tableBox) && !reset) return;
  const r = await ctx.op('params_list', { node }, { quiet: true });
  if (!r.ok) { clear(tableBox).append(h('div', { class: 'empty' }, r.msg)); rows = []; return; }
  rows = r.data.rows;
  protectedNode = r.data.protected;
  renderTable();
}

function renderTable() {
  const can = ctx.store.can('params_set') && !protectedNode;
  const shown = rows.filter(r => (!filter || r.name.toLowerCase().includes(filter) || (r.description || '').toLowerCase().includes(filter)) && (!onlyChanged || r.changed));
  const search = h('input', { type: 'search', placeholder: 'filter by name or description', value: filter, style: { width: '18em' } });
  search.oninput = debounce(() => { filter = search.value.toLowerCase(); renderTable(); const s = tableBox.querySelector('input[type=search]'); s.focus(); s.setSelectionRange(s.value.length, s.value.length); }, 200);
  const changedCb = h('input', { type: 'checkbox', checked: onlyChanged });
  changedCb.onchange = () => { onlyChanged = changedCb.checked; renderTable(); };
  const nChanged = rows.filter(r => r.changed).length;
  clear(tableBox).append(h('div', { class: 'row', style: { marginBottom: '8px' } }, h('h3', { style: { margin: 0 } }, node), search,
    h('label', { class: 'check' }, changedCb, `changed only (${nChanged})`), h('span', { class: 'grow' }),
    h('button', { class: 'btn small', disabled: !can || !nChanged, title: 'Set every changed parameter back to the value the console first saw on this node instance',
      onclick: async () => { if (await ctx.confirmDialog('Revert all changes?', `${nChanged} parameter(s) of ${node} go back to the values the console first saw.`, 'Revert')) { await ctx.op('params_revert', { node }); loadRows(true); } } }, 'Revert all'),
    h('a', { class: 'btn small', href: `api/download?what=params&node=${encodeURIComponent(node)}&changed=1`, style: { textDecoration: 'none' }, title: 'Only the values that differ: to fold into config/boat/ by hand' }, 'Export changed'),
    h('a', { class: 'btn small', href: `api/download?what=params&node=${encodeURIComponent(node)}`, style: { textDecoration: 'none' } }, 'Export all')));
  if (protectedNode) tableBox.append(h('div', { class: 'banner wait' }, h('b', {}, 'Safety node'), h('span', {}, 'Read-only from the console: its parameters change in its config file on the boat, never over Wi-Fi.')));
  const tbl = h('table', { class: 't ptable' }, h('tr', {}, h('th', {}, 'Parameter'), h('th', {}, 'Value'), h('th', {}, 'Type'), h('th', {}, 'Range'), h('th', {}, 'First seen')));
  for (const r of shown) {
    const set = async (v, undo) => {
      const res = await ctx.op('params_set', { node, values: { [r.name]: v } });
      if (!res.ok) undo(); else loadRows(true);
    };
    tbl.append(h('tr', { class: [r.changed ? 'changed' : '', r.read_only ? 'ro' : ''].join(' ') },
      h('td', {}, h('div', {}, r.name, r.init_only ? h('span', { class: 'pill', style: { marginLeft: '6px' }, title: 'read when the node starts' }, 'init') : null,
        r.read_only ? h('span', { class: 'pill', style: { marginLeft: '6px' } }, 'read-only') : null),
        r.description ? h('div', { class: 'desc' }, r.description) : null),
      h('td', { class: 'v' }, valueEditor(r, can, set)), h('td', { class: 'muted' }, r.type), h('td', { class: 'muted' }, rangeText(r)),
      h('td', { class: 'muted' }, r.changed ? String(Array.isArray(r.baseline) ? r.baseline.join(', ') : r.baseline) : '')));
  }
  tableBox.append(h('div', { class: 'scroll', style: { maxHeight: '62vh' } }, tbl));
  if (!shown.length) tableBox.append(h('div', { class: 'empty' }, 'No parameter matches'));
}

function update(kind) {
  if (kind === 'nodes') {
    const graph = (ctx.store.nodes && ctx.store.nodes.graph) || [];
    if (nodesBox.querySelectorAll('button').length !== graph.length) renderNodes();
  }
}

export default { id: 'tune', title: 'Tuning', short: 'Tune', mount, unmount, update };
