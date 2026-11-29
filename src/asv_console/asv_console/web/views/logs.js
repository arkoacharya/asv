// Logs view: /rosout from every node, the console's audit log (who changed what, allowed or
// refused), and operator notes that go into the log and the running recording.

import { h, clear, fmtTime, debounce } from '../ui.js';

let ctx, box, tab = 'log', level = 20, filter = '', paused = false, lastLen = -1;

function mount(root, c) {
  ctx = c;
  const tabs = h('div', { class: 'seg' }, ...[['log', 'Node logs'], ['audit', 'Audit']].map(([k, t]) =>
    h('button', { class: k === tab ? 'on' : '', onclick: e => { tab = k; for (const b of tabs.children) b.classList.toggle('on', b === e.currentTarget); lastLen = -1; render(); } }, t)));
  const lv = h('select', {}, ...[[10, 'debug'], [20, 'info'], [30, 'warn'], [40, 'error']].map(([v, t]) => h('option', { value: v, selected: v === level }, `${t} and above`)));
  lv.onchange = () => { level = +lv.value; lastLen = -1; render(); };
  const q = h('input', { type: 'search', placeholder: 'filter text or node', style: { width: '16em' } });
  q.oninput = debounce(() => { filter = q.value.toLowerCase(); lastLen = -1; render(); }, 200);
  const pause = h('label', { class: 'check' }, h('input', { type: 'checkbox', onchange: e => { paused = e.target.checked; if (!paused) { lastLen = -1; render(); } } }), 'Pause');
  const note = h('input', { type: 'text', placeholder: 'Operator note: what you see, what you changed, why', style: { flex: '1 1 20em' } });
  const send = async () => { if (!note.value.trim()) return; const r = await ctx.op('note', { text: note.value }); if (r.ok) note.value = ''; };
  note.addEventListener('keydown', e => { if (e.key === 'Enter') send(); });
  box = h('div', { class: 'logbox' });
  root.append(h('div', { class: 'row', style: { marginBottom: '8px' } }, tabs, lv, q, pause, h('span', { class: 'grow' }),
    h('a', { class: 'btn small', href: 'api/download?what=audit', style: { textDecoration: 'none' } }, 'Download audit log')),
    box, h('div', { class: 'row', style: { marginTop: '8px' } }, note, h('button', { class: 'btn', onclick: send, disabled: !ctx.store.can('note') }, 'Add note')));
  render();
}

function render() {
  if (paused) return;
  const src = tab === 'log' ? ctx.store.logs : ctx.store.audit;
  if (src.length === lastLen) return;
  lastLen = src.length;
  const atBottom = box.scrollHeight - box.scrollTop - box.clientHeight < 40;
  const rows = [];
  for (const r of src.slice(-1500)) {
    if (tab === 'log') {
      if (r.lvl < level) continue;
      const text = `${r.name} ${r.msg}`;
      if (filter && !text.toLowerCase().includes(filter)) continue;
      rows.push(h('div', { class: r.level }, h('span', { class: 't' }, fmtTime(r.t) + ' '), h('span', { class: 'n' }, `[${r.name}] `), r.msg));
    } else {
      const text = `${r.who} ${r.op} ${JSON.stringify(r.args)} ${r.msg}`;
      if (filter && !text.toLowerCase().includes(filter)) continue;
      rows.push(h('div', { class: r.ok ? '' : 'ERROR' }, h('span', { class: 't' }, fmtTime(r.t) + ' '), h('span', { class: 'n' }, `${r.who} `),
        `${r.ok ? '✓' : '✕ refused'} ${r.op} ${Object.keys(r.args || {}).length ? JSON.stringify(r.args) : ''}  ${r.msg || ''}`));
    }
  }
  box.replaceChildren(...rows);
  if (!rows.length) box.append(h('div', { class: 'faint' }, 'Nothing yet'));
  if (atBottom) box.scrollTop = box.scrollHeight;
}

function update(kind) { if ((kind === 'log' && tab === 'log') || (kind === 'audit' && tab === 'audit')) render(); }

export default { id: 'logs', title: 'Logs', short: 'Logs', mount, update };
