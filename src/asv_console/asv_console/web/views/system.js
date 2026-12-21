// System view: what runs on the boat (start what is missing; safety layers cannot be stopped
// from here), diagnostics, the Jetson, the console's own inputs, and the console's modes.

import { h, clear, fmt, fmtDur, isNum, DASH, held } from '../ui.js';
import { Plot } from '../widgets/plot.js';

let ctx, procBox, diagBox, jetBox, inBox, modeBox, simBox, plot;

function mount(root, c) {
  ctx = c;
  procBox = h('div', { class: 'panel' });
  diagBox = h('div', { class: 'panel' });
  jetBox = h('div', { class: 'panel' });
  inBox = h('div', { class: 'panel' });
  modeBox = h('div', { class: 'panel' });
  simBox = h('div', { class: 'panel' });
  const plotBox = h('div', { class: 'panel' }, h('h3', {}, 'Load history'));
  root.append(h('div', { class: 'grid2' }, h('div', { class: 'stack' }, modeBox, procBox), h('div', { class: 'stack' }, jetBox, plotBox, diagBox, inBox, simBox)));
  plot = new Plot(plotBox, { window: 900, unit: '', digits: 0, min: 0, max: 100, lines: [{ key: 'cpu', label: 'CPU %', colour: '--accent' }, { key: 'gpu', label: 'GPU %', colour: '--path' }, { key: 'temp', label: '°C', colour: '--port' }] });
  update('all');
}

function update(kind) {
  if (['nodes', 'all'].includes(kind) && !held(procBox)) renderProcs();
  if (['diag', 'all'].includes(kind)) renderDiag();
  if (['state', 'all'].includes(kind)) { renderJetson(); if (!held(modeBox)) renderModes(); }
  if (['series', 'all', 'mode'].includes(kind)) plot.draw(ctx.store.series.sys || []);
  if (['nodes', 'all'].includes(kind)) renderInputs();
}

function renderModes() {
  const a = ctx.store.auth;
  const can = ctx.store.can('competition_mode');
  const cb = h('input', { type: 'checkbox', checked: !!a.competition_mode, disabled: !ctx.store.mine });
  cb.onchange = async () => {
    const on = cb.checked;
    const ok = await ctx.confirmDialog(on ? 'Switch to competition mode?' : 'Switch to practice mode?', on
      ? 'While the boat is autonomous no command reaches it, the abort included (handbook 5.3), and a failed preflight cannot be overridden.'
      : 'The operator can abort and tune during a run again. Not possible while the boat is autonomous.', on ? 'Competition mode' : 'Practice mode');
    if (!ok) { cb.checked = !on; return; }
    const r = await ctx.op('competition_mode', { on });
    if (!r.ok) cb.checked = !on;
  };
  clear(modeBox).append(h('h3', {}, 'Console mode'),
    h('label', { class: 'check', style: { fontSize: '15px' } }, cb, h('b', {}, 'Competition mode')),
    h('p', { class: 'muted', style: { fontSize: '12.5px', maxWidth: '70ch' } },
      'Competition: during a run the console only watches (handbook 5.3: no control traffic while autonomous). Practice: abort and live tuning allowed, every change in the audit log.'),
    h('dl', { class: 'kv' }, h('dt', {}, 'Control'), h('dd', {}, a.holder || 'nobody'), h('dt', {}, 'Lease'), h('dd', {}, `${a.lease_s} s, renewed every 3 s`),
      h('dt', {}, 'Boat autonomous'), h('dd', {}, a.autonomous ? `yes (${a.autonomous_why})` : 'no'),
      h('dt', {}, 'Browsers connected'), h('dd', {}, String((ctx.store.state && ctx.store.state.clients) || 0))));
  const hello = ctx.store.hello;
  if (hello && hello.backend.simulated) renderSim();
  else simBox.classList.add('hide');
}

function renderSim() {
  simBox.classList.remove('hide');
  const faults = [['gnss_heading', 'GNSS heading invalid (NARROW_FLOAT)'], ['clock', 'Clock not disciplined (35 ms)'], ['camera', 'Camera silent'], ['imu', 'VN-200 silent'], ['estop', 'E-stop engaged']];
  if (simBox.childElementCount) return;
  simBox.append(h('h3', {}, 'Simulator faults'), h('p', { class: 'muted', style: { fontSize: '12.5px' } }, 'Practise the operator side: switch a fault on and watch the tiles, the preflight and the run react.'),
    ...faults.map(([k, t]) => {
      const cb = h('input', { type: 'checkbox' });
      cb.onchange = async () => { const r = await ctx.op('sim_fault', { name: k, on: cb.checked }); if (!r.ok) cb.checked = !cb.checked; };
      return h('label', { class: 'check', style: { display: 'flex', padding: '3px 0' } }, cb, t);
    }));
}

function renderProcs() {
  const n = ctx.store.nodes;
  clear(procBox).append(h('header', {}, h('h3', {}, 'Processes'), h('span', { class: 'muted' }, 'start what is missing')));
  if (!n) return;
  const can = ctx.store.can('process_start');
  const groups = n.groups.length ? n.groups : [{ id: null, title: 'All' }];
  for (const g of groups) {
    const items = n.processes.filter(p => !g.id || p.group === g.id);
    if (!items.length) continue;
    procBox.append(h('div', { class: 'pgroup' }, g.title), g.note ? h('div', { class: 'muted', style: { fontSize: '12px' } }, g.note) : null);
    for (const p of items) {
      const state = p.planned ? `not built (${p.planned})` : p.state;
      const lvl = p.owned || p.state === 'up (external)' ? 'ok' : p.state === 'partial' ? 'warn' : p.planned ? '' : '';
      const acts = h('div', { class: 'row' });
      if (!p.planned) {
        if (!p.owned) acts.append(h('button', { class: 'btn small', disabled: !can || p.state === 'up (external)', onclick: () => ctx.op('process_start', { name: p.name }) }, 'Start'));
        else if (!p.protected) acts.append(h('button', { class: 'btn small', disabled: !can, onclick: async () => {
          if (await ctx.confirmDialog(`Stop ${p.title}?`, `SIGINT to its process group, then SIGTERM, then SIGKILL. Command: ${p.command}`, 'Stop', true)) ctx.op('process_stop', { name: p.name });
        } }, p.stopping ? 'Stopping…' : 'Stop'));
        else acts.append(h('span', { class: 'pill', title: 'Safety layer: start here, stop only from a terminal on the boat' }, 'protected'));
      }
      const row = h('div', { class: 'proc' },
        h('div', {}, h('div', {}, h('span', { class: `dot ${lvl}` }), h('b', {}, p.title), ' ', h('span', { class: 'muted' }, state),
          p.pid ? h('span', { class: 'faint' }, ` pid ${p.pid}, ${fmtDur(Date.now() / 1000 - p.started)}`) : null,
          isNum(p.exit_code) ? h('span', { class: p.exit_code ? 'pill bad' : 'pill' }, `exit ${p.exit_code}`) : null),
          p.note ? h('div', { class: 'muted', style: { fontSize: '12px' } }, p.note) : null,
          p.nodes.length ? h('div', { class: 'faint', style: { fontSize: '12px' } }, `nodes ${p.nodes_up.length}/${p.nodes.length} up`) : null),
        acts);
      if (p.tail && p.tail.length && (p.owned || isNum(p.exit_code))) {
        const t = h('div', { class: 'tail mono' }, p.tail.join('\n'));
        row.append(t);
        setTimeout(() => { t.scrollTop = t.scrollHeight; });
      }
      procBox.append(row);
    }
  }
  procBox.append(h('div', { class: 'pgroup' }, `ROS graph (${n.graph.length})`), h('div', { class: 'muted mono', style: { columns: '2 14em' } }, n.graph.join('\n')));
}

function renderDiag() {
  const d = ctx.store.diag;
  clear(diagBox).append(h('header', {}, h('h3', {}, 'Diagnostics'), h('span', { class: 'muted' }, d && isNum(d.age_s) ? `${d.age_s.toFixed(0)} s ago` : '/diagnostics')));
  if (!d || !d.items.length) { diagBox.append(h('div', { class: 'empty' }, 'Nothing on /diagnostics yet')); return; }
  diagBox.append(h('div', { class: 'scroll', style: { maxHeight: '260px' } }, h('table', { class: 't' },
    ...d.items.map(x => h('tr', {}, h('td', {}, h('span', { class: `dot ${['ok', 'warn', 'bad', 'stale'][x.level] || ''}` }), x.name), h('td', { class: 'muted' }, x.message))))));
}

function renderJetson() {
  const s = ctx.store.state && ctx.store.state.sys;
  clear(jetBox).append(h('h3', {}, 'Jetson'));
  if (!s) { jetBox.append(h('div', { class: 'empty' }, 'No system data')); return; }
  jetBox.append(h('dl', { class: 'kv' },
    h('dt', {}, 'CPU'), h('dd', {}, `${fmt(s.cpu_percent, 0, ' %')}, load ${fmt(s.load1, 2)}`),
    h('dt', {}, 'GPU'), h('dd', {}, isNum(s.gpu_percent) ? fmt(s.gpu_percent, 0, ' %') : 'not readable here'),
    h('dt', {}, 'Hottest zone'), h('dd', {}, fmt(s.temp_c, 1, ' °C')),
    h('dt', {}, 'Memory'), h('dd', {}, `${fmt(s.mem_used_gb, 1)} of ${fmt(s.mem_total_gb, 1)} GB, swap ${fmt(s.swap_used_gb, 1)} GB`),
    h('dt', {}, 'Disk free'), h('dd', {}, `${fmt(s.disk_free_gb, 0)} of ${fmt(s.disk_total_gb, 0)} GB`),
    h('dt', {}, 'Power mode'), h('dd', {}, s.power_mode || DASH),
    h('dt', {}, 'Up'), h('dd', {}, fmtDur(s.uptime_s))),
    h('div', { class: 'bars', style: { marginTop: '8px' } }, ...(s.cores || []).map((v, i) => h('div', { title: `core ${i}: ${v}%` }, h('i', { style: { height: `${v}%` } }), h('span', {}, `${i}`)))),
    Object.keys(s.temps || {}).length ? h('div', { class: 'muted', style: { fontSize: '12px', marginTop: '6px' } }, Object.entries(s.temps).map(([k, v]) => `${k} ${v}°`).join(', ')) : null);
}

function renderInputs() {
  const n = ctx.store.nodes;
  clear(inBox).append(h('h3', {}, 'Console inputs'));
  if (!n) return;
  inBox.append(h('table', { class: 't' }, h('tr', {}, h('th', {}, 'Key'), h('th', { class: 'r' }, 'Rate'), h('th', { class: 'r' }, 'Age'), h('th', { class: 'r' }, 'Samples')),
    ...n.inputs.map(r => h('tr', { style: { color: r.stale ? 'var(--ink-3)' : '' } }, h('td', {}, r.key), h('td', { class: 'r' }, fmt(r.hz, 1, ' Hz')),
      h('td', { class: 'r' }, fmt(r.age_s, 1, ' s')), h('td', { class: 'r' }, r.count)))));
}

export default { id: 'system', title: 'System', short: 'System', mount, update };
