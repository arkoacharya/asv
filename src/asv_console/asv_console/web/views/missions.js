// Missions view: pick a mission file, set its parameters for this run, go through the
// preflight (automatic checks from the status tiles plus the manual checklist), start it, and
// watch it. Mission files live in asv_bringup/config/missions/ (README there).

import { h, clear, fmt, fmtDur, isNum, DASH } from '../ui.js';

let ctx, listBox, detail, selected = null, info = null, values = {}, timer = null, waitStart = null, forceReason = '';

function mount(root, c) {
  ctx = c;
  listBox = h('div', { class: 'mlist' });
  detail = h('div', { class: 'stack' });
  root.append(h('div', { class: 'mgrid' }, h('div', {}, h('h2', {}, 'Missions'), listBox,
    h('p', { class: 'muted', style: { fontSize: '12px' } }, 'Files in asv_bringup/config/missions/. A new file or parameter appears here without a code change.')), detail));
  selected = (ctx.store.state && ctx.store.state.selected_mission) || (ctx.store.state && ctx.store.state.run && ctx.store.state.run.mission) || null;
  renderList();
  if (selected) load(selected, false);
  timer = setInterval(() => { if (selected) refresh(); }, 2000);
}

function unmount() { clearInterval(timer); }

function renderList() {
  const items = (ctx.store.missions && ctx.store.missions.items) || [];
  clear(listBox);
  if (!items.length) { listBox.append(h('div', { class: 'empty' }, 'No mission files found')); return; }
  let kind = '';
  for (const m of items) {
    if (m.kind !== kind) { kind = m.kind; listBox.append(h('div', { class: 'pgroup' }, { competition: 'Competition runs', practice: 'Practice', test: 'Tests', bench: 'Bench' }[kind] || kind)); }
    listBox.append(h('button', { class: m.id === selected ? 'on' : '', onclick: () => load(m.id, true) },
      h('div', { class: 'ttl' }, m.title),
      h('div', { class: 'kind' }, `${m.tasks.map(t => t.id).join(', ')}${m.budget_s ? ' · ' + fmtDur(m.budget_s) : ''}`),
      m.errors.length ? h('div', { style: { color: 'var(--port)', fontSize: '12px' } }, `${m.errors.length} error(s) in the file`) : null));
  }
}

async function load(id, user) {
  if (id !== selected) { values = {}; waitStart = null; forceReason = ''; }
  selected = id;
  renderList();
  if (user && ctx.store.mine) ctx.op('mission_select', { id }, { quiet: true });
  await refresh();
}

async function refresh() {
  const r = await ctx.op('mission_get', { id: selected }, { quiet: true });
  if (!r.ok) { clear(detail).append(h('div', { class: 'empty' }, r.msg)); return; }
  info = r.data;
  const a = document.activeElement;
  if (a && detail.contains(a) && a.matches('input, select, textarea')) { renderPreflightOnly(); return; }
  render();
}

function render() {
  const m = info.mission;
  if (waitStart === null) waitStart = m.kind === 'competition';
  clear(detail);
  const head = h('div', { class: 'panel' },
    h('header', {}, h('h2', { style: { margin: 0 } }, m.title), h('span', { class: 'pill' }, m.kind)),
    m.description ? h('p', { style: { margin: '0 0 8px', maxWidth: '78ch' } }, m.description) : null,
    h('dl', { class: 'kv' }, h('dt', {}, 'File'), h('dd', {}, m.file), h('dt', {}, 'Behaviour tree'), h('dd', {}, m.tree),
      h('dt', {}, 'Course'), h('dd', {}, m.course || DASH), h('dt', {}, 'Time budget'), h('dd', {}, m.budget_s ? fmtDur(m.budget_s) : DASH),
      h('dt', {}, 'Records'), h('dd', {}, m.record && m.record.auto ? `automatically (${m.record.preset || 'full'})` : 'no')));
  for (const e of m.errors) head.append(h('div', { style: { color: 'var(--port)' } }, '✕ ' + e));
  for (const w of m.warnings) head.append(h('div', { style: { color: 'var(--amber)', fontSize: '12.5px' } }, '! ' + w));
  detail.append(head);
  const tasks = h('div', { class: 'panel' }, h('h3', {}, 'Tasks'),
    h('table', { class: 't' }, h('tr', {}, h('th', {}, 'Task'), h('th', {}, 'Name'), h('th', {}, 'Tier'), h('th', {}, 'Skill')),
      ...m.tasks.map(t => h('tr', {}, h('td', {}, t.id), h('td', {}, t.name), h('td', {}, h('span', { class: `pill ${t.tier === 'disruptive' ? 'ok' : t.tier === 'advanced' ? 'info' : ''}` }, t.tier)), h('td', { class: 'muted' }, t.skill || DASH)))));
  if (m.sequence && m.sequence.length) tasks.append(h('div', { class: 'muted', style: { marginTop: '10px', fontSize: '12.5px', lineHeight: 1.6 } },
    'Sequence: ', ...m.sequence.flatMap((s, i) => [i ? ' → ' : '', h('span', { style: { color: 'var(--ink)', whiteSpace: 'nowrap' } }, s)])));
  detail.append(h('div', { class: 'grid2' }, tasks, el.pf = h('div', { class: 'panel' })));
  renderPreflight();
  detail.append(renderParams(m));
  detail.append(el.start = h('div', {}));
  renderStart();
  detail.append(el.run = h('div', {}));
  renderRun();
}
const el = {};

function renderPreflightOnly() {
  renderPreflight();
  if (!el.start.contains(document.activeElement)) renderStart();
  renderRun();
}

function renderPreflight() {
  const box = clear(el.pf);
  const pf = info.preflight;
  const bad = pf.filter(p => p.state === 'fail' || p.state === 'todo').length;
  box.append(h('header', {}, h('h3', {}, 'Preflight'), h('span', { class: `pill ${info.go ? 'ok' : 'bad'}` }, info.go ? 'GO' : `${bad} open`)));
  for (const p of pf) {
    const mark = { pass: '✓', warn: '!', fail: '✕', todo: '○' }[p.state];
    if (p.kind === 'manual') {
      const cb = h('input', { type: 'checkbox', checked: p.state === 'pass', disabled: !ctx.store.can('checklist_tick') });
      cb.onchange = async () => { await ctx.op('checklist_tick', { mission: selected, key: p.id, value: cb.checked }, { quiet: true }); refresh(); };
      box.append(h('label', { class: `pf ${p.state}`, style: { cursor: 'pointer' } }, cb, h('span', {}, p.label)));
    } else {
      box.append(h('div', { class: `pf ${p.state}` }, h('span', { class: 'mark' }, mark), h('span', {}, p.label), p.detail ? h('span', { class: 'det' }, p.detail) : null));
    }
  }
}

function renderParams(m) {
  const box = h('div', { class: 'panel' });
  const changed = Object.keys(values).length;
  box.append(h('header', {}, h('h3', {}, 'Parameters for this run'),
    h('span', { class: 'row' }, changed ? h('span', { class: 'muted' }, `${changed} changed from the file`) : null,
      h('button', { class: 'btn small ghost', disabled: !changed, onclick: () => { values = {}; render(); } }, 'Reset to file'))));
  if (!m.params.length) { box.append(h('div', { class: 'muted' }, 'This mission has no parameters.')); return box; }
  let group = null;
  for (const p of m.params) {
    if ((p.group || '') !== group) { group = p.group || ''; if (group) box.append(h('div', { class: 'pgroup' }, group)); }
    const cur = p.name in values ? values[p.name] : p.default;
    const set = v => {
      if (v === p.default || (typeof v === 'number' && typeof p.default === 'number' && Math.abs(v - p.default) < 1e-9)) delete values[p.name];
      else values[p.name] = v;
      row.classList.toggle('changed', p.name in values);
    };
    let input;
    if (p.type === 'bool') {
      input = h('select', {}, h('option', { value: 'true', selected: cur === true }, 'yes'), h('option', { value: 'false', selected: cur === false }, 'no'));
      input.onchange = () => set(input.value === 'true');
    } else if (p.type === 'choice') {
      input = h('select', {}, ...p.choices.map(c => h('option', { value: c, selected: c === cur }, c)));
      input.onchange = () => set(input.value);
    } else if (p.type === 'string') {
      input = h('input', { type: 'text', value: cur });
      input.onchange = () => set(input.value);
    } else {
      input = h('input', { type: 'number', value: cur, step: p.step || (p.type === 'integer' ? 1 : 'any'), min: p.lo, max: p.hi });
      input.onchange = () => {
        const v = p.type === 'integer' ? parseInt(input.value, 10) : parseFloat(input.value);
        const bad = !isNum(v) || (isNum(p.lo) && v < p.lo) || (isNum(p.hi) && v > p.hi);
        row.classList.toggle('bad', bad);
        if (!bad) set(v);
      };
    }
    const range = isNum(p.lo) || isNum(p.hi) ? `${p.lo ?? ''} … ${p.hi ?? ''}` : p.type === 'choice' ? '' : p.type;
    const row = h('div', { class: 'mparam' + (p.name in values ? ' changed' : '') },
      h('span', { class: 'n' }, p.name), input, h('span', { class: 'muted', style: { fontSize: '12px' } }, `${p.unit || ''} ${range}`.trim()),
      p.description ? h('div', { class: 'd' }, `${p.description} (file: ${p.default}${p.unit ? ' ' + p.unit : ''})`) : null);
    box.append(row);
  }
  return box;
}

function renderStart() {
  const box = clear(el.start);
  const m = info.mission;
  const s = ctx.store.state || {};
  const a = ctx.store.auth;
  const can = ctx.store.can('mission_start');
  const run = s.mission && ['RUNNING', 'WAITING_RUN_START', 'HOLDING'].includes(s.mission.state);
  const wait = h('input', { type: 'checkbox', checked: waitStart });
  wait.onchange = () => { waitStart = wait.checked; };
  const reason = h('input', { type: 'text', placeholder: 'why start without a GO (8+ characters)', value: forceReason, style: { width: '22em' } });
  reason.oninput = () => { forceReason = reason.value; };
  const needForce = !info.go;
  const why = !a.holder || !ctx.store.mine ? 'Take control to start a mission' : ctx.store.runLock ? 'RUN LOCK' : run ? 'A mission is active' : '';
  box.append(h('div', { class: 'startbar' },
    h('label', { class: 'check', title: 'The executive holds the run until the course server (RoboCommand) sends RunStart' }, wait, 'Wait for RunStart'),
    needForce && !a.competition_mode ? reason : null,
    needForce && a.competition_mode ? h('span', { style: { color: 'var(--port)' } }, 'Competition mode: the preflight must be GO.') : null,
    h('span', { class: 'grow' }),
    why ? h('span', { class: 'muted' }, why) : null,
    h('button', { class: 'btn go', disabled: !can || run || (needForce && (a.competition_mode || forceReason.trim().length < 8)), onclick: start },
      waitStart ? 'Arm (wait for RunStart)' : 'Start mission')));
}

async function start() {
  const m = info.mission;
  const ch = Object.keys(values);
  const body = h('div', {}, h('p', {}, `${m.title}`),
    ch.length ? h('p', {}, `Changed for this run: ${ch.map(k => `${k} = ${values[k]}`).join(', ')}`) : h('p', { class: 'muted' }, 'All parameters as in the file.'),
    !info.go ? h('p', { style: { color: 'var(--port)' } }, `Preflight is not GO. Reason given: "${forceReason.trim()}"`) : null,
    h('p', { class: 'muted' }, 'Safety pilot on the RC transmitter? The takeover switch and the e-stop are the way to stop the boat.'));
  if (!(await ctx.confirmDialog(waitStart ? 'Arm the mission?' : 'Start the mission?', body, waitStart ? 'Arm' : 'Start'))) return;
  const r = await ctx.op('mission_start', { mission: m.id, overrides: values, wait_for_run_start: waitStart, force_reason: info.go ? '' : forceReason });
  if (r.ok) { forceReason = ''; refresh(); }
}

function renderRun() {
  const box = clear(el.run);
  const s = ctx.store.state || {};
  const ms = s.mission, run = s.run;
  if (!ms && !run) return;
  const p = h('div', { class: 'panel' }, h('header', {}, h('h3', {}, 'Current run'), ms ? h('span', { class: 'pill info' }, ms.state) : null));
  if (run) p.append(h('dl', { class: 'kv' }, h('dt', {}, 'Run'), h('dd', {}, run.run_id), h('dt', {}, 'Started by'), h('dd', {}, run.who),
    h('dt', {}, 'Changed parameters'), h('dd', {}, Object.keys(run.overrides || {}).length ? Object.entries(run.overrides).map(([k, v]) => `${k}=${v}`).join(', ') : 'none'),
    run.forced ? h('dt', {}, 'Preflight overridden') : null, run.forced ? h('dd', { style: { color: 'var(--port)' } }, run.forced) : null,
    run.outcome ? h('dt', {}, 'Outcome') : null, run.outcome ? h('dd', {}, run.outcome) : null));
  if (ms && ms.tasks) p.append(h('div', { class: 'timeline', style: { marginTop: '8px' } }, ...ms.tasks.map(t => h('div', { class: `tseg ${t.state}` }, h('b', {}, t.id), h('span', {}, t.state.toLowerCase())))));
  if (ms && isNum(ms.elapsed_s)) p.append(h('div', { class: 'muted' }, `${fmtDur(ms.elapsed_s)} elapsed${ms.budget_s ? ' of ' + fmtDur(ms.budget_s) : ''}${ms.node ? ' · ' + ms.node : ''}`));
  if (ms && ['RUNNING', 'WAITING_RUN_START'].includes(ms.state)) {
    p.append(h('div', { class: 'row', style: { marginTop: '8px' } },
      h('button', { class: 'btn stop', disabled: !ctx.store.can('mission_abort'), onclick: async () => {
        if (await ctx.confirmDialog('Abort the mission?', 'The executive cancels the run and holds position.', 'Abort', true)) ctx.op('mission_abort');
      } }, 'Abort'),
      ms.state === 'WAITING_RUN_START' ? h('button', { class: 'btn', disabled: !ctx.store.can('mission_release'), onclick: async () => {
        if (await ctx.confirmDialog('Release without RoboCommand?', 'Bench or practice only.', 'Release')) ctx.op('mission_release');
      } }, 'Release (bench)') : null));
  }
  box.append(p);
}

function update(kind) {
  if (kind === 'missions') renderList();
  if (kind === 'state' && info && el.run) { renderRun(); }
}

export default { id: 'missions', title: 'Missions', short: 'Missions', mount, unmount, update };
