// Parameter controls, shared by the curated panels (camera, controller, ...) and the generic
// parameter table. A control shows the live value from the node; moving it sends one
// params_set after a short pause (sliders do not flood the boat), and the node's answer is
// shown: the node has the last word on every value (its descriptor, its callback).

import { h, isNum, fmt } from '../ui.js';

function stepDigits(step) {
  if (!isNum(step) || step >= 1) return 0;
  return Math.min(4, Math.max(0, -Math.floor(Math.log10(step) + 1e-9)));
}

// item: resolved panel item {label, unit, kind, param, row, lo, hi, step, choices, note, warn, enable, missing}
// ctx: {send(name, value, warn) -> Promise<bool>, can: bool, enabledBy(name) -> bool|null}
export function panelControl(item, ctx) {
  if (item.missing) {
    return h('div', { class: 'ctl missing' }, h('div', { class: 'name' }, item.label), h('div', { class: 'val faint' }, 'not on this node'),
      h('div', { class: 'note' }, (item.note ? item.note + ' ' : '') + `(looked for ${item.candidates.join(', ')})`));
  }
  const row = item.row;
  const ro = row.read_only;
  let kind = item.kind && item.kind !== 'auto' ? item.kind : row.type === 'bool' ? 'toggle' : (item.choices && item.choices.length) ? 'choice'
    : (row.type === 'integer' || row.type === 'double') && isNum(item.lo) && isNum(item.hi) ? 'slider' : 'number';
  const enabled = item.enable ? ctx.enabledBy(item.enable) : true;
  const cls = ['ctl', row.changed ? 'changed' : '', enabled === false ? 'disabled' : ''].join(' ');
  const digits = row.type === 'integer' ? 0 : stepDigits(item.step || 0.01);
  const show = v => row.type === 'bool' ? (v ? 'on' : 'off') : isNum(v) ? v.toFixed(digits) + (item.unit ? ' ' + item.unit : '') : String(v);
  const val = h('div', { class: 'val' }, show(row.value));
  const wrap = h('div', { class: cls, title: `${item.param}: ${row.description || ''}${ro ? ' (read-only)' : ''}` });
  const disabled = !ctx.can || ro;
  const send = async v => {
    wrap.classList.add('pending');
    const ok = await ctx.send(item.param, v, item.warn);
    wrap.classList.remove('pending');
    return ok;
  };
  if (kind === 'toggle') {
    const cb = h('input', { type: 'checkbox', disabled, checked: !!row.value });
    cb.addEventListener('change', async () => { if (!(await send(cb.checked))) cb.checked = !cb.checked; });
    wrap.append(h('label', { class: 'check name' }, cb, item.label), val);
  } else if (kind === 'choice') {
    const sel = h('select', { disabled }, ...(item.choices || []).map(c => h('option', { value: c, selected: c === row.value }, c)));
    sel.addEventListener('change', async () => { if (!(await send(sel.value))) sel.value = row.value; });
    wrap.append(h('div', { class: 'name' }, item.label), sel);
  } else if (kind === 'slider') {
    const rng = h('input', { type: 'range', min: item.lo, max: item.hi, step: item.step || (row.type === 'integer' ? 1 : 0.01), value: row.value, disabled });
    let t = null;
    rng.addEventListener('input', () => {
      const v = row.type === 'integer' ? Math.round(+rng.value) : +rng.value;
      val.textContent = show(v);
      clearTimeout(t);
      t = setTimeout(async () => { if (!(await send(v))) { rng.value = row.value; val.textContent = show(row.value); } }, 350);
    });
    wrap.append(h('div', { class: 'name' }, item.label), val, h('div', { class: 'wide' }, rng));
  } else {
    const inp = h('input', { type: row.type === 'string' ? 'text' : 'number', value: row.value, step: item.step || 'any', disabled, style: { width: '9em' } });
    inp.addEventListener('change', async () => {
      const v = row.type === 'integer' ? parseInt(inp.value, 10) : row.type === 'double' ? parseFloat(inp.value) : inp.value;
      if (!(await send(v))) inp.value = row.value;
    });
    wrap.append(h('div', { class: 'name' }, item.label), inp);
  }
  const notes = [];
  if (item.note) notes.push(item.note);
  if (row.init_only) notes.push('takes effect when the camera restarts');
  if (ro) notes.push('read-only: set in the config file, restart the node');
  if (notes.length) wrap.append(h('div', { class: 'note' }, notes.join(' · ')));
  return wrap;
}

// A value editor for the generic parameter table.
export function valueEditor(row, can, onSet) {
  const disabled = !can || row.read_only;
  if (row.type === 'bool') {
    const sel = h('select', { disabled }, h('option', { value: 'true', selected: row.value === true }, 'true'),
      h('option', { value: 'false', selected: row.value === false }, 'false'));
    sel.addEventListener('change', () => onSet(sel.value === 'true', () => { sel.value = String(row.value); }));
    return sel;
  }
  if (row.type === 'integer' || row.type === 'double') {
    const inp = h('input', { type: 'number', value: row.value, step: row.step || (row.type === 'integer' ? 1 : 'any'),
      min: isNum(row.lo) ? row.lo : null, max: isNum(row.hi) ? row.hi : null, disabled });
    inp.addEventListener('change', () => onSet(row.type === 'integer' ? parseInt(inp.value, 10) : parseFloat(inp.value), () => { inp.value = row.value; }));
    return inp;
  }
  if (row.type === 'string') {
    const inp = h('input', { type: 'text', value: row.value, disabled });
    inp.addEventListener('change', () => onSet(inp.value, () => { inp.value = row.value; }));
    return inp;
  }
  if (row.type.endsWith('_array')) {
    const inp = h('input', { type: 'text', value: (row.value || []).join(', '), disabled, title: 'comma-separated' });
    inp.addEventListener('change', () => onSet(inp.value, () => { inp.value = (row.value || []).join(', '); }));
    return inp;
  }
  return h('span', { class: 'faint' }, String(row.value));
}

export function rangeText(row) {
  if (isNum(row.lo) && isNum(row.hi)) return `${fmt(row.lo, row.type === 'integer' ? 0 : 3)} … ${fmt(row.hi, row.type === 'integer' ? 0 : 3)}`;
  return '';
}
