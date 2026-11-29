// Time-series plot on canvas: several lines over a time window, autoscaled or fixed, with
// circular handling for angles (no line drawn across the 359 -> 0 wrap).

import { fitCanvas, cssVar, isNum, h } from '../ui.js';

export class Plot {
  constructor(parent, opts) {
    this.o = Object.assign({ window: 120, height: 150, unit: '', circular: false, min: null, max: null, digits: 1 }, opts);
    this.el = h('div', { class: 'plot' });
    this.legend = h('div', { class: 'legend' });
    this.cv = h('canvas', { style: { height: this.o.height + 'px' } });
    this.el.append(this.legend, this.cv);
    parent.append(this.el);
    this.lines = this.o.lines;   // [{key, label, colour}]
    this.legend.replaceChildren(...this.lines.map(l => h('span', {}, h('i', { style: { background: cssVar(l.colour) || l.colour } }), l.label,
      h('b', { 'data-k': l.key, style: { marginLeft: '5px', color: 'var(--ink)' } }, ''))));
  }

  setWindow(s) { this.o.window = s; }

  draw(pts) {
    const { ctx, w, h: H } = fitCanvas(this.cv);
    ctx.clearRect(0, 0, w, H);
    const pad = { l: 40, r: 8, t: 6, b: 16 };
    if (!pts || !pts.length) {
      ctx.fillStyle = cssVar('--ink-3'); ctx.font = '12px ' + cssVar('--font');
      ctx.fillText('no data yet', pad.l + 6, H / 2); return;
    }
    const t1 = pts[pts.length - 1][0], t0 = t1 - this.o.window;
    let vis = pts.filter(p => p[0] >= t0);
    if (this.o.circular) {
      // angles: put every value within 180 deg of the newest value of the first line, so a
      // heading near north does not draw as 0 and 360 at the two ends of the axis
      const k0 = this.lines[0].key;
      const last = [...vis].reverse().find(p => isNum(p[1][k0]));
      const ref = last ? last[1][k0] : 0;
      vis = vis.map(p => [p[0], Object.fromEntries(Object.entries(p[1]).map(([k, v]) => [k, isNum(v) ? ref + ((((v - ref) % 360) + 540) % 360) - 180 : v]))]);
    }
    let lo = this.o.min, hi = this.o.max;
    if (lo === null || hi === null) {
      const vals = [];
      for (const p of vis) for (const l of this.lines) if (isNum(p[1][l.key])) vals.push(p[1][l.key]);
      if (!vals.length) return;
      const vlo = Math.min(...vals), vhi = Math.max(...vals);
      const span = Math.max(vhi - vlo, this.o.minSpan || 1e-3);
      if (lo === null) lo = vlo - 0.08 * span;
      if (hi === null) hi = vhi + 0.08 * span;
      if (hi - lo < (this.o.minSpan || 0)) { const c = (hi + lo) / 2; lo = c - this.o.minSpan / 2; hi = c + this.o.minSpan / 2; }
    }
    const X = t => pad.l + (t - t0) / (t1 - t0 || 1) * (w - pad.l - pad.r);
    const Y = v => pad.t + (1 - (v - lo) / (hi - lo || 1)) * (H - pad.t - pad.b);
    ctx.font = '10.5px ' + cssVar('--font');
    ctx.strokeStyle = cssVar('--rule-2'); ctx.fillStyle = cssVar('--ink-3'); ctx.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const v = lo + (hi - lo) * i / 4, y = Y(v);
      ctx.beginPath(); ctx.moveTo(pad.l, y); ctx.lineTo(w - pad.r, y); ctx.stroke();
      const lab = this.o.circular ? ((v % 360) + 360) % 360 : v;
      ctx.textAlign = 'right'; ctx.fillText(lab.toFixed(Math.abs(hi - lo) < 5 ? this.o.digits : 0), pad.l - 4, y + 3);
    }
    ctx.textAlign = 'left';
    ctx.fillText(`-${this.o.window}s`, pad.l + 2, H - 3);
    ctx.textAlign = 'right'; ctx.fillText('now', w - pad.r, H - 3); ctx.textAlign = 'left';
    for (const l of this.lines) {
      ctx.strokeStyle = cssVar(l.colour) || l.colour; ctx.lineWidth = 1.6;
      ctx.beginPath();
      let prev = null, prevT = -1e9;
      for (const p of vis) {
        const v = p[1][l.key];
        if (!isNum(v)) { prev = null; continue; }
        const x = X(p[0]), y = Y(v);
        if (prev === null || (this.o.circular && Math.abs(v - prev) > 180) || p[0] - prevT > 5) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
        prev = v; prevT = p[0];
      }
      ctx.stroke();
      const last = [...vis].reverse().find(p => isNum(p[1][l.key]));
      const b = this.legend.querySelector(`b[data-k="${l.key}"]`);
      const lv = last ? (this.o.circular ? ((last[1][l.key] % 360) + 360) % 360 : last[1][l.key]) : null;
      if (b) b.textContent = lv !== null ? lv.toFixed(this.o.digits) + (this.o.unit || '') : '—';
    }
  }
}
