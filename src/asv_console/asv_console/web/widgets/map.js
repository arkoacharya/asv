// The chart: a local plan in metres east/north of the console's datum (the first good fix, or
// the course file's datum). Draws the geofence, task hints, the planned path, tracked objects,
// the trail, the boat with its GNSS sigma, and the current detections as bearing rays.
//
// Mouse: wheel zooms about the cursor, drag pans (and stops following the boat), double-click
// follows the boat again, shift-drag measures distance and bearing.

import { fitCanvas, cssVar, isNum, classColour } from '../ui.js';

const NICE = [0.5, 1, 2, 5, 10, 20, 50, 100, 200, 500];

export class ChartCanvas {
  constructor(canvas, opts = {}) {
    this.cv = canvas;
    this.scale = opts.scale || 6;            // px per metre
    this.ce = 0; this.cn = 0;                // centre in metres
    this.follow = true;
    this.headUp = !!opts.headUp;
    this.data = { map: null, course: null, dets: [] };
    this.measure = null;
    this.cursor = null;
    this.onCursor = opts.onCursor || null;
    this.compact = !!opts.compact;
    this._bind();
  }

  _bind() {
    const cv = this.cv;
    let drag = null;
    cv.addEventListener('wheel', e => {
      e.preventDefault();
      const [e0, n0] = this.toWorld(e.offsetX, e.offsetY);
      this.scale = Math.max(0.3, Math.min(120, this.scale * (e.deltaY < 0 ? 1.2 : 1 / 1.2)));
      const [e1, n1] = this.toWorld(e.offsetX, e.offsetY);
      this.ce += e0 - e1; this.cn += n0 - n1;
      if (!this.follow) this.draw(); else this.draw();
    }, { passive: false });
    cv.addEventListener('pointerdown', e => {
      cv.setPointerCapture(e.pointerId);
      const [we, wn] = this.toWorld(e.offsetX, e.offsetY);
      drag = { x: e.offsetX, y: e.offsetY, ce: this.ce, cn: this.cn, measure: e.shiftKey };
      if (e.shiftKey) this.measure = { a: [we, wn], b: [we, wn] };
    });
    cv.addEventListener('pointermove', e => {
      const w = this.toWorld(e.offsetX, e.offsetY);
      this.cursor = w;
      if (this.onCursor) this.onCursor(w, this.measure);
      if (!drag) return;
      if (drag.measure) { this.measure.b = w; this.draw(); return; }
      const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) this.follow = false;
      this.ce = drag.ce - dx / this.scale; this.cn = drag.cn + dy / this.scale;
      this.draw();
    });
    cv.addEventListener('pointerup', () => { drag = null; });
    cv.addEventListener('dblclick', () => { this.follow = true; this.measure = null; this.draw(); });
    this._ro = new ResizeObserver(() => this.draw());
    this._ro.observe(cv);
  }

  destroy() { this._ro && this._ro.disconnect(); }

  toScreen(e, n) {
    const r = this.cv.getBoundingClientRect();
    return [r.width / 2 + (e - this.ce) * this.scale, r.height / 2 - (n - this.cn) * this.scale];
  }
  toWorld(x, y) {
    const r = this.cv.getBoundingClientRect();
    return [this.ce + (x - r.width / 2) / this.scale, this.cn - (y - r.height / 2) / this.scale];
  }

  set(map, course, dets) {
    if (map !== undefined) this.data.map = map;
    if (course !== undefined) this.data.course = course;
    if (dets !== undefined) this.data.dets = dets || [];
    const b = this.data.map && this.data.map.boat;
    if (this.follow && b && isNum(b.e)) { this.ce = b.e; this.cn = b.n; }
    this.draw();
  }

  fit() {
    const c = this.data.course && this.data.course.course;
    const pts = (c && c.geofence_enu) || [];
    if (!pts.length) return;
    const es = pts.map(p => p[0]), ns = pts.map(p => p[1]);
    const r = this.cv.getBoundingClientRect();
    this.ce = (Math.min(...es) + Math.max(...es)) / 2; this.cn = (Math.min(...ns) + Math.max(...ns)) / 2;
    this.scale = 0.9 * Math.min(r.width / (Math.max(...es) - Math.min(...es) + 1), r.height / (Math.max(...ns) - Math.min(...ns) + 1));
    this.follow = false;
    this.draw();
  }

  draw() {
    const { ctx, w, h } = fitCanvas(this.cv);
    const S = (e, n) => this.toScreen(e, n);
    ctx.fillStyle = cssVar('--sea');
    ctx.fillRect(0, 0, w, h);
    // grid
    const step = NICE.find(s => s * this.scale >= (this.compact ? 45 : 60)) || 500;
    const [e0, n1] = this.toWorld(0, 0), [e1, n0] = this.toWorld(w, h);
    ctx.lineWidth = 1;
    ctx.font = '11px ' + cssVar('--font');
    ctx.fillStyle = cssVar('--ink-3');
    for (let e = Math.ceil(e0 / step) * step; e <= e1; e += step) {
      const [x] = S(e, 0);
      ctx.strokeStyle = e === 0 ? cssVar('--grid-2') : cssVar('--grid');
      ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
      if (!this.compact) ctx.fillText(`${e} m`, x + 3, h - 4);
    }
    for (let n = Math.ceil(n0 / step) * step; n <= n1; n += step) {
      const [, y] = S(0, n);
      ctx.strokeStyle = n === 0 ? cssVar('--grid-2') : cssVar('--grid');
      ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
      if (!this.compact) ctx.fillText(`${n} m`, 3, y - 3);
    }
    const course = this.data.course && this.data.course.course;
    if (course) {
      const g = course.geofence_enu || [];
      if (g.length > 2) {
        ctx.strokeStyle = cssVar('--port'); ctx.lineWidth = 2; ctx.setLineDash([8, 5]);
        ctx.beginPath(); g.forEach((p, i) => { const [x, y] = S(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
        ctx.closePath(); ctx.stroke(); ctx.setLineDash([]);
      }
      ctx.font = '600 11.5px ' + cssVar('--font');
      for (const [name, hint] of Object.entries(course.hints || {})) {
        if (!isNum(hint.e)) continue;
        const [x, y] = S(hint.e, hint.n);
        ctx.strokeStyle = cssVar('--accent'); ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.moveTo(x, y - 7); ctx.lineTo(x + 7, y); ctx.lineTo(x, y + 7); ctx.lineTo(x - 7, y); ctx.closePath(); ctx.stroke();
        if (isNum(hint.heading_deg)) {
          const t = (hint.heading_deg - 90) * Math.PI / 180;
          ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + Math.cos(t) * 22, y + Math.sin(t) * 22); ctx.stroke();
        }
        ctx.fillStyle = cssVar('--accent');
        if (!this.compact || this.scale > 4) ctx.fillText(name, x + 10, y - 8);
      }
    }
    const map = this.data.map;
    if (!map) { this._label(ctx, w, h, 'No map yet: waiting for a GNSS fix'); return; }
    // planned path
    const path = map.path || [];
    if (path.length > 1) {
      ctx.strokeStyle = cssVar('--path'); ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
      ctx.beginPath(); path.forEach((p, i) => { const [x, y] = S(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke(); ctx.setLineDash([]);
    }
    // trail
    const tr = map.trail || [];
    if (tr.length > 1) {
      ctx.strokeStyle = cssVar('--track'); ctx.globalAlpha = 0.55; ctx.lineWidth = 2;
      ctx.beginPath(); tr.forEach((p, i) => { const [x, y] = S(p[0], p[1]); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
      ctx.stroke(); ctx.globalAlpha = 1;
    }
    // tracks
    ctx.font = '11px ' + cssVar('--font');
    for (const t of map.tracks || []) {
      if (!isNum(t.e)) continue;
      const [x, y] = S(t.e, t.n);
      const col = classColour(t.colour || t.cls);
      const rad = Math.max(3.5, Math.min(9, 0.25 * this.scale));
      if (isNum(t.sd) && t.sd * this.scale > rad + 2) {
        ctx.strokeStyle = col; ctx.globalAlpha = 0.35; ctx.lineWidth = 1;
        ctx.beginPath(); ctx.arc(x, y, t.sd * this.scale, 0, 2 * Math.PI); ctx.stroke(); ctx.globalAlpha = 1;
      }
      ctx.beginPath(); ctx.arc(x, y, rad, 0, 2 * Math.PI);
      ctx.fillStyle = col; ctx.strokeStyle = cssVar('--ink'); ctx.lineWidth = 1;
      if (t.confirmed === false) { ctx.globalAlpha = 0.45; }
      ctx.fill(); ctx.stroke(); ctx.globalAlpha = 1;
      if (!this.compact && this.scale > 5) { ctx.fillStyle = cssVar('--ink-2'); ctx.fillText(`#${t.id}`, x + rad + 2, y + 3); }
    }
    // boat
    const b = map.boat;
    if (b && isNum(b.e)) {
      const [x, y] = S(b.e, b.n);
      // detections as bearing rays from the boat
      if (isNum(b.hdg)) {
        for (const d of this.data.dets || []) {
          if (!isNum(d.bearing_deg) || !isNum(d.range_m)) continue;
          const t = (b.hdg + d.bearing_deg - 90) * Math.PI / 180;
          ctx.strokeStyle = classColour(d.colour || d.cls); ctx.globalAlpha = 0.5; ctx.lineWidth = 1;
          ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + Math.cos(t) * d.range_m * this.scale, y + Math.sin(t) * d.range_m * this.scale); ctx.stroke();
          ctx.globalAlpha = 1;
        }
      }
      if (isNum(b.sig) && b.sig * this.scale > 4) {
        ctx.fillStyle = cssVar('--accent'); ctx.globalAlpha = 0.12;
        ctx.beginPath(); ctx.arc(x, y, b.sig * this.scale, 0, 2 * Math.PI); ctx.fill(); ctx.globalAlpha = 1;
      }
      if (isNum(b.cog) && b.sog > 0.3) {
        const t = (b.cog - 90) * Math.PI / 180, L = b.sog * 10 * this.scale;   // 10 s ahead
        ctx.strokeStyle = cssVar('--track'); ctx.lineWidth = 1.5; ctx.setLineDash([3, 3]);
        ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + Math.cos(t) * L, y + Math.sin(t) * L); ctx.stroke(); ctx.setLineDash([]);
      }
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(((b.hdg || 0)) * Math.PI / 180);
      const L = Math.max(14, 1.4 * this.scale), W = Math.max(8, 0.8 * this.scale);
      ctx.fillStyle = b.hdg_src === 'gnss' ? cssVar('--ink') : cssVar('--amber');
      ctx.strokeStyle = cssVar('--panel'); ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(0, -L / 2 - 4); ctx.lineTo(W / 2, -L / 6); ctx.lineTo(W / 2, L / 2); ctx.lineTo(-W / 2, L / 2); ctx.lineTo(-W / 2, -L / 6); ctx.closePath();
      ctx.fill(); ctx.stroke();
      ctx.restore();
    }
    // measure
    if (this.measure) {
      const [ax, ay] = S(...this.measure.a), [bx, by] = S(...this.measure.b);
      ctx.strokeStyle = cssVar('--ink'); ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
      const de = this.measure.b[0] - this.measure.a[0], dn = this.measure.b[1] - this.measure.a[1];
      const dist = Math.hypot(de, dn), brg = (Math.atan2(de, dn) * 180 / Math.PI + 360) % 360;
      ctx.fillStyle = cssVar('--ink'); ctx.font = '600 12px ' + cssVar('--font');
      ctx.fillText(`${dist.toFixed(2)} m  ${brg.toFixed(0).padStart(3, '0')}°`, bx + 8, by - 6);
    }
    // scale bar and north
    const sb = NICE.find(s => s * this.scale >= 60) || 500;
    ctx.fillStyle = cssVar('--ink'); ctx.strokeStyle = cssVar('--ink'); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(w - 14 - sb * this.scale, h - 14); ctx.lineTo(w - 14, h - 14); ctx.stroke();
    ctx.font = '600 11.5px ' + cssVar('--font'); ctx.textAlign = 'right';
    ctx.fillText(`${sb} m`, w - 14, h - 20);
    ctx.textAlign = 'center';
    ctx.fillText('N', w - 22, 18);
    ctx.beginPath(); ctx.moveTo(w - 22, 24); ctx.lineTo(w - 27, 36); ctx.lineTo(w - 17, 36); ctx.closePath(); ctx.fill();
    ctx.textAlign = 'left';
    if (!this.follow && !this.compact) { ctx.fillStyle = cssVar('--ink-2'); ctx.fillText('double-click to follow the boat', 10, 18); }
  }

  _label(ctx, w, h, text) {
    ctx.fillStyle = cssVar('--ink-2'); ctx.font = '14px ' + cssVar('--font'); ctx.textAlign = 'center';
    ctx.fillText(text, w / 2, h / 2); ctx.textAlign = 'left';
  }
}

// ENU metres -> lat/lon with the datum (same flat-earth local plane as the console's Datum).
export function enuToGeo(datum, e, n) {
  if (!datum) return null;
  const a = 6378137.0, f = 1 / 298.257223563, e2 = f * (2 - f);
  const s = Math.sin(datum.lat * Math.PI / 180);
  const N = a / Math.sqrt(1 - e2 * s * s);
  const mLat = Math.PI / 180 * a * (1 - e2) / Math.pow(1 - e2 * s * s, 1.5);
  const mLon = Math.PI / 180 * N * Math.cos(datum.lat * Math.PI / 180);
  return [datum.lat + n / mLat, datum.lon + e / mLon];
}
