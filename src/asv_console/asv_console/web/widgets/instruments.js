// Bridge instruments drawn on canvas: the heading tape over the camera, the attitude
// indicator, the compass, and a sparkline. Pure drawing: callers pass numbers.

import { fitCanvas, cssVar, isNum, classColour } from '../ui.js';

const RAD = Math.PI / 180;

// Heading tape across the top of the camera image. It spans exactly the camera's horizontal
// field of view and uses the pinhole mapping x = cx + f tan(bearing), so a detection's tick
// sits above the buoy in the picture: one glance ties the camera to the chart.
export function drawHeadingTape(cv, o) {
  const { ctx, w } = fitCanvas(cv);
  ctx.clearRect(0, 0, cv.width, cv.height);
  const hfov = (o.hfov || 80) * RAD;
  const f = (w / 2) / Math.tan(hfov / 2);
  const x = b => w / 2 + f * Math.tan(b * RAD);
  const H = 30;
  ctx.fillStyle = 'rgba(6, 14, 20, 0.62)';
  ctx.fillRect(0, 0, w, H);
  ctx.font = '600 12px ' + cssVar('--font');
  ctx.textAlign = 'center';
  ctx.textBaseline = 'alphabetic';
  if (isNum(o.heading)) {
    const half = (o.hfov || 80) / 2;
    const start = Math.ceil((o.heading - half) / 5) * 5;
    for (let a = start; a <= o.heading + half; a += 5) {
      const rel = a - o.heading;
      const px = x(rel);
      const major = a % 10 === 0;
      ctx.strokeStyle = 'rgba(235, 242, 247, 0.85)';
      ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(px, H); ctx.lineTo(px, H - (major ? 9 : 5)); ctx.stroke();
      if (major) {
        const v = ((a % 360) + 360) % 360;
        const lab = { 0: 'N', 90: 'E', 180: 'S', 270: 'W' }[v] || String(v).padStart(3, '0');
        ctx.fillStyle = lab.length === 1 ? '#ffd27a' : '#e8f0f5';
        ctx.fillText(lab, px, 13);
      }
    }
    // boresight and heading box
    ctx.fillStyle = o.valid ? '#ffffff' : '#ffb347';
    ctx.beginPath(); ctx.moveTo(w / 2 - 6, H); ctx.lineTo(w / 2 + 6, H); ctx.lineTo(w / 2, H + 7); ctx.fill();
    const label = String(Math.round(((o.heading % 360) + 360) % 360)).padStart(3, '0') + '°' + (o.valid ? '' : ' (IMU)');
    ctx.font = '700 13px ' + cssVar('--font');
    const tw = ctx.measureText(label).width + 12;
    ctx.fillStyle = o.valid ? 'rgba(14, 90, 138, 0.95)' : 'rgba(168, 100, 0, 0.95)';
    ctx.fillRect(w / 2 - tw / 2, H + 7, tw, 18);
    ctx.fillStyle = '#fff';
    ctx.fillText(label, w / 2, H + 21);
    // course over ground
    if (isNum(o.cog) && isNum(o.sog) && o.sog > 0.3) {
      const rel = ((o.cog - o.heading + 540) % 360) - 180;
      if (Math.abs(rel) < (o.hfov || 80) / 2) {
        const px = x(rel);
        ctx.strokeStyle = '#7fe3ff'; ctx.lineWidth = 2;
        ctx.beginPath(); ctx.moveTo(px - 5, H - 1); ctx.lineTo(px, H - 7); ctx.lineTo(px + 5, H - 1); ctx.stroke();
      }
    }
  }
  // detections: a tick per detection at its bearing, in its colour
  for (const d of o.detections || []) {
    if (!isNum(d.bearing_deg)) continue;
    if (Math.abs(d.bearing_deg) > (o.hfov || 80) / 2) continue;
    const px = x(d.bearing_deg);
    ctx.fillStyle = classColour(d.colour || d.cls);
    ctx.strokeStyle = '#000';
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.rect(px - 3, H - 15, 6, 6); ctx.fill(); ctx.stroke();
  }
}

// Attitude indicator: the horizon bar banks with roll and moves with pitch (2 px per degree
// at the default size); numbers below.
export function drawAttitude(cv, roll, pitch) {
  const { ctx, w, h } = fitCanvas(cv);
  ctx.clearRect(0, 0, w, h);
  const r = Math.min(w, h) / 2 - 4, cx = w / 2, cy = h / 2;
  ctx.save();
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, 2 * Math.PI); ctx.clip();
  const ok = isNum(roll) && isNum(pitch);
  ctx.translate(cx, cy);
  if (ok) ctx.rotate(-roll * RAD);
  const dy = ok ? -pitch * (r / 20) : 0;   // FLU: positive pitch is nose down -> horizon moves up
  ctx.fillStyle = cssVar('--sea') || '#cfe3ee';
  ctx.fillRect(-2 * r, -2 * r, 4 * r, 2 * r + dy);
  ctx.fillStyle = cssVar('--ink-3');
  ctx.globalAlpha = 0.35;
  ctx.fillRect(-2 * r, dy, 4 * r, 2 * r);
  ctx.globalAlpha = 1;
  ctx.strokeStyle = cssVar('--ink');
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(-2 * r, dy); ctx.lineTo(2 * r, dy); ctx.stroke();
  for (const p of [-10, -5, 5, 10]) {
    const y = dy - p * (r / 20);
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(-r * (p % 10 ? 0.15 : 0.3), y); ctx.lineTo(r * (p % 10 ? 0.15 : 0.3), y); ctx.stroke();
  }
  ctx.restore();
  ctx.strokeStyle = cssVar('--rule');
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, 2 * Math.PI); ctx.stroke();
  // boat symbol (fixed)
  ctx.strokeStyle = cssVar('--amber');
  ctx.lineWidth = 3;
  ctx.beginPath(); ctx.moveTo(cx - r * 0.55, cy); ctx.lineTo(cx - r * 0.15, cy); ctx.lineTo(cx, cy + 6); ctx.lineTo(cx + r * 0.15, cy); ctx.lineTo(cx + r * 0.55, cy); ctx.stroke();
  // roll scale marks at 10, 20, 30 deg
  ctx.strokeStyle = cssVar('--ink-2'); ctx.lineWidth = 1;
  for (const a of [-30, -20, -10, 0, 10, 20, 30]) {
    const t = (a - 90) * RAD;
    ctx.beginPath(); ctx.moveTo(cx + Math.cos(t) * r, cy + Math.sin(t) * r); ctx.lineTo(cx + Math.cos(t) * (r - (a ? 5 : 9)), cy + Math.sin(t) * (r - (a ? 5 : 9))); ctx.stroke();
  }
  if (ok) {
    const t = (-roll - 90) * RAD;
    ctx.fillStyle = cssVar('--amber');
    ctx.beginPath(); ctx.arc(cx + Math.cos(t) * (r - 9), cy + Math.sin(t) * (r - 9), 3.5, 0, 2 * Math.PI); ctx.fill();
  }
}

// Compass: true heading (UM982) as the lubber line, VN-200 yaw and magnetic heading as ghosts,
// course over ground as an arrow.
export function drawCompass(cv, o) {
  const { ctx, w, h } = fitCanvas(cv);
  ctx.clearRect(0, 0, w, h);
  const r = Math.min(w, h) / 2 - 4, cx = w / 2, cy = h / 2;
  const hdg = isNum(o.heading) ? o.heading : 0;
  ctx.strokeStyle = cssVar('--rule'); ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.arc(cx, cy, r, 0, 2 * Math.PI); ctx.stroke();
  ctx.font = '600 10.5px ' + cssVar('--font');
  ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
  for (let a = 0; a < 360; a += 10) {
    const t = (a - hdg - 90) * RAD;
    const major = a % 30 === 0;
    ctx.strokeStyle = cssVar('--ink-2'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(cx + Math.cos(t) * r, cy + Math.sin(t) * r);
    ctx.lineTo(cx + Math.cos(t) * (r - (major ? 7 : 4)), cy + Math.sin(t) * (r - (major ? 7 : 4))); ctx.stroke();
    if (a % 90 === 0) {
      ctx.fillStyle = a === 0 ? cssVar('--port') : cssVar('--ink');
      ctx.fillText('NESW'[a / 90], cx + Math.cos(t) * (r - 16), cy + Math.sin(t) * (r - 16));
    }
  }
  const ghost = (v, col) => {
    if (!isNum(v)) return;
    const t = (v - hdg - 90) * RAD;
    ctx.strokeStyle = col; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(cx + Math.cos(t) * (r - 2), cy + Math.sin(t) * (r - 2)); ctx.lineTo(cx + Math.cos(t) * (r - 12), cy + Math.sin(t) * (r - 12)); ctx.stroke();
  };
  ghost(o.mag, cssVar('--amber'));
  ghost(o.vn, cssVar('--path'));
  if (isNum(o.cog) && o.sog > 0.3) {
    const t = (o.cog - hdg - 90) * RAD;
    ctx.strokeStyle = cssVar('--track'); ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(cx + Math.cos(t) * r * 0.62, cy + Math.sin(t) * r * 0.62); ctx.stroke();
  }
  ctx.fillStyle = o.valid ? cssVar('--ink') : cssVar('--amber');
  ctx.beginPath(); ctx.moveTo(cx, cy - r + 1); ctx.lineTo(cx - 5, cy - r + 11); ctx.lineTo(cx + 5, cy - r + 11); ctx.fill();
  ctx.font = '700 15px ' + cssVar('--font');
  ctx.fillText(isNum(o.heading) ? String(Math.round(((hdg % 360) + 360) % 360)).padStart(3, '0') + '°' : '—', cx, cy);
}

export function drawSpark(cv, pts, o = {}) {
  const { ctx, w, h } = fitCanvas(cv);
  ctx.clearRect(0, 0, w, h);
  if (!pts || pts.length < 2) return;
  const t1 = pts[pts.length - 1][0], t0 = t1 - (o.window || 60);
  const vals = pts.filter(p => p[0] >= t0 && isNum(p[1]));
  if (vals.length < 2) return;
  let lo = o.min ?? Math.min(...vals.map(p => p[1])), hi = o.max ?? Math.max(...vals.map(p => p[1]));
  if (hi - lo < 1e-6) { hi += 0.5; lo -= 0.5; }
  ctx.strokeStyle = o.colour || cssVar('--accent'); ctx.lineWidth = 1.6;
  ctx.beginPath();
  vals.forEach((p, i) => {
    const x = (p[0] - t0) / (t1 - t0) * w, y = h - 2 - (p[1] - lo) / (hi - lo) * (h - 4);
    i ? ctx.lineTo(x, y) : ctx.moveTo(x, y);
  });
  ctx.stroke();
}
