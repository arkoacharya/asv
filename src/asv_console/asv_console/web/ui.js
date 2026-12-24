// Small DOM and formatting helpers shared by every view. No framework: the console must load
// from the boat with no internet, on any browser, and stay readable in five years.

// Views build DOM with optional parts (`cond ? node : null`). The DOM's own append() would
// print "null" for those; skip empty parts everywhere instead of at every call site.
for (const name of ['append', 'prepend', 'replaceChildren']) {
  const orig = Element.prototype[name];
  Element.prototype[name] = function (...kids) { return orig.apply(this, kids.filter(k => k !== null && k !== undefined && k !== false)); };
}

// Panels that follow the boat re-render on state frames (5 Hz). A button replaced between the
// operator pressing and releasing it never receives the click, and a dropdown replaced while
// open closes. So a panel is not rebuilt while a pointer is held down inside it, or while one
// of its text fields or dropdowns has focus; it catches up on the next frame.
let pressed = null, pressedAt = 0;
document.addEventListener('pointerdown', e => { pressed = e.target; pressedAt = performance.now(); }, true);
const released = () => setTimeout(() => { pressed = null; }, 0);   // after the click has been dispatched
document.addEventListener('pointerup', released, true);
document.addEventListener('pointercancel', released, true);

export function held(el) {
  if (!el) return false;
  if (pressed && performance.now() - pressedAt < 5000 && el.contains(pressed)) return true;
  const a = document.activeElement;
  return !!(a && a !== document.body && el.contains(a) &&
    a.matches('select, textarea, input:not([type=checkbox]):not([type=radio]):not([type=button])'));
}

export function h(tag, attrs, ...kids) {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v === null || v === undefined || v === false) continue;
    if (k === 'class') el.className = v;
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
    else if (k.startsWith('on') && typeof v === 'function') el.addEventListener(k.slice(2), v);
    else if (k === 'html') el.innerHTML = v;
    else if (v === true) el.setAttribute(k, '');
    else el.setAttribute(k, v);
  }
  for (const kid of kids.flat(Infinity)) {
    if (kid === null || kid === undefined || kid === false) continue;
    el.append(kid instanceof Node ? kid : document.createTextNode(String(kid)));
  }
  return el;
}

export const $ = (sel, root = document) => root.querySelector(sel);
export const $$ = (sel, root = document) => [...root.querySelectorAll(sel)];

export const DASH = '—';

// position and heading sources (T-301)
export function sourceName(s) { return { vn200: 'VN-200', um982: 'UM982', sim: 'simulator' }[s] || s || 'none'; }
export const isNum = v => typeof v === 'number' && Number.isFinite(v);
export function fmt(v, digits = 1, unit = '') {
  return isNum(v) ? v.toFixed(digits) + unit : DASH;
}
export function fmtDur(s) {
  if (!isNum(s)) return DASH;
  s = Math.max(0, Math.round(s));
  const m = Math.floor(s / 60), r = s % 60;
  return m >= 60 ? `${Math.floor(m / 60)}:${String(m % 60).padStart(2, '0')}:${String(r).padStart(2, '0')}` : `${m}:${String(r).padStart(2, '0')}`;
}
export function fmtTime(t) {
  if (!isNum(t)) return DASH;
  const d = new Date(t * 1000);
  return d.toLocaleTimeString([], { hour12: false }) + '.' + String(d.getMilliseconds()).padStart(3, '0').slice(0, 1);
}
export function fmtLat(v, pos = 'N', neg = 'S') {
  if (!isNum(v)) return DASH;
  const a = Math.abs(v), d = Math.floor(a), m = (a - d) * 60;
  return `${d}°${m.toFixed(4).padStart(7, '0')}′${v >= 0 ? pos : neg}`;
}
export const fmtLon = v => fmtLat(v, 'E', 'W');
export function deg3(v) { return isNum(v) ? String(Math.round(((v % 360) + 360) % 360)).padStart(3, '0') + '°' : DASH; }

export function cssVar(name, el = document.documentElement) {
  return getComputedStyle(el).getPropertyValue(name).trim();
}

export function clear(el) { while (el.firstChild) el.removeChild(el.firstChild); return el; }

// Canvas sized for the device pixel ratio; returns the 2D context in CSS pixels.
export function fitCanvas(cv) {
  const r = cv.getBoundingClientRect();
  const dpr = Math.min(2, window.devicePixelRatio || 1);
  const w = Math.max(1, Math.round(r.width * dpr)), hgt = Math.max(1, Math.round(r.height * dpr));
  if (cv.width !== w || cv.height !== hgt) { cv.width = w; cv.height = hgt; }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, w: r.width, h: r.height };
}

export const LEVEL_TEXT = { ok: 'OK', info: '', warn: 'Caution', bad: 'Fault', stale: 'Silent', off: 'Not running' };

// Colour of a detection or track class, as the boat's renderer picks it (render.py).
export function classColour(name) {
  const n = String(name || '').toLowerCase();
  if (n.includes('+green') || n.endsWith('green')) return cssVar('--stbd');
  if (n.includes('+red')) return cssVar('--port');
  if (n.includes('red')) return cssVar('--port');
  if (n.includes('green')) return cssVar('--stbd');
  if (n.includes('black')) return '#222';
  if (n.includes('yellow') || n.includes('mark')) return '#e2b100';
  if (n.includes('dock')) return '#c8b48a';
  if (n.includes('white') || n.includes('indicator')) return '#f2f2f2';
  return cssVar('--accent');
}

export function debounce(fn, ms) {
  let t = null;
  return (...a) => { clearTimeout(t); t = setTimeout(() => fn(...a), ms); };
}
