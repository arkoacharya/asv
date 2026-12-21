// A live camera feed: MJPEG from the boat (annotated / colour / blend / depth), the heading
// tape drawn over it, and the depth under the cursor (click pins a point and keeps reading it).
//
// The stream is opened only while the feed is on screen and closed on unmount: browsers allow
// ~6 connections per host, and the boat renders and sends nothing nobody is looking at.

import { h, isNum, fmt } from '../ui.js';
import { drawHeadingTape } from './instruments.js';

export class CamFeed {
  constructor(parent, opts = {}) {
    this.view = opts.view || 'annotated';
    this.width = opts.width || 960;
    this.fps = opts.fps || 10;
    this.hfov = opts.hfov || 80.1;
    this.tape = opts.tape !== false;
    this.filter = { b: 100, c: 100 };
    this.wrap = h('div', { class: 'camwrap' });
    this.img = h('img', { class: 'feed', alt: 'camera' });
    this.hud = h('canvas', { class: 'hud' });
    this.note = h('div', { class: 'camnote' });
    this.readout = h('div', { class: 'readout hide' });
    this.wrap.append(this.img, this.hud, this.note, this.readout);
    parent.append(this.wrap);
    this.pin = null;
    this._depthBusy = false;
    if (opts.depth !== false) this._bindDepth();
    this.open();
    this._pinTimer = setInterval(() => { if (this.pin) this._readDepth(this.pin.u, this.pin.v, true); }, 1000);
  }

  url() { return `api/stream.mjpg?view=${this.view}&w=${this.width}&fps=${this.fps}&t=${Date.now()}`; }

  open() { this.img.src = this.url(); }

  set(view, width, fps) {
    if (view) this.view = view;
    if (width) this.width = width;
    if (fps) this.fps = fps;
    this.open();
  }

  setFilter(b, c) {
    this.filter = { b, c };
    this.img.style.filter = `brightness(${b}%) contrast(${c}%)`;
  }

  /** Recording sign on the picture: a red frame and a badge, or nothing for ''. */
  setRec(text) {
    if (!this.rec) {
      this.recText = h('span', {});
      this.rec = h('div', { class: 'recbadge', hidden: true, style: { top: this.tape ? '40px' : '10px' } }, h('i', { class: 'recdot' }), this.recText);
      this.wrap.append(this.rec);
    }
    this.rec.hidden = !text;
    this.wrap.classList.toggle('recording', !!text);
    if (text && this.recText.textContent !== text) this.recText.textContent = text;
  }

  close() {
    this.img.src = '';
    this.img.removeAttribute('src');
    clearInterval(this._pinTimer);
  }

  drawHud(state) {
    if (!this.tape || !state) return;
    const nav = state.nav || {};
    const valid = !!nav.hdg_valid;
    drawHeadingTape(this.hud, { heading: valid ? nav.hdg : nav.yaw_vn, valid, hfov: this.hfov, cog: nav.cog, sog: nav.sog,
      detections: this.view === 'annotated' ? (state.detections || []) : [] });
  }

  _bindDepth() {
    const uv = e => {
      // the image is letterboxed inside the box (object-fit: contain)
      const r = this.img.getBoundingClientRect();
      const iw = this.img.naturalWidth || 16, ih = this.img.naturalHeight || 10;
      const s = Math.min(r.width / iw, r.height / ih);
      const ox = (r.width - iw * s) / 2, oy = (r.height - ih * s) / 2;
      const u = (e.clientX - r.left - ox) / (iw * s), v = (e.clientY - r.top - oy) / (ih * s);
      return (u >= 0 && u <= 1 && v >= 0 && v <= 1) ? [u, v] : null;
    };
    let last = 0;
    this.wrap.addEventListener('mousemove', e => {
      if (this.pin) return;
      const p = uv(e);
      if (!p) { this.readout.classList.add('hide'); return; }
      const now = performance.now();
      if (now - last < 150) return;
      last = now;
      this._readDepth(p[0], p[1], false);
    });
    this.wrap.addEventListener('mouseleave', () => { if (!this.pin) this.readout.classList.add('hide'); });
    this.wrap.addEventListener('click', e => {
      const p = uv(e);
      this.pin = this.pin || !p ? null : { u: p[0], v: p[1] };
      if (this.pin) this._readDepth(this.pin.u, this.pin.v, true);
      else this.readout.classList.add('hide');
    });
  }

  async _readDepth(u, v, pinned) {
    if (this._depthBusy) return;
    this._depthBusy = true;
    try {
      const r = await fetch(`api/depth?u=${u.toFixed(4)}&v=${v.toFixed(4)}`);
      const d = await r.json();
      this.readout.classList.remove('hide');
      this.readout.textContent = d.stale ? 'no depth' : `${pinned ? 'pinned ' : ''}${isNum(d.metres) ? fmt(d.metres, 2, ' m') : 'no valid depth'}` +
        (isNum(d.valid_fraction) ? `  (${Math.round(d.valid_fraction * 100)} % valid, ${d.age_ms} ms)` : '');
    } catch (e) {
      this.readout.textContent = 'depth: no answer';
    }
    this._depthBusy = false;
  }
}
