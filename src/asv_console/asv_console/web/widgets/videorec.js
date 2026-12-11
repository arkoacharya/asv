// Camera video recording (core/video.py): a compact control for the Camera view's toolbar and
// a full panel for the Record view. Both read state.video and use the same operations, so a
// recording started in one shows in the other.

import { h, clear, fmt, fmtDur, isNum } from '../ui.js';

export const LENGTHS = [[10, '10 s'], [30, '30 s'], [60, '1 min'], [120, '2 min'], [300, '5 min'], [600, '10 min'], [1800, '30 min']];
const prefs = { duration: 60, label: '', mode: 'auto', width: 1280, fps: 15 };   // kept while the page is open

const active = v => v && ['waiting', 'recording', 'finishing'].includes(v.state);

function progressText(v) {
  if (v.state === 'waiting') return 'starting…';
  if (v.state === 'finishing') return 'saving the file…';
  return `${fmtDur(v.elapsed_s)} of ${fmtDur(v.requested_s)}`;
}

function start(ctx, extra = {}) {
  return ctx.op('video_start', Object.assign({ duration_s: prefs.duration, label: prefs.label, mode: prefs.mode,
    width: prefs.width, fps: prefs.fps }, extra));
}

// ------------------------------------------------------------------ compact (Camera view)
export class VideoButton {
  constructor(parent, ctx) {
    this.ctx = ctx;
    this.el = h('span', { class: 'row', style: { gap: '6px' } });
    parent.append(this.el);
    this.update();
  }

  update() {
    const v = this.ctx.store.state && this.ctx.store.state.video;
    const can = this.ctx.store.can('video_start');
    const el = clear(this.el);
    if (active(v)) {
      el.append(h('span', { style: { color: 'var(--port)', fontWeight: 600, fontVariantNumeric: 'tabular-nums' },
        title: `${v.name}: ${v.mode_text || ''}${v.reason ? ' (' + v.reason + ')' : ''}${v.note ? '; ' + v.note : ''}` }, '● ', progressText(v)),
      h('button', { class: 'btn small stop', disabled: !can || v.state === 'finishing', onclick: () => this.ctx.op('video_stop') }, 'Stop video'));
      return;
    }
    const len = h('select', { title: 'Length of the video', disabled: !can },
      ...LENGTHS.map(([s, t]) => h('option', { value: s, selected: s === prefs.duration }, t)));
    if (!LENGTHS.some(([s]) => s === prefs.duration)) len.prepend(h('option', { value: prefs.duration, selected: true }, fmtDur(prefs.duration)));
    len.onchange = () => { prefs.duration = +len.value; };
    el.append(len, h('button', { class: 'btn small', disabled: !can, onclick: () => start(this.ctx),
      title: can ? 'Record the camera to a video file on the boat (Record view lists them)' : 'Take control to record' }, '● Record video'));
  }
}

// ------------------------------------------------------------------ full panel (Record view)
export class VideoPanel {
  constructor(parent, ctx) {
    this.ctx = ctx;
    this.cur = h('div', { class: 'panel' });
    this.list = h('div', { class: 'panel' });
    parent.append(h('div', { class: 'grid2', style: { marginTop: '10px' } }, this.cur, this.list));
    this.render();
    this.load();
  }

  render() {
    const ctx = this.ctx, v = ctx.store.state && ctx.store.state.video;
    const can = ctx.store.can('video_start');
    const cur = clear(this.cur);
    cur.append(h('header', {}, h('h3', {}, 'Camera video'), v && isNum(v.free_gb) ? h('span', { class: 'muted' }, `free ${fmt(v.free_gb, 1, ' GB')}`) : null));
    if (active(v)) {
      const frac = v.requested_s ? Math.min(1, (v.elapsed_s || 0) / v.requested_s) : 0;
      cur.append(h('div', { class: 'big', style: { color: 'var(--port)', fontSize: '20px', wordBreak: 'break-all' } }, '● ', v.name),
        h('div', { class: 'budget', style: { margin: '8px 0' } }, h('i', { style: { width: `${(100 * frac).toFixed(1)}%` } })),
        h('dl', { class: 'kv' },
          h('dt', {}, 'Progress'), h('dd', {}, progressText(v)),
          h('dt', {}, 'How'), h('dd', {}, v.mode_text || (v.state === 'waiting' ? 'waiting for a camera keyframe' : '')),
          h('dt', {}, 'Size'), h('dd', {}, fmt(v.size_mb, 0, ' MB')),
          h('dt', {}, 'Frames'), h('dd', {}, String(v.frames) + (isNum(v.fps) ? `, ${fmt(v.fps, 1)} fps` : '') + (v.dups ? `, ${v.dups} repeated` : '')),
          h('dt', {}, 'Started by'), h('dd', {}, v.who)),
        v.reason ? h('div', { class: 'muted', style: { marginTop: '6px' } }, `Re-encoding because: ${v.reason}`) : null,
        v.note ? h('div', { style: { color: 'var(--amber)', marginTop: '6px' } }, v.note) : null,
        h('div', { class: 'row', style: { marginTop: '10px' } },
          h('button', { class: 'btn stop', disabled: !can || v.state === 'finishing', onclick: () => ctx.op('video_stop') }, 'Stop now and keep the video')));
      return;
    }
    const lenSeg = h('div', { class: 'seg', role: 'group' }, ...LENGTHS.map(([s, t]) => h('button', {
      class: s === prefs.duration ? 'on' : '', onclick: () => { prefs.duration = s; this.render(); } }, t)));
    const mins = h('input', { type: 'number', min: 0, max: 30, step: 1, value: Math.floor(prefs.duration / 60), style: { width: '64px' } });
    const secs = h('input', { type: 'number', min: 0, max: 59, step: 1, value: prefs.duration % 60, style: { width: '64px' } });
    const setCustom = () => {
      const s = Math.max(1, Math.min((v && v.max_s) || 1800, (+mins.value || 0) * 60 + (+secs.value || 0)));
      prefs.duration = s;
      for (const b of lenSeg.children) b.classList.remove('on');
    };
    mins.oninput = secs.oninput = setCustom;
    const lab = h('input', { type: 'text', placeholder: 'label, e.g. gates_backlit', value: prefs.label, style: { width: '100%' } });
    lab.oninput = () => { prefs.label = lab.value; };
    const how = h('select', {},
      h('option', { value: 'auto', selected: prefs.mode === 'auto' }, 'Best available (camera H.265, else re-encode)'),
      h('option', { value: 'camera', selected: prefs.mode === 'camera' }, 'Camera H.265 only (full quality)'),
      h('option', { value: 'encode', selected: prefs.mode === 'encode' }, 'Re-encode on the Jetson'));
    how.onchange = () => { prefs.mode = how.value; };
    const width = h('select', { title: 'Re-encoded size' }, ...[640, 960, 1280, 1920].map(w => h('option', { value: w, selected: w === prefs.width }, `${w} px`)));
    width.onchange = () => { prefs.width = +width.value; };
    const fps = h('select', { title: 'Re-encoded rate' }, ...[5, 10, 15, 30].map(f => h('option', { value: f, selected: f === prefs.fps }, `${f} fps`)));
    fps.onchange = () => { prefs.fps = +fps.value; };
    cur.append(h('div', { class: 'stack' },
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'Length'), lenSeg),
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'or'), mins, h('span', { class: 'muted' }, 'min'), secs, h('span', { class: 'muted' }, 's')),
      lab,
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'How'), how),
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'When re-encoding'), width, fps),
      h('div', { class: 'row' },
        h('button', { class: 'btn primary', disabled: !can, onclick: () => start(ctx) }, 'Record video'),
        v && v.last ? h('span', { class: 'muted' }, `last: ${v.last}`) : null),
      v && v.error ? h('div', { style: { color: 'var(--port)' } }, v.error) : null,
      v && v.ffmpeg === false ? h('div', { style: { color: 'var(--amber)' } }, 'ffmpeg is not installed on the boat: camera videos stay .h265 (VLC plays them) and re-encoding is off. sudo apt install ffmpeg') : null,
      h('p', { class: 'muted', style: { fontSize: '12.5px' } },
        'In the boat mode the camera\'s own H.265 is saved as it is: full 1920 x 1200 at 30 fps, about 150 MB a minute, nothing re-encoded. ' +
        'With the camera in raw mode the Jetson re-encodes a smaller copy. Each video gets a .json beside it with who, when, and the camera settings.')));
  }

  async load() {
    const ctx = this.ctx;
    const r = await ctx.op('video_list', {}, { quiet: true });
    const list = clear(this.list);
    list.append(h('header', {}, h('h3', {}, 'Videos on the boat'), r.ok ? h('span', { class: 'muted mono' }, r.data.dir) : null));
    if (!r.ok || !r.data.items.length) { list.append(h('div', { class: 'empty' }, 'No videos yet')); return; }
    const can = ctx.store.can('video_delete');
    list.append(h('div', { class: 'scroll', style: { maxHeight: '60vh' } }, h('table', { class: 't' },
      h('tr', {}, h('th', {}, 'Video'), h('th', { class: 'r' }, 'Length'), h('th', { class: 'r' }, 'Size'), h('th', {}, 'How'), h('th', {}, '')),
      ...r.data.items.map(it => {
        const url = `/api/video?file=${encodeURIComponent(it.file)}`;
        return h('tr', {},
          h('td', { title: [it.who && `by ${it.who}`, it.stop_reason, it.reason && `re-encoded: ${it.reason}`, it.note].filter(Boolean).join('; ') }, it.file),
          h('td', { class: 'r' }, isNum(it.duration_s) ? fmtDur(it.duration_s) : '—'),
          h('td', { class: 'r' }, fmt(it.size_mb, 0, ' MB')),
          h('td', { class: 'muted' }, it.mode === 'camera' ? 'camera' : it.mode === 'encode' ? 're-encoded' : '—'),
          h('td', { class: 'r', style: { whiteSpace: 'nowrap' } },
            it.file.endsWith('.mp4') ? h('a', { class: 'btn small ghost', href: url, target: '_blank', rel: 'noopener',
              title: it.codec === 'hevc' ? 'H.265: plays in the browser only where the computer decodes HEVC; VLC always' : '' }, 'Play') : null,
            h('a', { class: 'btn small ghost', href: url + '&dl=1', download: it.file }, 'Download'),
            h('button', { class: 'btn small ghost', disabled: !can, onclick: async () => {
              if (!(await ctx.confirmDialog('Delete this video?', `${it.file} (${fmt(it.size_mb, 0, ' MB')}) is removed from the boat. This cannot be undone.`, 'Delete', true))) return;
              await ctx.op('video_delete', { file: it.file });
              this.load();
            } }, 'Delete')));
      }))));
  }

  update() {
    const a = document.activeElement;
    const v = this.ctx.store.state && this.ctx.store.state.video;
    const was = this._active;
    this._active = active(v);
    if (was && !this._active) this.load();                    // a video just finished: show it
    if (a && this.cur.contains(a) && a.matches('input, select')) return;
    this.render();
  }
}
