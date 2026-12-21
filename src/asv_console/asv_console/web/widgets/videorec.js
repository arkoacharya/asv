// Camera video recording (core/video.py): a compact control for the Camera view's toolbar and
// a full panel for the Record view. Both read state.video and use the same operations, so a
// recording started in one shows in the other.
//
// Both are built once and then only updated in place (text, widths, disabled flags): state
// frames arrive at 5 Hz, and a button rebuilt between press and release never gets the click.

import { h, clear, fmt, fmtDur, isNum, held } from '../ui.js';

export const LENGTHS = [[10, '10 s'], [30, '30 s'], [60, '1 min'], [120, '2 min'], [300, '5 min'], [600, '10 min'], [1800, '30 min']];
const prefs = { duration: 60, label: '' };   // kept while the page is open; how is chosen on the boat

export const isActive = v => !!(v && ['waiting', 'recording', 'finishing'].includes(v.state));

/** Short text for the recording signs: header badge, camera picture, tab title. */
export function recLabel(v) {
  if (!isActive(v)) return '';
  if (v.state === 'waiting') return 'REC starting';
  if (v.state === 'finishing') return 'REC saving';
  return `REC ${fmtDur(v.elapsed_s)} / ${fmtDur(v.requested_s)}`;
}

function progressText(v) {
  if (v.state === 'waiting') return 'starting: waiting for the camera';
  if (v.state === 'finishing') return 'saving the file';
  return `${fmtDur(v.elapsed_s)} of ${fmtDur(v.requested_s)}, ${fmtDur(v.remaining_s)} left`;
}

async function start(ctx, button) {
  const text = button.textContent;
  button.disabled = true;
  button.textContent = 'Starting…';
  const r = await ctx.op('video_start', { duration_s: prefs.duration, label: prefs.label });
  button.textContent = text;
  button.disabled = false;
  return r;
}

const vstate = ctx => (ctx.store.state && ctx.store.state.video) || null;

// ------------------------------------------------------------------ compact (Camera view)
export class VideoButton {
  constructor(parent, ctx) {
    this.ctx = ctx;
    this.len = h('select', { title: 'Length of the video' },
      ...LENGTHS.map(([s, t]) => h('option', { value: s, selected: s === prefs.duration }, t)));
    if (!LENGTHS.some(([s]) => s === prefs.duration)) this.len.prepend(h('option', { value: prefs.duration, selected: true }, fmtDur(prefs.duration)));
    this.len.onchange = () => { prefs.duration = +this.len.value; };
    this.go = h('button', { class: 'btn small rec', onclick: () => start(ctx, this.go).then(() => this.update()) }, '● Record video');
    this.idle = h('span', { class: 'row', style: { gap: '6px' } }, this.len, this.go);
    this.txt = h('span', { class: 'rectext' });
    this.stop = h('button', { class: 'btn small stop', onclick: () => ctx.op('video_stop') }, '■ Stop video');
    this.live = h('span', { class: 'row', style: { gap: '6px' }, hidden: true }, this.txt, this.stop);
    parent.append(this.idle, this.live);
    this.update();
  }

  update() {
    const v = vstate(this.ctx), can = this.ctx.store.can('video_start'), on = isActive(v);
    this.idle.hidden = on;
    this.live.hidden = !on;
    if (!on) {
      this.len.disabled = !can;
      if (this.go.textContent !== 'Starting…') this.go.disabled = !can;
      this.go.title = can ? 'Record the camera picture to a video file on the boat (the Record view lists them)'
        : 'Take control (top right) to record';
      return;
    }
    this.txt.textContent = '● ' + recLabel(v);
    this.txt.title = `${v.name}: ${v.mode_text || 'starting'}${v.reason ? ' (' + v.reason + ')' : ''}${v.note ? '; ' + v.note : ''}`;
    this.stop.disabled = !can || v.state === 'finishing';
  }
}

// ------------------------------------------------------------------ full panel (Record view)
export class VideoPanel {
  constructor(parent, ctx) {
    this.ctx = ctx;
    this.cur = h('div', { class: 'panel' });
    this.list = h('div', { class: 'panel' });
    this.listKey = null;
    parent.append(h('div', { class: 'grid2', style: { marginTop: '10px' } }, this.cur, this.list));
    this.free = h('span', { class: 'muted' });
    this.cur.append(h('header', {}, h('h3', {}, 'Camera video'), this.free));
    this.buildForm();
    this.buildLive();
    this.update();
    this.load();
  }

  buildForm() {
    const ctx = this.ctx;
    this.seg = h('div', { class: 'seg', role: 'group', 'aria-label': 'Length' }, ...LENGTHS.map(([s, t]) => {
      const b = h('button', { onclick: () => { prefs.duration = s; this.syncLength(); } }, t);
      b.dataset.s = s;
      return b;
    }));
    this.mins = h('input', { type: 'number', min: 0, max: 30, step: 1, style: { width: '64px' }, 'aria-label': 'minutes' });
    this.secs = h('input', { type: 'number', min: 0, max: 59, step: 1, style: { width: '64px' }, 'aria-label': 'seconds' });
    this.mins.oninput = this.secs.oninput = () => {
      const v = vstate(ctx);
      prefs.duration = Math.max(1, Math.min((v && v.max_s) || 1800, (+this.mins.value || 0) * 60 + (+this.secs.value || 0)));
      this.syncLength(false);
    };
    const lab = h('input', { type: 'text', placeholder: 'label, e.g. gates_backlit', value: prefs.label, style: { width: '100%' } });
    lab.oninput = () => { prefs.label = lab.value; };
    this.go = h('button', { class: 'btn primary', onclick: () => start(ctx, this.go).then(() => this.update()) }, '● Record video');
    this.why = h('span', { class: 'muted' });
    this.err = h('div', { style: { color: 'var(--port)' }, hidden: true });
    this.noff = h('div', { style: { color: 'var(--amber)' }, hidden: true },
      'ffmpeg is not installed on the boat: camera videos stay .h265 (VLC plays them) and re-encoding is off. sudo apt install ffmpeg');
    this.form = h('div', { class: 'stack' },
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'Length'), this.seg),
      h('div', { class: 'row' }, h('span', { class: 'muted' }, 'or'), this.mins, h('span', { class: 'muted' }, 'min'), this.secs, h('span', { class: 'muted' }, 's')),
      lab,
      h('div', { class: 'row' }, this.go, this.why),
      this.err, this.noff,
      h('p', { class: 'muted', style: { fontSize: '12.5px' } },
        'Records the camera picture to an .mp4 on the boat: no detections, overlays or sensor data (Recording above is for those). ' +
        'Camera in its normal H.265 mode: the camera\'s own video, full 1920 x 1200 at 30 fps, about 150 MB a minute. ' +
        'Camera started with rgb:=raw: a 1280 px, 15 fps copy encoded on the Jetson.'));
    this.cur.append(this.form);
    this.syncLength();
  }

  syncLength(setFields = true) {
    for (const b of this.seg.children) b.classList.toggle('on', +b.dataset.s === prefs.duration);
    if (setFields) {
      this.mins.value = Math.floor(prefs.duration / 60);
      this.secs.value = prefs.duration % 60;
    }
  }

  buildLive() {
    const f = this.f = {};
    const row = (label, key) => [h('dt', {}, label), f[key] = h('dd', {})];
    this.bar = h('i', { style: { width: '0%' } });
    this.liveEl = h('div', { hidden: true },
      f.title = h('div', { class: 'rectext big', style: { fontSize: '20px', wordBreak: 'break-all' } }),
      h('div', { class: 'budget', style: { margin: '8px 0' } }, this.bar),
      h('dl', { class: 'kv' }, ...row('Progress', 'progress'), ...row('How', 'how'), ...row('Size', 'size'),
        ...row('Frames', 'frames'), ...row('Started by', 'who')),
      f.reason = h('div', { class: 'muted', style: { marginTop: '6px' }, hidden: true }),
      f.note = h('div', { style: { color: 'var(--amber)', marginTop: '6px' }, hidden: true }),
      h('div', { class: 'row', style: { marginTop: '10px' } },
        this.stop = h('button', { class: 'btn stop', onclick: () => this.ctx.op('video_stop') }, '■ Stop now and keep the video')));
    this.cur.append(this.liveEl);
  }

  update() {
    const v = vstate(this.ctx), can = this.ctx.store.can('video_start'), on = isActive(v);
    this.free.textContent = v && isNum(v.free_gb) ? `free ${fmt(v.free_gb, 1, ' GB')}` : '';
    this.form.hidden = on;
    this.liveEl.hidden = !on;
    if (this._wasActive && !on) { this.listKey = null; this.load(); }    // a video just finished: show it
    this._wasActive = on;
    if (!on) {
      if (this.go.textContent !== 'Starting…') this.go.disabled = !can;
      this.why.textContent = !can ? 'Take control (top right) to record' : v && v.last ? `last: ${v.last}` : '';
      this.err.hidden = !(v && v.error);
      this.err.textContent = (v && v.error) || '';
      this.noff.hidden = !(v && v.ffmpeg === false);
      return;
    }
    const f = this.f;
    f.title.textContent = `● ${v.state === 'recording' ? 'Recording' : v.state === 'waiting' ? 'Starting' : 'Saving'}  ${v.name}`;
    this.bar.style.width = `${(100 * (v.requested_s ? Math.min(1, (v.elapsed_s || 0) / v.requested_s) : 0)).toFixed(1)}%`;
    f.progress.textContent = progressText(v);
    f.how.textContent = v.mode_text || 'waiting for a camera keyframe';
    f.size.textContent = fmt(v.size_mb, 0, ' MB');
    f.frames.textContent = String(v.frames) + (isNum(v.fps) ? `, ${fmt(v.fps, 1)} fps` : '') + (v.dups ? `, ${v.dups} repeated` : '');
    f.who.textContent = v.who || '';
    f.reason.hidden = !v.reason;
    f.reason.textContent = v.reason ? `Re-encoding because: ${v.reason}` : '';
    f.note.hidden = !v.note;
    f.note.textContent = v.note || '';
    this.stop.disabled = !can || v.state === 'finishing';
  }

  async load() {
    const ctx = this.ctx;
    const r = await ctx.op('video_list', {}, { quiet: true });
    const key = JSON.stringify([r.ok && r.data, ctx.store.can('video_delete')]);
    if (key === this.listKey || held(this.list)) return;     // unchanged, or the operator is clicking in it
    this.listKey = key;
    const list = clear(this.list);
    list.append(h('header', {}, h('h3', {}, 'Videos on the boat'), r.ok ? h('span', { class: 'muted mono' }, r.data.dir) : null));
    if (!r.ok || !r.data.items.length) { list.append(h('div', { class: 'empty' }, 'No videos yet')); return; }
    const can = ctx.store.can('video_delete');
    list.append(h('div', { class: 'scroll', style: { maxHeight: '60vh' } }, h('table', { class: 't' },
      h('tr', {}, h('th', {}, 'Video'), h('th', { class: 'r' }, 'Length'), h('th', { class: 'r' }, 'Size'), h('th', {}, 'How'), h('th', {}, '')),
      ...r.data.items.map(it => {
        const url = `api/video?file=${encodeURIComponent(it.file)}`;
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
              this.listKey = null;
              this.load();
            } }, 'Delete')));
      }))));
  }
}
