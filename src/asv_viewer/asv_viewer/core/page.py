"""The viewer page: plain HTML + JavaScript, no external files (works with no internet)."""

PAGE = r"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{{TITLE}}</title>
<style>
  :root { --bg:#111418; --panel:#1b2026; --text:#e6e9ee; --muted:#9aa4b2; --ok:#3ecf6e; --warn:#f2b33d; --err:#ff5c5c; --accent:#38bdf8; }
  * { box-sizing: border-box; }
  body { margin:0; background:var(--bg); color:var(--text); font:14px/1.4 system-ui, sans-serif; }
  header { display:flex; flex-wrap:wrap; gap:8px; align-items:center; padding:8px 12px; background:var(--panel); }
  header h1 { font-size:15px; margin:0 12px 0 0; font-weight:600; }
  button { background:#2a313a; color:var(--text); border:1px solid #3a434e; border-radius:6px; padding:6px 10px; cursor:pointer; font:inherit; }
  button.on { background:var(--accent); color:#04121c; border-color:var(--accent); }
  #status { margin-left:auto; color:var(--muted); font-variant-numeric:tabular-nums; }
  #status .ok { color:var(--ok); } #status .warn { color:var(--warn); } #status .err { color:var(--err); }
  main { position:relative; max-width:1400px; margin:0 auto; padding:8px; }
  #wrap { position:relative; display:inline-block; width:100%; }
  #img { width:100%; height:auto; display:block; background:#000; cursor:crosshair; border-radius:4px; }
  #probe { position:absolute; pointer-events:none; padding:3px 7px; border-radius:4px; background:rgba(0,0,0,.75);
           color:#fff; font-variant-numeric:tabular-nums; white-space:nowrap; transform:translate(12px,12px); display:none; }
  #pin { position:absolute; width:14px; height:14px; margin:-7px 0 0 -7px; border:2px solid var(--accent); border-radius:50%; display:none; pointer-events:none; }
  #readout { margin-top:8px; color:var(--muted); font-variant-numeric:tabular-nums; }
  #readout b { color:var(--text); }
  #rec { margin-top:12px; padding:10px 12px; background:var(--panel); border-radius:6px; display:none; }
  #rec h2 { font-size:14px; margin:0 0 8px; font-weight:600; }
  #rec .row { display:flex; flex-wrap:wrap; gap:8px; align-items:center; }
  #rec input, #rec select { background:#0d1014; color:var(--text); border:1px solid #3a434e; border-radius:6px; padding:5px 8px; font:inherit; }
  #rec input[type=number] { width:70px; }
  #rec #recLabel { width:160px; }
  #recBtn { background:#7a1d1d; border-color:#a33; }
  #recBtn:disabled, #stopBtn:disabled { opacity:.4; cursor:default; }
  #bar { height:8px; background:#0d1014; border-radius:4px; margin:10px 0 6px; overflow:hidden; }
  #bar div { height:100%; width:0; background:var(--err); transition:width .3s linear; }
  #recState { color:var(--muted); font-variant-numeric:tabular-nums; }
  #recState .dot { display:inline-block; width:9px; height:9px; border-radius:50%; background:var(--err); margin-right:6px; animation:blink 1s infinite; }
  @keyframes blink { 50% { opacity:.2; } }
  #recent { margin-top:8px; color:var(--muted); font-size:12px; font-variant-numeric:tabular-nums; }
  #recent table { border-collapse:collapse; margin-top:2px; }
  #recent td { padding:2px 14px 2px 0; }
  #recent a { color:var(--accent); }
  #recWarn { display:none; margin:0 0 8px; padding:6px 9px; border-left:3px solid var(--warn); background:#2a2410; color:var(--text); }
</style>
</head>
<body>
<header>
  <h1>{{TITLE}}</h1>
  <button data-mode="colour">Colour</button>
  <button data-mode="blend" class="on">Colour + depth</button>
  <button data-mode="depth">Depth</button>
  <span id="status">connecting...</span>
</header>
<main>
  <div id="wrap">
    <img id="img" alt="live camera">
    <div id="probe"></div>
    <div id="pin"></div>
  </div>
  <div id="readout">Hover over the picture to read depth; click to pin a point. Yellow box = the probe's centre box.</div>
  <section id="rec">
    <h2>Record</h2>
    <div id="recWarn"></div>
    <div class="row">
      <label>Duration <input id="recMin" type="number" min="0" max="60" value="1"> min
        <input id="recSec" type="number" min="0" max="59" value="0"> s</label>
      <button data-dur="10">10 s</button><button data-dur="30">30 s</button>
      <button data-dur="60">1 min</button><button data-dur="300">5 min</button>
      <select id="recPreset"></select>
      <input id="recLabel" placeholder="label, e.g. bench_wall_3m" maxlength="40">
      <button id="recBtn">&#9679; Record</button>
      <button id="stopBtn" disabled>&#9632; Stop</button>
    </div>
    <div id="bar"><div></div></div>
    <div id="recState">idle</div>
    <div id="recent"></div>
  </section>
</main>
<script>
const img = document.getElementById('img'), probe = document.getElementById('probe'),
      pin = document.getElementById('pin'), readout = document.getElementById('readout'),
      statusEl = document.getElementById('status');
let mode = 'blend', pinned = null, busy = false, lastMove = 0;

function setMode(m) {
  mode = m;
  document.querySelectorAll('button[data-mode]').forEach(b => b.classList.toggle('on', b.dataset.mode === m));
  img.src = 'stream.mjpg?mode=' + m + '&t=' + Date.now();
}
document.querySelectorAll('button[data-mode]').forEach(b => b.onclick = () => setMode(b.dataset.mode));
img.onerror = () => setTimeout(() => setMode(mode), 1000);   // reconnect after a drop

function uv(ev) {
  const r = img.getBoundingClientRect();
  return [Math.min(1, Math.max(0, (ev.clientX - r.left) / r.width)),
          Math.min(1, Math.max(0, (ev.clientY - r.top) / r.height)), ev.clientX - r.left, ev.clientY - r.top];
}
function fmt(d) {
  if (!d || d.error) return d && d.error ? d.error : 'no reply';
  if (d.metres === null) return 'no depth here (' + Math.round(100 * d.valid_fraction) + '% valid)';
  return d.metres.toFixed(2) + ' m  (' + Math.round(100 * d.valid_fraction) + '% valid, age ' + d.age_ms + ' ms)';
}
async function query(u, v) {
  const r = await fetch('depth?u=' + u.toFixed(4) + '&v=' + v.toFixed(4));
  return r.json();
}
img.addEventListener('mousemove', async ev => {
  const now = performance.now();
  if (busy || now - lastMove < 80) return;
  lastMove = now; busy = true;
  const [u, v, x, y] = uv(ev);
  try {
    const d = await query(u, v);
    probe.textContent = fmt(d); probe.style.left = x + 'px'; probe.style.top = y + 'px'; probe.style.display = 'block';
  } catch (e) { probe.textContent = 'viewer not reachable'; }
  busy = false;
});
img.addEventListener('mouseleave', () => probe.style.display = 'none');
img.addEventListener('click', ev => {
  const [u, v, x, y] = uv(ev);
  pinned = [u, v]; pin.style.left = x + 'px'; pin.style.top = y + 'px'; pin.style.display = 'block';
});
async function tick() {
  try {
    const s = await (await fetch('status')).json();
    const cls = s.level === 0 ? 'ok' : (s.level === 1 ? 'warn' : 'err');
    statusEl.innerHTML = '<span class="' + cls + '">' + (s.camera || 'camera') + ': ' + s.message + '</span>' +
      '  ·  colour ' + s.colour_hz.toFixed(1) + ' Hz, age ' + s.colour_age_ms + ' ms' +
      '  ·  depth ' + s.depth_hz.toFixed(1) + ' Hz, age ' + s.depth_age_ms + ' ms';
    let txt = 'Centre box: <b>' + fmt(s.centre) + '</b>';
    if (pinned) txt += '  ·  Pinned point: <b>' + fmt(await query(pinned[0], pinned[1])) + '</b>';
    readout.innerHTML = txt;
  } catch (e) { statusEl.innerHTML = '<span class="err">viewer not reachable</span>'; }
}
setMode('blend'); tick(); setInterval(tick, 1000);

// ---------------------------------------------------------------- recording
// Two recorders on the Jetson: MP4 of the colour feed (/video) and ROS bags (/record).
const recEl = document.getElementById('rec'), recBtn = document.getElementById('recBtn'),
      stopBtn = document.getElementById('stopBtn'), recState = document.getElementById('recState'),
      bar = document.querySelector('#bar div'), recent = document.getElementById('recent'),
      recMin = document.getElementById('recMin'), recSec = document.getElementById('recSec'),
      recPreset = document.getElementById('recPreset'), recLabel = document.getElementById('recLabel'),
      recWarnEl = document.getElementById('recWarn');
const mb = b => (b / 1e6).toFixed(b < 1e8 ? 1 : 0) + ' MB';
const clock = t => { t = Math.max(0, Math.round(t)); return Math.floor(t / 60) + ':' + String(t % 60).padStart(2, '0'); };
const esc = t => String(t).replace(/[&<>"]/g, c => ({'&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;'}[c]));
let presetsFilled = false, active = null;   // active: 'video' | 'bag' | null
document.querySelectorAll('button[data-dur]').forEach(b => b.onclick = () => {
  const d = +b.dataset.dur; recMin.value = Math.floor(d / 60); recSec.value = d % 60;
});
async function post(path, body) {
  const r = await fetch(path, {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body || {})});
  const j = await r.json();
  if (!r.ok) throw new Error(j.error || r.status);
  return j;
}
recBtn.onclick = async () => {
  const secs = (+recMin.value || 0) * 60 + (+recSec.value || 0);
  if (secs < 1) { recState.textContent = 'set a duration first'; return; }
  recBtn.disabled = true;
  try {
    if (recPreset.value === 'video') await post('video/start', {seconds: secs, label: recLabel.value});
    else await post('record/start', {seconds: secs, label: recLabel.value, preset: recPreset.value});
    recTick();
  } catch (e) { recState.innerHTML = '<span style="color:var(--err)">' + esc(e.message) + '</span>'; recBtn.disabled = false; }
};
stopBtn.onclick = async () => {
  stopBtn.disabled = true;
  try { await post(active === 'bag' ? 'record/stop' : 'video/stop'); recTick(); } catch (e) {}
};
function fillPresets(v, b) {
  if (presetsFilled || (!v && !b)) return;
  if (v && v.state !== 'unavailable') recPreset.add(new Option('MP4 video: colour feed, full resolution', 'video'));
  if (b && b.presets) for (const [k, t] of Object.entries(b.presets)) recPreset.add(new Option('ROS bag: ' + t, k));
  presetsFilled = true;
}
function showRec(v, b) {
  const vOk = v && v.state !== 'unavailable', bOk = b && b.state !== 'unavailable';
  if (!vOk && !bOk) { recEl.style.display = 'none'; return; }
  recEl.style.display = 'block';
  fillPresets(vOk ? v : null, bOk ? b : null);
  const warn = vOk ? [v.ffmpeg_problem, v.transport_warning].filter(Boolean).join(' | ') : '';
  recWarnEl.style.display = warn ? 'block' : 'none';
  recWarnEl.textContent = warn;
  active = vOk && v.state !== 'idle' ? 'video' : (bOk && b.state !== 'idle' ? 'bag' : null);
  recBtn.disabled = active !== null;
  stopBtn.disabled = !(active === 'video' ? ['waiting', 'recording'].includes(v.state) : active === 'bag' && b.state === 'recording');
  if (active === 'video') {
    bar.style.width = (100 * Math.min(1, v.elapsed_s / v.seconds)) + '%';
    recState.innerHTML = v.state === 'waiting' ? 'waiting for the first colour frame...' :
      (v.state === 'recording' ? '<span class="dot"></span>REC ' + clock(v.elapsed_s) + ' / ' + clock(v.seconds) +
       '  ·  ' + v.frames + ' frames' + (v.size ? ' (' + v.size + ')' : '') + '  ·  ' + mb(v.bytes || 0) +
       (v.dropped ? '  ·  <span style="color:var(--warn)">' + v.dropped + ' dropped (encoder behind)</span>' : '') +
       '  ·  ' + v.free_gb + ' GB free'
       : 'finishing the MP4...');
  } else if (active === 'bag') {
    bar.style.width = (100 * Math.min(1, b.elapsed_s / b.seconds)) + '%';
    recState.innerHTML = (b.state === 'recording' ? '<span class="dot"></span>REC ' : 'closing the bag... ') +
      clock(b.elapsed_s) + ' / ' + clock(b.seconds) + '  ·  ' + mb(b.bytes || 0) + '  ·  ' + esc(b.name);
  } else {
    bar.style.width = '0';
    const lv = vOk ? v.last : null, lb = bOk ? b.last : null;
    let txt = '';
    if (lv) txt += lv.ok ? 'Saved <b>' + esc(lv.file) + '</b>: ' + lv.frames + ' frames, ' + lv.width + 'x' + lv.height +
        ', ' + lv.seconds + ' s at ' + lv.fps + ' fps, ' + mb(lv.bytes) + (lv.dropped ? ', <span style="color:var(--warn)">' + lv.dropped + ' frames dropped</span>' : '') +
        ' (' + esc(lv.reason) + ')' + (lv.note ? '. ' + esc(lv.note) : '')
      : '<span style="color:var(--err)">Video failed: ' + esc(lv.error || lv.reason) + '</span>';
    if (lb && !lv) txt += (lb.ok ? 'Saved bag <b>' + esc(lb.name) + '</b>: ' + lb.recorded_s + ' s, ' + mb(lb.bytes)
      : '<span style="color:var(--err)">Bag failed: ' + esc(lb.reason) + '</span>');
    recState.innerHTML = txt || ('idle  ·  ' + ((vOk && v.free_gb) || (bOk && b.free_gb)) + ' GB free');
  }
  let html = '';
  if (vOk && v.recent && v.recent.length) {
    html += 'Videos in ' + esc(v.video_dir) + ':<table>' + v.recent.slice(0, 8).map(r =>
      '<tr><td>' + esc(r.file) + '</td><td>' + mb(r.bytes) + '</td><td><a href="files/' + encodeURIComponent(r.file) +
      '">download MP4</a>' + (r.csv ? ' · <a href="files/' + encodeURIComponent(r.csv) + '">frames CSV</a>' : '') +
      '</td></tr>').join('') + '</table>';
  }
  if (bOk && b.recent && b.recent.length) {
    html += 'Bags in ' + esc(b.bag_dir) + ': ' + b.recent.slice(0, 5).map(r => esc(r.name) + ' (' + mb(r.bytes) + ')').join('  ·  ');
  }
  recent.innerHTML = html;
}
async function getJson(path) { try { return await (await fetch(path)).json(); } catch (e) { return null; } }
async function recTick() { showRec(await getJson('video'), await getJson('record')); }
recTick(); setInterval(recTick, 1000);
</script>
</body>
</html>
"""
