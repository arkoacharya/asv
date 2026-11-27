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
</script>
</body>
</html>
"""
