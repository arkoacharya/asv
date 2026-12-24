"""Verdicts: turn telemetry into the status tiles across the top of every view.

ROS-free and pure: every rule takes plain dicts and returns a Tile. A tile always says WHY
(the `why` field becomes the tooltip and the checklist line), because "GNSS: red" on a
sunny shore is useless without "only 5 satellites used".

Levels, in order of severity:
  ok     working as intended
  info   no judgement (e.g. the mode the autopilot is in)
  warn   works, degraded; worth a look before a run
  bad    will not work or is unsafe for a run
  stale  the source has spoken before but is silent now (its age is shown)
  off    never heard from: not running, or not built yet (the hint says which)

Blanks over guesses: a missing input never becomes a green tile.
"""
import math
from dataclasses import asdict, dataclass, field
from typing import Any, Callable, Dict, List, Optional

LEVELS = ('ok', 'info', 'warn', 'bad', 'stale', 'off')
RANK = {'ok': 0, 'info': 0, 'off': 1, 'stale': 2, 'warn': 2, 'bad': 3}

# Unicore position / heading solution types (asv_interfaces/GnssHeading)
SOL_NAMES = {0: 'NONE', 1: 'FIXEDPOS', 8: 'DOPPLER', 16: 'SINGLE', 17: 'PSRDIFF', 18: 'SBAS',
             32: 'L1_FLOAT', 34: 'NARROW_FLOAT', 48: 'L1_INT', 49: 'WIDE_INT', 50: 'NARROW_INT'}
INS_MODES = {0: 'NOT TRACKING', 1: 'ALIGNING', 2: 'TRACKING', 3: 'GNSS LOST'}
LINK_NAMES = {0: 'DISCONNECTED', 1: 'CONFIGURING', 2: 'STREAMING', 3: 'STALE'}


@dataclass
class Tile:
    id: str
    label: str
    level: str
    value: str
    sub: str = ''
    why: str = ''
    age_s: Optional[float] = None
    checks: List[str] = field(default_factory=list)   # failing check lines, for preflight

    def to_dict(self) -> Dict[str, Any]:
        return asdict(self)


DEFAULT_THRESHOLDS = {
    'gnss_min_sats': 8,
    'gnss_warn_sats': 12,
    'gnss_warn_sigma_m': 2.5,
    'gnss_bad_sigma_m': 5.0,
    'imu_min_hz': 180.0,
    'gravity_warn_deg': 2.0,
    'time_ok_ms': 2.0,          # PPS-disciplined: well under a millisecond
    'time_warn_ms': 20.0,       # SHM only: a few ms; past 20 ms the host is not disciplined (D-018)
    'cpu_temp_warn_c': 75.0,
    'cpu_temp_bad_c': 90.0,
    'disk_warn_gb': 20.0,
    'disk_bad_gb': 5.0,
    'mem_warn_frac': 0.85,
    'batt_warn_v': 14.4,        # 4S Li-ion/LiPo: 3.6 V a cell (GUESS until the pack is chosen)
    'batt_bad_v': 13.6,
}


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def fmt(v, digits=1, unit='') -> str:
    return '—' if not _num(v) else f'{v:.{digits}f}{unit}'


class Context:
    """What a rule sees: fresh values, last-known values and ages, and thresholds."""

    def __init__(self, fresh: Dict[str, Any], latest: Dict[str, Any], ages: Dict[str, Optional[float]],
                 thresholds: Optional[Dict[str, float]] = None, hints: Optional[Dict[str, str]] = None):
        self.fresh, self.latest, self.ages = fresh, latest, ages
        self.th = dict(DEFAULT_THRESHOLDS, **(thresholds or {}))
        self.hints = hints or {}

    def missing(self, tile_id: str, label: str, key: str, hint: str) -> Optional[Tile]:
        """The stale/off tile when `key` is not fresh, else None."""
        if self.fresh.get(key) is not None:
            return None
        age = self.ages.get(key)
        if self.latest.get(key) is None:
            return Tile(tile_id, label, 'off', '—', self.hints.get(key, hint), self.hints.get(key, hint))
        return Tile(tile_id, label, 'stale', 'STALE', f'silent {age:.0f} s' if age is not None else '',
                    f'{key}: last sample {age:.1f} s ago' if age is not None else f'{key}: stale', age)


# ---------------------------------------------------------------------------------- rules

def autopilot(c: Context) -> Tile:
    m = c.missing('autopilot', 'Autopilot', 'mav.state', 'MAVROS not running (T-105)')
    if m:
        return m
    s = c.fresh['mav.state']
    if not s.get('connected'):
        return Tile('autopilot', 'Autopilot', 'bad', 'NO FCU', 'MAVROS up, Pixhawk silent',
                    'MAVROS reports no connection to the Pixhawk')
    armed = bool(s.get('armed'))
    return Tile('autopilot', 'Autopilot', 'warn' if armed else 'info', s.get('mode') or '?',
                'ARMED' if armed else 'disarmed', 'ArduPilot mode and arm state from /mavros/state')


def estop(c: Context) -> Tile:
    m = c.missing('estop', 'E-stop', 'safety.estop', 'no e-stop telemetry yet (safety MCU, T-106)')
    if m:
        return m
    e = c.fresh['safety.estop']
    if e.get('engaged'):
        return Tile('estop', 'E-stop', 'bad', 'ENGAGED', e.get('source', ''),
                    'thruster power is cut (' + (e.get('source') or 'source unknown') + ')')
    return Tile('estop', 'E-stop', 'ok', 'RUN', 'power on', 'e-stops released; a readout only, the kill is hardware')


NAV_HINT = 'position and heading not running (localization.launch.py)'
SOURCE_NAMES = {'vn200': 'VN-200', 'um982': 'UM982', 'sim': 'simulator'}


def _source(n: Dict[str, Any], what: str) -> str:
    return SOURCE_NAMES.get(n.get(f'{what}_src'), n.get(f'{what}_src') or 'none')


def _why_not(sources) -> str:
    return '; '.join(f'{SOURCE_NAMES.get(s["name"], s["name"])}: {s["reason"]}' for s in sources or [])


def gnss(c: Context) -> Tile:
    """The position in use (T-301), whichever receiver it comes from."""
    m = c.missing('gnss', 'Position', 'nav.state', NAV_HINT)
    if m:
        return m
    n, th = c.fresh['nav.state'], c.th
    src, sig = _source(n, 'pos'), n.get('sig')
    if not _num(n.get('lat')):
        why = _why_not(n.get('pos')) or 'no usable source'
        return Tile('gnss', 'Position', 'bad', 'LOST', 'no usable source', why, checks=[why])
    checks, warn, sub = [], [], f'σ {fmt(sig, 1, " m")}'
    if _num(sig) and sig > th['gnss_bad_sigma_m']:
        checks.append(f'horizontal sigma {sig:.1f} m (> {th["gnss_bad_sigma_m"]} m)')
    elif _num(sig) and sig > th['gnss_warn_sigma_m']:
        warn.append(f'sigma {sig:.1f} m')
    if n.get('pos_fallback'):
        warn.append(f'on the {src}, not the selected {SOURCE_NAMES.get(n.get("pos_sel"), n.get("pos_sel"))} '
                    f'({_why_not([s for s in n.get("pos") or [] if s["name"] == n.get("pos_sel")])})')
    s = c.fresh.get('gnss.status')
    if n.get('pos_src') == 'um982' and s:
        used = s.get('sats_used', 0) or 0
        sub += f', {used} sats'
        if used < th['gnss_min_sats']:
            checks.append(f'only {used} satellites used (< {th["gnss_min_sats"]})')
        elif used < th['gnss_warn_sats']:
            warn.append(f'{used} satellites')
    if checks:
        return Tile('gnss', 'Position', 'bad', src, sub, '; '.join(checks), checks=checks)
    return Tile('gnss', 'Position', 'warn' if warn else 'ok', src, sub, '; '.join(warn) or f'position from the {src}', checks=warn)


def heading(c: Context) -> Tile:
    """The heading in use (T-301), whichever sensor it comes from."""
    m = c.missing('heading', 'Heading', 'nav.state', NAV_HINT)
    if m:
        return m
    n = c.fresh['nav.state']
    src = _source(n, 'hdg')
    if not _num(n.get('hdg')):
        why = _why_not(n.get('hdgs')) or 'no usable source'
        return Tile('heading', 'Heading', 'bad', 'LOST', 'no usable source', why, checks=[why])
    warn = [s['reason'] for s in n.get('hdgs') or [] if s['name'] == n.get('hdg_src') and s['quality'] < 2]
    if n.get('hdg_fallback'):
        warn.append(f'on the {src}, not the selected {SOURCE_NAMES.get(n.get("hdg_sel"), n.get("hdg_sel"))}')
    return Tile('heading', 'Heading', 'warn' if warn else 'ok', fmt(n['hdg'], 1, '°'), src + (', compass' if warn and 'compass' in warn[0] else ''),
                '; '.join(warn) or f'heading from the {src}, σ {fmt(n.get("hdg_sd"), 1, "°")}', checks=warn)


def imu(c: Context) -> Tile:
    m = c.missing('imu', 'IMU', 'imu.status', 'VN-200 driver not running (vn200.launch.py)')
    if m:
        return m
    s, th = c.fresh['imu.status'], c.th
    if s.get('link') not in (None, 2):
        return Tile('imu', 'IMU', 'bad', LINK_NAMES.get(s.get('link'), '?'), 'VN-200 link', 'VN-200 not streaming')
    checks, warn = [], []
    hz = s.get('imu_hz')
    if _num(hz) and hz < th['imu_min_hz']:
        checks.append(f'IMU at {hz:.0f} Hz (< {th["imu_min_hz"]:.0f})')
    for flag, text in (('imu_error', 'IMU error flag'), ('mag_pres_error', 'magnetometer/pressure error')):
        if s.get(flag):
            checks.append(text)
    g = s.get('gravity_deg')
    if _num(g) and g > th['gravity_warn_deg']:
        warn.append(f'gravity angle {g:.1f}° (frames or mounting?)')
    if s.get('gnss_error'):
        warn.append('VN-200 GNSS error flag (normal without a fix)')
    ins = INS_MODES.get(s.get('ins_mode', 0), '?')
    if checks:
        return Tile('imu', 'IMU', 'bad', ins, fmt(hz, 0, ' Hz'), '; '.join(checks), checks=checks)
    return Tile('imu', 'IMU', 'warn' if warn else 'ok', ins, f'{fmt(hz, 0, " Hz")}, {fmt(s.get("temp_c"), 0, " °C")}',
                '; '.join(warn) or 'attitude stream healthy', checks=warn)


def camera(c: Context) -> Tile:
    m = c.missing('camera', 'Camera', 'cam.status', 'camera monitor not running (oak.launch.py)')
    if m:
        return m
    s = c.fresh['cam.status']
    level = {0: 'ok', 1: 'warn', 2: 'bad'}.get(s.get('level'), 'bad')
    streams = s.get('streams') or []
    sub = ', '.join(f'{x.get("name")} {fmt(x.get("rate_hz"), 0)}' for x in streams) or s.get('message', '')
    value = {0: 'LIVE', 1: 'LIVE', 2: 'FAULT'}.get(s.get('level'), '?')
    link = s.get('link')
    if link in (0, 3):
        value = 'STARTING' if link == 0 else 'RESTARTING'
    return Tile('camera', 'Camera', level, value, sub, s.get('message', ''),
                checks=[s.get('message', '')] if level != 'ok' else [])


def time_sync(c: Context) -> Tile:
    m = c.missing('time', 'Clock', 'gnss.status', 'needs the UM982 driver (clock offset comes from it)')
    if m:
        return m
    s, th = c.fresh['gnss.status'], c.th
    off = s.get('host_minus_gnss_ms')
    if not s.get('time_fine'):
        return Tile('time', 'Clock', 'warn', 'NO GNSS TIME', 'receiver time not FINE',
                    'no GNSS time yet: stamps are host clock (needs a fix)', checks=['no GNSS time'])
    if not _num(off):
        return Tile('time', 'Clock', 'warn', '?', 'offset unknown', 'host-GNSS offset not measured yet')
    a = abs(off)
    lvl = 'ok' if a <= th['time_ok_ms'] else 'warn' if a <= th['time_warn_ms'] else 'bad'
    src = 'PPS' if a <= th['time_ok_ms'] else 'SHM' if a <= th['time_warn_ms'] else 'NOT DISCIPLINED'
    return Tile('time', 'Clock', lvl, f'{off:+.1f} ms', src,
                f'host minus GNSS {off:+.2f} ms; chrony with PPS keeps it under {th["time_ok_ms"]} ms (D-019)',
                checks=[] if lvl == 'ok' else [f'clock offset {off:+.1f} ms'])


def localization(c: Context) -> Tile:
    m = c.missing('loc', 'Localization', 'loc.health', NAV_HINT)
    if m:
        return m
    h = c.fresh['loc.health']
    state = h.get('state', '?')
    lvl = {'OK': 'ok', 'DEGRADED': 'warn'}.get(state, 'bad')
    return Tile('loc', 'Localization', lvl, state, h.get('detail', ''), h.get('detail', ''))


def gate(c: Context) -> Tile:
    m = c.missing('gate', 'Thrusters', 'control.gate', 'actuator gate not built yet (T-203)')
    if m:
        return m
    g = c.fresh['control.gate']
    if g.get('latched'):
        return Tile('gate', 'Thrusters', 'warn', 'LATCHED', 'RC takeover', g.get('reason') or 'latched after an RC takeover')
    if g.get('active'):
        return Tile('gate', 'Thrusters', 'info', 'AUTO', g.get('source', ''), 'actuator gate is sending overrides')
    return Tile('gate', 'Thrusters', 'info', 'NEUTRAL', g.get('reason', ''), g.get('reason') or 'gate sends neutral')


def mission(c: Context) -> Tile:
    m = c.fresh.get('mission')
    if m is None:
        if c.latest.get('mission') is None:
            return Tile('mission', 'Mission', 'off', 'idle', 'no executive', c.hints.get('mission', 'mission executive not running (T-701)'))
        return Tile('mission', 'Mission', 'stale', 'STALE', '', 'mission status silent')
    st = m.get('state', 'IDLE')
    lvl = {'RUNNING': 'ok', 'WAITING_RUN_START': 'warn', 'FAILED': 'bad', 'ABORTED': 'warn',
           'HOLDING': 'warn'}.get(st, 'info')
    el = m.get('elapsed_s')
    sub = (m.get('task') or '') + (f'  {int(el // 60)}:{int(el % 60):02d}' if _num(el) else '')
    return Tile('mission', 'Mission', lvl, {'WAITING_RUN_START': 'ARMED'}.get(st, st), sub.strip() or (m.get('mission') or ''),
                f'{m.get("mission") or ""}: {m.get("message") or st}')


def jetson(c: Context) -> Tile:
    m = c.missing('jetson', 'Jetson', 'sys', 'system monitor silent')
    if m:
        return m
    s, th = c.fresh['sys'], c.th
    t, disk = s.get('temp_c'), s.get('disk_free_gb')
    mem = s.get('mem_used_gb', 0) / s['mem_total_gb'] if _num(s.get('mem_total_gb')) and s['mem_total_gb'] > 0 else None
    bad, warn = [], []
    if _num(t) and t >= th['cpu_temp_bad_c']:
        bad.append(f'{t:.0f} °C')
    elif _num(t) and t >= th['cpu_temp_warn_c']:
        warn.append(f'{t:.0f} °C')
    if _num(disk) and disk < th['disk_bad_gb']:
        bad.append(f'disk {disk:.1f} GB free')
    elif _num(disk) and disk < th['disk_warn_gb']:
        warn.append(f'disk {disk:.0f} GB free')
    if mem is not None and mem > th['mem_warn_frac']:
        warn.append(f'memory {mem * 100:.0f} %')
    lvl = 'bad' if bad else 'warn' if warn else 'ok'
    return Tile('jetson', 'Jetson', lvl, fmt(s.get('cpu_percent'), 0, ' % CPU'),
                f'{fmt(t, 0, " °C")}, {fmt(disk, 0, " GB")} free', '; '.join(bad + warn) or 'load, heat and disk fine',
                checks=bad + warn)


def battery(c: Context) -> Tile:
    m = c.missing('battery', 'Battery', 'mav.battery', 'no battery telemetry (MAVROS, T-105)')
    if m:
        return m
    b, th = c.fresh['mav.battery'], c.th
    v = b.get('voltage')
    if not _num(v) or v <= 0:
        return Tile('battery', 'Battery', 'stale', 'no sensor', '', '0 V means no sensor, not a flat pack')
    lvl = 'bad' if v < th['batt_bad_v'] else 'warn' if v < th['batt_warn_v'] else 'ok'
    pct = b.get('percent')
    return Tile('battery', 'Battery', lvl, f'{v:.2f} V', fmt(pct, 0, ' %') if _num(pct) else fmt(b.get('current'), 1, ' A'),
                f'pack {v:.2f} V (warn below {th["batt_warn_v"]} V, GUESS thresholds)',
                checks=[] if lvl == 'ok' else [f'battery {v:.2f} V'])


def recorder(c: Context) -> Tile:
    """Bag recording, and camera video (core/video.py) on the same tile."""
    r = c.fresh.get('rec')
    v = c.fresh.get('video') or {}
    vid = v.get('state') in ('waiting', 'recording', 'finishing')
    vtext = ''
    if vid:
        el, total = v.get('elapsed_s') or 0, v.get('requested_s') or 0
        vtext = {'waiting': 'video starting', 'finishing': 'video finishing'}.get(
            v['state'], f'video {int(el // 60)}:{int(el % 60):02d} of {int(total // 60)}:{int(total % 60):02d}')
    if not r or not r.get('recording'):
        if vid:
            el = v.get('elapsed_s') or 0
            return Tile('rec', 'Recording', 'warn' if v.get('note') else 'ok', f'VID {int(el // 60)}:{int(el % 60):02d}',
                        f'{fmt(v.get("size_mb"), 0, " MB")}, {v.get("mode_text", "")}', vtext + (f'; {v["note"]}' if v.get('note') else ''))
        return Tile('rec', 'Recording', 'info', 'off', r.get('last', '') if r else '', 'no recording running')
    el = r.get('elapsed_s', 0)
    return Tile('rec', 'Recording', 'warn' if r.get('error') else 'ok', f'REC {int(el // 60)}:{int(el % 60):02d}',
                f'{fmt(r.get("size_mb"), 0, " MB")}, {"mission" if r.get("auto") else "manual"}' + (' + video' if vid else ''),
                (r.get('error') + '; ' if r.get('error') else '') + r.get('name', '') + (f'; {vtext}' if vid else ''))


RULES: Dict[str, Callable[[Context], Tile]] = {
    'autopilot': autopilot, 'estop': estop, 'gate': gate, 'gnss': gnss, 'heading': heading,
    'imu': imu, 'camera': camera, 'time': time_sync, 'loc': localization, 'mission': mission,
    'battery': battery, 'jetson': jetson, 'rec': recorder,
}
DEFAULT_ORDER = ('estop', 'autopilot', 'gate', 'gnss', 'heading', 'imu', 'camera', 'time', 'loc',
                 'mission', 'rec', 'battery', 'jetson')


def evaluate(ctx: Context, order=DEFAULT_ORDER) -> List[Tile]:
    out = []
    for tid in order:
        rule = RULES.get(tid)
        if rule is None:
            continue
        try:
            out.append(rule(ctx))
        except Exception as e:  # a rule must never take the console down
            out.append(Tile(tid, tid, 'bad', 'ERROR', '', f'verdict rule failed: {e!r}'))
    return out


def worst(tiles: List[Tile]) -> str:
    return max((t.level for t in tiles), key=lambda lv: RANK.get(lv, 0), default='ok')
