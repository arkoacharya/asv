"""The operator console application: glue between a Backend, the browsers and the rules.

ROS-free. Owns the telemetry store, the event hub, the authority (lease + run lock), the
audit log, the mission catalogue, parameter panels and profiles, the recorder and the
process manager. A 10 Hz loop turns telemetry into frames for the browsers; operations from
the browsers arrive in `handle_op`, are checked by Authority, executed against the Backend,
and logged.

Frames (Server-Sent Events, see hub.py):
  hello     once per connection: config, tile order, operation classes
  state     5 Hz: tiles, navigation numbers, mission, authority, recorder, system
  map       1 Hz: datum, boat, trail, tracks, detections, planned path
  course    on change: geofence and task hints of the selected/running mission's course
  series    5 Hz, per client: new plot points since that client's cursor
  nodes     1 Hz: ROS graph, processes, telemetry inputs
  diag      1 Hz: /diagnostics, newest status per name
  missions  on change: the catalogue
  hold      5 Hz: the console hold, guidance, controller, auto-hold, readiness, hold events (T-413)
  vehicle   5 Hz while a browser shows the Vehicle view: mapping editor, Pixhawk read, live
            sticks and outputs, spin tests and answers, files (T-414, core/vehicle.py)
  log/audit ring events
"""
import io
import json
import math
import os
import threading
import time
from collections import deque
from typing import Any, Callable, Dict, List, Optional, Tuple

import yaml

from . import missions as msn
from . import params as prm
from . import hold as hld
from . import vehicle as veh
from . import render, verdicts
from .authority import ABORT, LEASE, OPERATE, READ, SHORE, AuditLog, Authority
from .backend import Backend
from .hub import Hub
from .processes import ProcessManager, load_registry
from .recorder import Recorder, load_presets
from .system_info import SystemInfo
from .video import VideoRecorder
from .telemetry import Telemetry

VERSION = '1.0.0'
LOG_LEVELS = {10: 'DEBUG', 20: 'INFO', 30: 'WARN', 40: 'ERROR', 50: 'FATAL'}

DEFAULTS: Dict[str, Any] = {
    'title': 'ASV console',
    'boat_name': 'ASV',
    'host': '0.0.0.0',
    'port': 8090,
    'max_fps': 10.0,
    'jpeg_quality': 72,
    'lease_s': 10.0,
    'competition_mode': False,
    'data_dir': '~/asv_data/console',
    'bag_dir': '~/asv_data/bags',
    'bag_setup': '',
    'record_min_free_gb': 5.0,
    'video_dir': '~/asv_data/videos',
    'video_max_s': 1800.0,
    'video_min_free_gb': 2.0,
    'video_width': 1280,
    'video_fps': 15.0,
    'ffmpeg': 'ffmpeg',
    'mission_dirs': [],
    'tree_dirs': [],
    'course_dirs': [],
    'panels_file': '',
    'profiles_file': '',
    'processes_file': '',
    'record_presets_file': '',
    'protected_param_nodes': ['/control/actuator_gate', '/safety/supervisor', '/safety/collision_guard', '/safety/geofence'],
    'camera_node': '/oak',
    'thresholds': {},
    'max_age_s': {},
    'hints': {},
    'trail_points': 900,
    'depth_range_m': [0.5, 30.0],
    'hold_max_s': 900.0,           # a console hold ends after this at the latest (T-413)
    'features_file': '',           # asv_bringup/config/features.yaml: which features move the boat
    # Vehicle panel (T-414): mapping files, the autopilot link, spin-test limits (C-023)
    'vehicle_dir': '',             # '' = asv_common.vehicle.vehicle_dir() (~/asv_data/vehicle)
    'autopilot_url': 'auto',       # auto: MAVROS's tools endpoint, else the USB port if free
    'spin_default_pct': 10.0,      # GUESS: a slow, visible spin of a T200
    'spin_max_pct': 20.0,
    'spin_default_s': 2.0,
    'spin_max_s': 5.0,             # the Pixhawk ends a test by itself after this at the latest
}

# How long each telemetry key stays fresh (s); rates are the producers' nominal rates.
MAX_AGES = {'imu': 0.5, 'imu.status': 3.0, 'imu.mag': 1.0, 'gnss.fix': 1.5, 'gnss.heading': 1.5,
            'gnss.vel': 1.5, 'gnss.status': 3.0, 'cam.status': 3.0, 'mav.state': 3.0, 'mav.battery': 5.0,
            'mission': 3.0, 'detections': 1.0, 'tracks': 2.0, 'odom': 1.0, 'sys': 5.0, 'rec': 5.0, 'video': 2.0,
            'diag': 10.0, 'safety.estop': 2.0, 'control.gate': 2.0, 'loc.health': 3.0, 'plan.path': 5.0,
            'attitude': 0.5, 'guidance': 1.0, 'control': 1.0, 'control.cmd': 0.5, 'auto_hold': 2.0,
            'features': 3.0}
HOLD_EVENT_PREFIXES = ('hold.', 'auto_hold.', 'guidance.', 'heading_lock.', 'sim.', 'console_hold.')


def expand(path: str) -> str:
    return os.path.abspath(os.path.expanduser(path)) if path else path


def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _r(v, n=2):
    return round(v, n) if _num(v) else None


class Datum:
    """Map origin: the first good fix (or a datum the localization stack publishes, D-005).
    Local tangent plane as asv_common.geo, inlined so the core runs without the workspace."""
    A, F = 6378137.0, 1 / 298.257223563

    def __init__(self):
        self.lat = self.lon = None

    def set(self, lat: float, lon: float) -> None:
        self.lat, self.lon = lat, lon
        e2 = self.F * (2 - self.F)
        s = math.sin(math.radians(lat))
        n = self.A / math.sqrt(1 - e2 * s * s)
        self._m_per_deg_lat = math.radians(1) * self.A * (1 - e2) / (1 - e2 * s * s) ** 1.5
        self._m_per_deg_lon = math.radians(1) * n * math.cos(math.radians(lat))

    @property
    def ok(self) -> bool:
        return self.lat is not None

    def enu(self, lat: float, lon: float) -> Tuple[float, float]:
        return (lon - self.lon) * self._m_per_deg_lon, (lat - self.lat) * self._m_per_deg_lat

    def geo(self, e: float, n: float) -> Tuple[float, float]:
        return self.lat + n / self._m_per_deg_lat, self.lon + e / self._m_per_deg_lon


class App:

    def __init__(self, cfg: Dict[str, Any], backend: Backend, web_dir: str):
        self.cfg = dict(DEFAULTS, **{k: v for k, v in (cfg or {}).items() if v is not None})
        self.backend = backend
        self.web_dir = web_dir
        self.max_fps = float(self.cfg['max_fps'])
        self.telemetry = Telemetry(dict(MAX_AGES, **self.cfg['max_age_s']))
        self.hub = Hub()
        self.authority = Authority(float(self.cfg['lease_s']), bool(self.cfg['competition_mode']))
        data_dir = expand(self.cfg['data_dir'])
        self.data_dir = data_dir
        self.audit = AuditLog(os.path.join(data_dir, 'audit.jsonl'))
        self.catalogue = msn.Catalogue([expand(d) for d in self.cfg['mission_dirs']],
                                       [expand(d) for d in self.cfg['tree_dirs']],
                                       [expand(d) for d in self.cfg['course_dirs']],
                                       list(verdicts.RULES))
        self.panels, self.problems = prm.load_panels(expand(self.cfg['panels_file'])) if self.cfg['panels_file'] else ([], [])
        self._enable_deps = prm.enable_deps(self.panels)
        self.profiles = prm.ProfileStore(expand(self.cfg['profiles_file']), os.path.join(data_dir, 'profiles.local.yaml'))
        presets, p2 = load_presets(expand(self.cfg['record_presets_file'])) if self.cfg['record_presets_file'] else ({}, [])
        self.problems += p2
        self.recorder = Recorder(self.cfg['bag_dir'], presets, float(self.cfg['record_min_free_gb']),
                                 runner=getattr(backend, 'record_runner', None), setup=self.cfg['bag_setup'])
        self.video = VideoRecorder(self.cfg['video_dir'], self.cfg['ffmpeg'], float(self.cfg['video_min_free_gb']),
                                   float(self.cfg['video_max_s']), int(self.cfg['video_width']), float(self.cfg['video_fps']),
                                   log=lambda level, msg: self.log(level, 'video', msg))
        specs, self.proc_groups, devices, p3 = (load_registry(expand(self.cfg['processes_file']))
                                                if self.cfg['processes_file'] else ([], [], {}, []))
        self.problems += p3
        self.processes = ProcessManager(specs, os.path.join(data_dir, 'process_logs'), devices=devices,
                                        graph=self.backend.graph_nodes)
        self.sysinfo = SystemInfo(expand(self.cfg['bag_dir']) if os.path.isdir(expand(self.cfg['bag_dir'])) else '/')
        self.frames = render.FrameCache(self._render, 1.0 / max(0.5, self.max_fps))
        self.datum = Datum()
        self.trail: deque = deque(maxlen=int(self.cfg['trail_points']))
        self.ticks: Dict[str, Dict[str, bool]] = {}          # mission id -> checklist ticks
        self.baselines: Dict[str, Dict[str, Any]] = {}       # node -> name -> first-seen value
        self.run: Optional[Dict[str, Any]] = None            # the run this console started
        self.selected_mission = ''
        self._series_cursor: Dict[str, Dict[str, int]] = {}
        self._graph: List[str] = []
        self._last_mission_state = 'IDLE'
        self._course_key = None
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()
        self.hold = hld.ConsoleHold(backend.hold_port(), float(self.cfg['hold_max_s']),
                                    log=lambda level, msg: self.log(level, 'console_hold', msg))
        self.hold_events: deque = deque(maxlen=60)
        self.motion = (hld.motion_features(expand(self.cfg['features_file'])) if self.cfg['features_file']
                       else hld.DEFAULT_MOTION)
        try:
            self.vehicle = veh.VehicleSetup(lambda: backend.vehicle_port(str(self.cfg['autopilot_url'])),
                                            expand(self.cfg['vehicle_dir']) if self.cfg['vehicle_dir'] else '',
                                            log=lambda level, msg: self.log(level, 'vehicle', msg),
                                            spin_default_pct=float(self.cfg['spin_default_pct']),
                                            spin_max_pct=float(self.cfg['spin_max_pct']),
                                            spin_default_s=float(self.cfg['spin_default_s']),
                                            spin_max_s=float(self.cfg['spin_max_s']))
        except Exception as e:      # asv_common missing: the console runs, the panel says why not
            self.vehicle = None
            self.problems.append(f'Vehicle panel unavailable: {e}')
        self.ops: Dict[str, Tuple[str, Callable]] = self._op_table()
        if getattr(backend, 'simulated', False):
            self.ops['sim_fault'] = (OPERATE, self._op_sim_fault)
            self.ops['sim_rc'] = (OPERATE, self._op_sim_rc)
        for p in self.problems:
            self.log(30, 'console', p)

    # ======================================================================== lifecycle
    def start(self) -> None:
        self.backend.start(self)
        self._thread = threading.Thread(target=self._loop, name='console-loop', daemon=True)
        self._thread.start()
        self.log(20, 'console', f'console {VERSION} started ({self.backend.name})')

    def stop(self) -> None:
        self._stop.set()
        self.hold.shutdown()
        if self.vehicle:
            self.vehicle.shutdown()
        if self.recorder.recording:
            self.recorder.stop('console shutting down')
        self.video_shutdown()
        self.backend.stop()

    def video_shutdown(self, wait_s: float = 40.0) -> None:
        """Finish a running video before the console exits, so the file is complete."""
        if self.video.busy:
            self.video.stop('console shutting down')
            t = time.monotonic() + wait_s
            while self.video.busy and time.monotonic() < t:
                time.sleep(0.1)

    # ======================================================================== inputs
    def log(self, level: int, name: str, msg: str, stamp: Optional[float] = None) -> None:
        self.hub.append('log', {'t': stamp or time.time(), 'level': LOG_LEVELS.get(level, str(level)),
                                'lvl': int(level), 'name': name, 'msg': str(msg)[:2000]})

    def put(self, key: str, value: Any, stamp_ns: Optional[int] = None) -> None:
        self.telemetry.put(key, value, self.backend.now_ns(), stamp_ns)

    def event(self, source: str, kind: str, severity: int, message: str, task: str = '',
              stamp: Optional[float] = None) -> None:
        """A /system/events record (or the simulator's): the hold-related ones are kept for the
        Hold view; all go to the log."""
        rec = {'t': stamp or time.time(), 'source': source, 'kind': kind, 'severity': int(severity),
               'message': str(message)[:500], 'task': task}
        if kind.startswith(HOLD_EVENT_PREFIXES) or task.startswith(hld.HOLDER):
            self.hold_events.append(rec)
        self.log({0: 10, 1: 20, 2: 30, 3: 40}.get(int(severity), 20), source or 'event', f'[{kind}] {message}', rec['t'])

    def on_connect(self, cid: str) -> None:
        self._series_cursor.pop(cid, None)
        self.hub.send_to(cid, 'hello', self._hello())

    # ======================================================================== loop
    def _loop(self) -> None:
        n = 0
        period = 0.1
        next_t = time.monotonic()
        while not self._stop.is_set():
            try:
                self._tick(n)
            except Exception as e:  # the loop must survive any one bad frame
                self.log(40, 'console', f'loop error: {e!r}')
                time.sleep(0.5)
            n += 1
            next_t += period
            time.sleep(max(0.0, next_t - time.monotonic()))
            if time.monotonic() - next_t > 1.0:
                next_t = time.monotonic()

    def _tick(self, n: int) -> None:
        now = self.backend.now_ns()
        self.video.tick()
        if n % 2 == 0:
            self.put('video', self.video.status())
        if n % 10 == 0:
            self.put('sys', self.sysinfo.snapshot())
            self.put('rec', self.recorder.status())
            self._graph = self.backend.graph_nodes()
            self._forget_vanished_nodes()
            self.hub.publish('nodes', self._nodes_frame(now))
            self.hub.publish('diag', self._diag_frame(now))
            if self.catalogue.refresh() or n == 0:
                self.hub.publish('missions', self._missions_frame())
        self._update_datum(now)
        self._sample_series(now)
        self._mission_watch(now)
        self.hold.tick()
        if self.vehicle:
            vctx = self._vehicle_ctx(now)
            self.vehicle.tick(vctx)
        if n % 2 == 0:
            self.hub.publish('state', self._state_frame(now))
            self.hub.publish('hold', self._hold_frame(now))
            if self.vehicle and (self.vehicle.port is not None or time.monotonic() < self.vehicle.watch_until):
                self.hub.publish('vehicle', self.vehicle.frame(vctx))
            self._push_series()
        if n % 10 == 5:
            self.hub.publish('map', self._map_frame(now))
            self._publish_course()

    # ------------------------------------------------------------------------ frames
    def _hello(self) -> Dict[str, Any]:
        return {'version': VERSION, 'title': self.cfg['title'], 'boat': self.cfg['boat_name'],
                'backend': self.backend.info(), 'tiles': list(verdicts.DEFAULT_ORDER),
                'ops': {k: v[0] for k, v in self.ops.items()}, 'max_fps': self.max_fps,
                'lease_s': self.authority.lease_s, 'problems': self.problems,
                'camera_node': self.cfg['camera_node'], 'depth_range_m': self.cfg['depth_range_m'],
                'presets': {k: {'title': v['title'], 'note': v['note'], 'topics': v['topics'], 'all': v['all']}
                            for k, v in self.recorder.presets.items()}}

    def _ctx(self, now: int) -> verdicts.Context:
        keys = set(MAX_AGES) | set(self.telemetry.keys())
        fresh = {k: self.telemetry.fresh(k, now) for k in keys}
        latest = {k: self.telemetry.latest(k) for k in keys}
        ages = {k: self.telemetry.age_s(k, now) for k in keys}
        hints = dict(self.cfg['hints'])
        if not self.backend.mission_ready():
            hints.setdefault('mission', 'mission executive not running (T-701)')
        return verdicts.Context(fresh, latest, ages, self.cfg['thresholds'], hints)

    def tiles(self, now: Optional[int] = None) -> List[verdicts.Tile]:
        return verdicts.evaluate(self._ctx(self.backend.now_ns() if now is None else now))

    def _nav(self, now: int) -> Dict[str, Any]:
        T = self.telemetry
        fix, hd, vel = T.fresh('gnss.fix', now), T.fresh('gnss.heading', now), T.fresh('gnss.vel', now)
        st, imu, mag = T.fresh('gnss.status', now), T.fresh('imu', now), T.fresh('imu.mag', now)
        odom = T.fresh('odom', now)
        nav: Dict[str, Any] = {}
        if fix:
            nav.update(lat=fix.get('lat'), lon=fix.get('lon'), alt=_r(fix.get('alt')), fix_status=fix.get('status'),
                       sig_e=_r(fix.get('sig_e')), sig_n=_r(fix.get('sig_n')), sig_u=_r(fix.get('sig_u')))
            if self.datum.ok and _num(fix.get('lat')):
                e, n = self.datum.enu(fix['lat'], fix['lon'])
                nav.update(e=_r(e), n=_r(n))
        if st:
            nav.update(sats=st.get('sats_used'), tracked=st.get('sats_tracked'), ptype=st.get('position_type'),
                       ptype_name=verdicts.SOL_NAMES.get(st.get('position_type'), '?'), diff_age=_r(st.get('diff_age')),
                       clock_ms=_r(st.get('host_minus_gnss_ms'), 3), baseline_m=_r(st.get('baseline_m'), 3),
                       baseline_expected_m=_r(st.get('baseline_expected_m'), 3), pos_hz=_r(st.get('pos_hz'), 1),
                       hdg_hz=_r(st.get('hdg_hz'), 1))
        if hd:
            nav.update(hdg=_r(hd.get('heading_deg'), 2), hdg_valid=bool(hd.get('valid')), hdg_sd=_r(hd.get('sd_deg'), 2),
                       hdg_reason=hd.get('reason', ''), hdg_type=verdicts.SOL_NAMES.get(hd.get('sol_type'), '?'),
                       baseline_pitch=_r(hd.get('pitch_deg'), 2))
        if vel:
            nav.update(sog=_r(vel.get('speed'), 2), cog=_r(vel.get('course_deg'), 1), vu=_r(vel.get('vu'), 2))
        if imu:
            nav.update(roll=_r(imu.get('roll_deg')), pitch=_r(imu.get('pitch_deg')), yaw_vn=_r(imu.get('yaw_deg'), 1),
                       gz=_r(imu.get('gz'), 2), gx=_r(imu.get('gx'), 2), gy=_r(imu.get('gy'), 2),
                       ax=_r(imu.get('ax')), ay=_r(imu.get('ay')), az=_r(imu.get('az')))
        if mag:
            nav.update(mag_hdg=_r(mag.get('heading_deg'), 1), b_ut=_r(mag.get('b_ut'), 1))
        if odom:
            nav.update(odom_e=_r(odom.get('e')), odom_n=_r(odom.get('n')), odom_yaw=_r(odom.get('yaw_deg'), 1))
        return nav

    def _state_frame(self, now: int) -> Dict[str, Any]:
        tiles = self.tiles(now)
        T = self.telemetry
        cam = T.fresh('cam.status', now)
        mission = T.fresh('mission', now)
        return {'t': time.time(), 'tiles': [t.to_dict() for t in tiles], 'worst': verdicts.worst(tiles),
                'authority': self.authority.state(), 'nav': self._nav(now),
                'mission': mission, 'run': self.run, 'executive': self.backend.mission_ready(),
                'rec': T.fresh('rec', now), 'video': T.fresh('video', now), 'sys': T.fresh('sys', now), 'cam': cam,
                'mav': T.fresh('mav.state', now), 'battery': T.fresh('mav.battery', now),
                'gate': T.fresh('control.gate', now), 'clients': len(self.hub.client_ids()),
                'detections': (T.fresh('detections', now) or {}).get('items', [])[:40],
                'selected_mission': self.selected_mission}

    def _hold_frame(self, now: int) -> Dict[str, Any]:
        T = self.telemetry
        odom, feats, ctl = T.fresh('odom', now), T.fresh('features', now), T.fresh('control', now)
        mission = (T.fresh('mission', now) or {}).get('state', 'IDLE')
        push_ok, push_why = self.backend.push_ready()
        return {'t': time.time(), 'console': self.hold.status(), 'guidance': T.fresh('guidance', now),
                'control': ctl, 'cmd': T.fresh('control.cmd', now), 'auto': T.fresh('auto_hold', now),
                'odom': odom, 'profile': (feats or {}).get('profile', ''),
                'movers': hld.movers(feats, self.motion),
                'station': {n: (feats or {}).get('items', {}).get(n) for n in ('guidance', 'hold_fast', 'auto_hold')},
                'ready': hld.readiness(odom, feats, ctl, T.fresh('control.gate', now),
                                       self.authority.competition_mode, mission),
                'push': {'ok': push_ok, 'why': push_why}, 'events': list(self.hold_events)[-15:]}

    def _map_frame(self, now: int) -> Dict[str, Any]:
        T = self.telemetry
        tracks = []
        for t in (T.fresh('tracks', now) or {}).get('items', []):
            if 'e' not in t and self.datum.ok and _num(t.get('lat')):
                t = dict(t)
                t['e'], t['n'] = self.datum.enu(t['lat'], t['lon'])
            tracks.append({k: (_r(v) if isinstance(v, float) else v) for k, v in t.items()})
        nav = self._nav(now)
        return {'datum': {'lat': self.datum.lat, 'lon': self.datum.lon} if self.datum.ok else None,
                'boat': {'e': nav.get('e'), 'n': nav.get('n'), 'hdg': nav.get('hdg') if nav.get('hdg_valid') else nav.get('yaw_vn'),
                         'hdg_src': 'gnss' if nav.get('hdg_valid') else 'imu', 'sig': max(nav.get('sig_e') or 0, nav.get('sig_n') or 0),
                         'sog': nav.get('sog'), 'cog': nav.get('cog')} if 'e' in nav else None,
                'trail': [[round(e, 2), round(n, 2)] for e, n in list(self.trail)],
                'tracks': tracks, 'path': (T.fresh('plan.path', now) or {}).get('points', [])}

    def _nodes_frame(self, now: int) -> Dict[str, Any]:
        return {'graph': prm.visible_nodes(self._graph), 'processes': self.processes.status(self._graph),
                'groups': self.proc_groups, 'inputs': self.telemetry.summary(now), 'clients': self.hub.clients()}

    def _diag_frame(self, now: int) -> Dict[str, Any]:
        d = self.telemetry.latest('diag') or {}
        age = self.telemetry.age_s('diag', now)
        return {'age_s': _r(age, 1), 'items': sorted(d.values(), key=lambda x: (-x.get('level', 0), x.get('name', '')))}

    def _missions_frame(self) -> Dict[str, Any]:
        return {'items': [m.to_dict(brief=True) for m in self.catalogue.all()],
                'dirs': self.catalogue.mission_dirs}

    def _publish_course(self) -> None:
        mid = (self.run or {}).get('mission') or self.selected_mission
        m = self.catalogue.get(mid) if mid else None
        path = self.catalogue.course_path(m.course) if m and m.course else None
        key = (path, os.path.getmtime(path) if path else None)
        if key == self._course_key:
            return
        self._course_key = key
        course = load_course(path) if path else None
        if course and not self.datum.ok and course.get('datum'):
            self.datum.set(course['datum']['lat'], course['datum']['lon'])
        if course and self.datum.ok:
            course['geofence_enu'] = [list(map(lambda v: round(v, 2), self.datum.enu(p[0], p[1]))) for p in course.get('geofence', [])]
            for h in course.get('hints', {}).values():
                if _num(h.get('lat')):
                    h['e'], h['n'] = (round(v, 2) for v in self.datum.enu(h['lat'], h['lon']))
        self.hub.publish('course', {'course': course, 'mission': mid, 'file': os.path.basename(path) if path else None})

    # ------------------------------------------------------------------------ series
    def _sample_series(self, now: int) -> None:
        T = self.telemetry
        imu, hd, vel = T.fresh('imu', now), T.fresh('gnss.heading', now), T.fresh('gnss.vel', now)
        mag, st, sys_ = T.fresh('imu.mag', now), T.fresh('gnss.status', now), T.fresh('sys', now)
        if imu:
            T.record('attitude', now, {'roll': imu.get('roll_deg'), 'pitch': imu.get('pitch_deg')}, 0.1)
            T.record('yawrate', now, {'r': imu.get('gz')}, 0.1)
        heads = {}
        if hd and hd.get('valid'):
            heads['gnss'] = hd.get('heading_deg')
        if imu and _num(imu.get('yaw_deg')):
            heads['vn200'] = imu['yaw_deg']
        if mag and _num(mag.get('heading_deg')):
            heads['mag'] = mag['heading_deg']
        if heads:
            T.record('heading', now, heads, 0.2)
            if 'gnss' in heads and len(heads) > 1:
                wrap = lambda d: (d + 540.0) % 360.0 - 180.0  # noqa: E731
                T.record('heading_diff', now, {k: wrap(v - heads['gnss']) for k, v in heads.items() if k != 'gnss'}, 0.2)
        if vel:
            T.record('speed', now, {'sog': vel.get('speed')}, 0.2)
        if st:
            T.record('gnss', now, {'sats': st.get('sats_used'), 'tracked': st.get('sats_tracked')}, 1.0)
            T.record('sigma', now, {'h': max(st.get('lat_sd') or 0, st.get('lon_sd') or 0) or None, 'v': st.get('hgt_sd'),
                                    'hdg': st.get('heading_sd_deg')}, 1.0)
            if _num(st.get('host_minus_gnss_ms')):
                T.record('clock', now, {'offset_ms': st['host_minus_gnss_ms']}, 1.0)
        if sys_:
            T.record('sys', now, {'cpu': sys_.get('cpu_percent'), 'temp': sys_.get('temp_c'), 'gpu': sys_.get('gpu_percent')}, 1.0)
        rates = {'imu': T.hz('imu', now), 'gnss': T.hz('gnss.fix', now)}
        cam = T.fresh('cam.status', now)
        for s in (cam or {}).get('streams') or []:
            rates['cam_' + str(s.get('name'))] = s.get('rate_hz')
        T.record('rates', now, rates, 1.0)

    def _push_series(self) -> None:
        for cid in self.hub.client_ids():
            cur = self._series_cursor.setdefault(cid, {})
            out = {}
            for name, (seq, pts) in self.telemetry.series_since(cur).items():
                if not pts:
                    continue
                if not cur.get(name):
                    pts = pts[-900:]
                out[name] = [[round(t / 1e9, 2), v] for t, v in pts]
                cur[name] = seq
            if out:
                self.hub.send_ring_to(cid, 'series', {'series': out})
        for gone in set(self._series_cursor) - set(self.hub.client_ids()):
            self._series_cursor.pop(gone, None)

    # ------------------------------------------------------------------------ datum, trail
    def _update_datum(self, now: int) -> None:
        fix = self.telemetry.fresh('gnss.fix', now)
        if not fix or not _num(fix.get('lat')) or fix.get('status', -1) < 0:
            return
        if not self.datum.ok:
            sig = max(fix.get('sig_e') or 0, fix.get('sig_n') or 0)
            if sig > 10.0:
                return
            self.datum.set(fix['lat'], fix['lon'])
            self.log(20, 'console', f'map datum set at the first good fix {fix["lat"]:.7f}, {fix["lon"]:.7f}')
        e, n = self.datum.enu(fix['lat'], fix['lon'])
        if not self.trail or math.hypot(e - self.trail[-1][0], n - self.trail[-1][1]) > 0.3:
            self.trail.append((e, n))

    # ------------------------------------------------------------------------ mission watch
    def _mission_watch(self, now: int) -> None:
        m = self.telemetry.fresh('mission', now)
        gate = self.telemetry.fresh('control.gate', now)
        state = (m or {}).get('state', 'IDLE')
        running = state == 'RUNNING'
        why = f'mission {m.get("mission")} running' if running else ''
        if gate and gate.get('active') and not running:
            running, why = True, 'actuator gate sending overrides'
        self.authority.set_autonomous(running, why)
        prev, self._last_mission_state = self._last_mission_state, state
        if state == prev:
            return
        self.log(20, 'mission', f'{prev} -> {state}' + (f' ({m.get("message")})' if m and m.get('message') else ''))
        self.recorder.note({'mission_state': state, 'mission': (m or {}).get('mission')})
        run = self.run
        if state == 'RUNNING' and run and run.get('auto_record') and not self.recorder.recording:
            ok, msg = self.recorder.start(run['mission'], run.get('record_preset') or 'full', run['who'],
                                          auto=run['run_id'], meta={'run': run})
            self.log(20 if ok else 40, 'recorder', msg)
        if prev == 'RUNNING' and state != 'RUNNING':
            sess = self.recorder.session
            if sess and run and sess.get('auto') == run.get('run_id'):
                ok, msg = self.recorder.stop(f'mission {state}')
                self.log(20, 'recorder', msg)
            if run:
                run['ended'] = time.time()
                run['outcome'] = state

    # ======================================================================== images
    def image_lease(self, view: str) -> None:
        self.backend.image_lease('depth' if view in ('depth', 'blend') else 'colour')
        if view == 'blend':
            self.backend.image_lease('colour')

    def _render(self, view: str, width: int) -> bytes:
        now = self.backend.now_ns()
        c = self.backend.colour() if view != 'depth' else None
        d = self.backend.depth_mm() if view in ('depth', 'blend') else None
        dets = (self.telemetry.fresh('detections', now) or {}).get('items', []) if view == 'annotated' else []
        kind = 'depth' if view == 'depth' else 'colour'
        stale = self.backend.image_status(kind) or f'waiting for {kind} frames'
        img = render.compose(view, c.bgr if c else None, d.bgr if d else None, dets, width,
                             tuple(self.cfg['depth_range_m']), stale)
        return render.encode_jpeg(img, int(self.cfg['jpeg_quality']))

    def jpeg(self, view: str, width: int) -> Optional[Tuple[int, bytes]]:
        width = int(max(160, min(1920, width)) // 16 * 16)
        return self.frames.get(view, width)

    def depth(self, u: float, v: float) -> Dict[str, Any]:
        self.backend.image_lease('depth')
        d = self.backend.depth_mm()
        if d is None:
            return {'metres': None, 'stale': True}
        r = render.depth_at(d.bgr, u, v)
        r['age_ms'] = int((self.backend.now_ns() - d.stamp_ns) / 1e6)
        r['stale'] = False
        return r

    def download(self, what: str, args: Dict[str, str]) -> Optional[Tuple[str, bytes, str]]:
        if what == 'params':
            node = args.get('node', '')
            ok, msg, rows = self._rows(node)
            if not ok:
                return None
            text = prm.export_yaml(node, rows, only_changed=args.get('changed') == '1')
            return 'text/yaml', text.encode(), node.strip('/').replace('/', '_') + '_params.yaml'
        if what == 'audit':
            body = '\n'.join(json.dumps(r, default=str) for r in self.audit.recent(5000)).encode()
            return 'application/x-ndjson', body, 'console_audit.jsonl'
        return None

    # ======================================================================== operations
    def _op_table(self) -> Dict[str, Tuple[str, Callable]]:
        return {
            'hello': (READ, lambda a, c: (True, '', self._hello())),
            'lease_take': (LEASE, self._op_lease_take),
            'lease_renew': (LEASE, lambda a, c: self.authority.renew(c) + (None,)),
            'lease_release': (LEASE, lambda a, c: self.authority.release(c) + (None,)),
            'competition_mode': (OPERATE, self._op_competition),
            'nodes': (READ, lambda a, c: (True, '', {'graph': prm.visible_nodes(self.backend.graph_nodes())})),
            'params_list': (READ, self._op_params_list),
            'params_set': (OPERATE, self._op_params_set),
            'params_revert': (OPERATE, self._op_params_revert),
            'panels': (READ, self._op_panels),
            'profiles': (READ, lambda a, c: (True, '', {'items': self.profiles.listing(str(a.get('group', ''))),
                                                         'problems': self.profiles.problems})),
            'profile_apply': (OPERATE, self._op_profile_apply),
            'profile_save': (OPERATE, self._op_profile_save),
            'profile_delete': (OPERATE, self._op_profile_delete),
            'camera_restart': (OPERATE, self._op_camera_restart),
            'snapshot': (OPERATE, self._op_snapshot),
            'missions': (READ, lambda a, c: (True, '', self._missions_frame())),
            'mission_get': (READ, self._op_mission_get),
            'mission_select': (SHORE, self._op_mission_select),
            'checklist_tick': (SHORE, self._op_checklist_tick),
            'mission_start': (OPERATE, self._op_mission_start),
            'mission_abort': (ABORT, lambda a, c: self.backend.mission_abort() + (None,)),
            'mission_release': (OPERATE, lambda a, c: self.backend.mission_release() + (None,)),
            'record_start': (OPERATE, self._op_record_start),
            'record_stop': (OPERATE, lambda a, c: self.recorder.stop('stopped by the operator') + (None,)),
            'record_list': (READ, lambda a, c: (True, '', {'items': self.recorder.sessions(), 'dir': self.recorder.bag_dir})),
            'video_start': (OPERATE, self._op_video_start),
            'video_stop': (OPERATE, lambda a, c: self.video.stop('stopped by the operator') + (None,)),
            'video_list': (READ, lambda a, c: (True, '', {'items': self.video.videos(), 'dir': self.video.video_dir,
                                                         'ffmpeg': bool(self.video.ffmpeg), 'max_s': self.video.max_s})),
            'video_delete': (OPERATE, lambda a, c: self.video.delete(str(a.get('file', ''))) + (None,)),
            'process_start': (OPERATE, lambda a, c: self.processes.start(str(a.get('name', ''))) + (None,)),
            'process_stop': (OPERATE, lambda a, c: self.processes.stop(str(a.get('name', ''))) + (None,)),
            'note': (SHORE, self._op_note),
            'datum_reset': (SHORE, self._op_datum_reset),
            'audit': (READ, lambda a, c: (True, '', {'items': self.audit.recent(300)})),
            'hold_status': (READ, lambda a, c: (True, '', self._hold_frame(self.backend.now_ns()))),
            'hold_start': (OPERATE, self._op_hold_start),
            'hold_stop': (ABORT, lambda a, c: self.hold.stop('released by the operator') + (None,)),
            'auto_hold_set': (OPERATE, lambda a, c: self.backend.auto_hold_set(bool(a.get('on'))) + (None,)),
            'sim_push': (OPERATE, self._op_sim_push),
            # Vehicle panel (T-414, C-023): editing and files stay in the console (SHORE); Apply
            # and spins reach the Pixhawk (OPERATE); stopping a spin is abort class
            'vehicle_status': (READ, lambda a, c: self._veh(lambda v: (True, '', v.frame(self._vehicle_ctx())))),
            'vehicle_watch': (READ, self._op_vehicle_watch),
            'vehicle_saved': (READ, lambda a, c: self._veh(lambda v: (True, '', {'items': v.saved()}))),
            'vehicle_read': (SHORE, lambda a, c: self._veh(lambda v: v.read(self._vehicle_ctx()) + (None,))),
            'vehicle_apply': (OPERATE, lambda a, c: self._veh(
                lambda v: v.apply(self._vehicle_ctx(), a.get('power_off') is True) + (None,))),
            'vehicle_spin': (OPERATE, self._op_vehicle_spin),
            'vehicle_stop': (ABORT, lambda a, c: self._veh(lambda v: v.spin_stop() + (None,))),
            'vehicle_clear': (SHORE, lambda a, c: self._veh(lambda v: v.clear(a.get('on') is True) + (None,))),
            'vehicle_observe': (SHORE, lambda a, c: self._veh(
                lambda v: v.observe(str(a.get('seen', '')), str(a.get('push', 'unknown'))) + (None,))),
            'vehicle_use_fix': (SHORE, lambda a, c: self._veh(lambda v: v.use_fix() + (None,))),
            'vehicle_forget': (SHORE, lambda a, c: self._veh(lambda v: v.forget_answers() + (None,))),
            'vehicle_edit': (SHORE, lambda a, c: self._veh(lambda v: v.edit(str(a.get('path', '')), a.get('value')) + (None,))),
            'vehicle_take_pixhawk': (SHORE, lambda a, c: self._veh(lambda v: v.take_pixhawk() + (None,))),
            'vehicle_revert': (SHORE, lambda a, c: self._veh(lambda v: v.revert() + (None,))),
            'vehicle_reset': (SHORE, lambda a, c: self._veh(lambda v: v.reset() + (None,))),
            'vehicle_detect': (SHORE, lambda a, c: self._veh(
                lambda v: v.detect_cancel() + (None,) if a.get('cancel') else v.detect_start(str(a.get('function', ''))) + (None,))),
            'vehicle_save': (SHORE, lambda a, c: self._veh(lambda v: v.save(str(a.get('name', '')), a.get('overwrite') is True)
                                                           + (None,))),
            'vehicle_load': (SHORE, lambda a, c: self._veh(lambda v: v.load(str(a.get('name', ''))) + (None,))),
            'vehicle_delete': (SHORE, lambda a, c: self._veh(lambda v: v.delete(str(a.get('name', ''))) + (None,))),
        }

    def handle_op(self, op: str, args: Dict[str, Any], client: str, peer: str = '') -> Tuple[bool, str, Any]:
        entry = self.ops.get(op)
        if entry is None:
            return False, f'unknown operation {op!r}', None
        cls, fn = entry
        ok, why = self.authority.may(cls, client)
        who = self._who(client, peer, args)
        if not ok:
            self._audit(cls, who, op, args, False, why)
            return False, why, None
        try:
            ok, msg, data = fn(args, client)
        except Exception as e:  # an operation must never take the server down
            ok, msg, data = False, f'{op} failed: {e!r}', None
        self._audit(cls, who, op, args, ok, msg)
        return ok, msg, data

    def _who(self, client: str, peer: str, args: Dict[str, Any]) -> str:
        h = self.authority.holder()
        name = h.name if h and h.client == client else (args.get('name') if isinstance(args.get('name'), str) else '')
        return f'{name or "viewer"}@{peer or client[:8]}'

    def _audit(self, cls: str, who: str, op: str, args: Dict[str, Any], ok: bool, msg: str) -> None:
        if cls == READ or op == 'lease_renew' and ok:
            return
        rec = self.audit.write(who, op, args, ok, msg)
        self.hub.append('audit', rec)
        if cls in (OPERATE, ABORT) and ok:
            self.recorder.note({'op': op, 'args': rec['args'], 'who': who})

    # ------------------------------------------------------------------------ lease, modes
    def _op_lease_take(self, a, c):
        name = str(a.get('name') or 'operator')[:32]
        ok, msg = self.authority.take(c, name, bool(a.get('force')))
        return ok, msg, self.authority.state(c)

    def _op_competition(self, a, c):
        if a.get('on') and self.hold.active:
            return False, 'release the console hold first: in competition mode the console starts no hold', None
        busy = self.vehicle.busy() if self.vehicle else ''
        if a.get('on') and busy:
            return False, f'{busy} is running in the Vehicle view: wait for it to end', None
        ok, msg = self.authority.set_competition_mode(bool(a.get('on')))
        return ok, msg, self.authority.state(c)

    # ------------------------------------------------------------------------ parameters
    def _forget_vanished_nodes(self) -> None:
        live = set(self._graph)
        for node in list(self.baselines):
            if node not in live:
                del self.baselines[node]       # a restarted node is a new instance: new baseline

    def _rows(self, node: str) -> Tuple[bool, str, List[prm.ParamRow]]:
        if not node:
            return False, 'no node given', []
        ok, msg, rows = self.backend.param_list(node)
        if not ok:
            return ok, msg, rows
        base = self.baselines.setdefault(node, {})
        for r in rows:
            base.setdefault(r.name, r.value)
            r.baseline = base[r.name]
        return True, msg, rows

    def _op_params_list(self, a, c):
        node = str(a.get('node', ''))
        ok, msg, rows = self._rows(node)
        return ok, msg, {'node': node, 'rows': [r.to_dict() for r in rows],
                         'protected': node in self.cfg['protected_param_nodes']}

    def _set(self, node: str, values: Dict[str, Any], who: str = '') -> Tuple[bool, str, Any]:
        if node in self.cfg['protected_param_nodes']:
            return False, (f'{node} is a safety node: its parameters change in its config file on the boat, '
                           'never over Wi-Fi'), None
        ok, msg, rows = self._rows(node)
        if not ok:
            return False, msg, None
        by = {r.name: r for r in rows}
        typed, errors = {}, []
        for k, v in values.items():
            r = by.get(k)
            if r is None:
                errors.append(f'{k}: {node} has no such parameter')
                continue
            good, why, tv = prm.check(r, v)
            if good:
                typed[k] = tv
            else:
                errors.append(f'{k}: {why}')
        for k, why in prm.unbacked_switches(typed, by, self._enable_deps.get(node, {})).items():
            typed.pop(k)
            errors.append(f'{k}: {why}')
        results = self.backend.param_set(node, typed) if typed else []
        results += [{'name': e.split(':', 1)[0], 'ok': False, 'reason': e.split(':', 1)[1].strip()} for e in errors]
        done = [r['name'] for r in results if r['ok']]
        bad = [f'{r["name"]}: {r["reason"]}' for r in results if not r['ok']]
        later = [n for n in done if prm.is_init_only(n)]
        parts = []
        if done:
            parts.append(f'set {", ".join(done)} on {node}')
        if later:
            parts.append('i_ parameters take effect when the node restarts')
        if bad:
            parts.append('refused: ' + '; '.join(bad))
        return bool(done) and not bad, '; '.join(parts) or 'nothing to set', {'results': results}

    def _op_params_set(self, a, c):
        values = a.get('values')
        if not isinstance(values, dict) or not values:
            return False, 'no values', None
        return self._set(str(a.get('node', '')), values)

    def _op_params_revert(self, a, c):
        node = str(a.get('node', ''))
        base = self.baselines.get(node) or {}
        names = a.get('names') or list(base)
        ok, msg, rows = self._rows(node)
        if not ok:
            return False, msg, None
        changed = {r.name: base[r.name] for r in rows if r.name in names and r.name in base
                   and prm.jsonable(base[r.name]) != prm.jsonable(r.value) and not r.read_only}
        if not changed:
            return True, 'nothing differs from the values the console first saw', None
        return self._set(node, changed)

    def _op_panels(self, a, c):
        out = []
        graph = set(self.backend.graph_nodes())
        cache: Dict[str, Dict[str, prm.ParamRow]] = {}
        only = a.get('ids')
        for p in self.panels:
            if only and p.id not in only:
                continue
            if p.node not in graph:
                d = prm.resolve_panel(p, {})
                d['node_missing'] = True
                out.append(d)
                continue
            if p.node not in cache:
                ok, msg, rows = self._rows(p.node)
                cache[p.node] = {r.name: r for r in rows} if ok else {}
            d = prm.resolve_panel(p, cache[p.node])
            d['node_missing'] = False
            out.append(d)
        return True, '', {'panels': out}

    def _panel_for_group(self, group: str):
        return next((p for p in self.panels if p.profiles == group), None)

    def _op_profile_apply(self, a, c):
        group, name = str(a.get('group', '')), str(a.get('name', ''))
        p = self._panel_for_group(group)
        prof = self.profiles.get(group, name)
        if p is None or prof is None:
            return False, f'no profile {group}/{name}', None
        ok, msg, rows = self._rows(p.node)
        if not ok:
            return False, msg, None
        send, skipped = prm.apply_plan(prof['values'], {r.name: r for r in rows}, self._enable_deps.get(p.node, {}))
        if not send:
            return False, 'nothing applicable: ' + '; '.join(skipped), None
        ok, msg, data = self._set(p.node, send)
        if skipped:
            msg += '; skipped ' + '; '.join(skipped)
        return ok, f'profile {name}: {msg}', data

    def _op_profile_save(self, a, c):
        group, name = str(a.get('group', '')), str(a.get('name', ''))
        p = self._panel_for_group(group)
        if p is None:
            return False, f'no panel owns profile group {group!r}', None
        ok, msg, rows = self._rows(p.node)
        if not ok:
            return False, msg, None
        by = {r.name: r for r in rows}
        wanted = [next((cnd for cnd in it.candidates if cnd in by), None) for it in p.items]
        live = {n: by[n].value for n in wanted if n and not by[n].read_only and not n.split('.')[-1].startswith('r_auto_exp_region')}
        ok, msg = self.profiles.save(group, name, live, str(a.get('about', ''))[:200])
        return ok, msg, {'items': self.profiles.listing(group)}

    def _op_profile_delete(self, a, c):
        group, name = str(a.get('group', '')), str(a.get('name', ''))
        ok, msg = self.profiles.delete(group, name)
        return ok, msg, {'items': self.profiles.listing(group)}

    def _op_camera_restart(self, a, c):
        node = str(a.get('node') or self.cfg['camera_node'])
        if self.run and self._last_mission_state == 'RUNNING':
            return False, 'a mission is running: the camera would be dark for 10-20 s', None
        return self.backend.camera_restart(node) + (None,)

    def _op_snapshot(self, a, c):
        frame = self.backend.colour()
        if frame is None:
            return False, 'no colour frame to save', None
        d = os.path.join(self.data_dir, 'snapshots')
        os.makedirs(d, exist_ok=True)
        stem = render.snapshot_name(str(a.get('label') or 'frame')[:24].replace('/', '_'))
        with open(os.path.join(d, stem + '.jpg'), 'wb') as f:
            f.write(render.encode_jpeg(frame.bgr, 95))
        now = self.backend.now_ns()
        meta = {'stamp_ns': frame.stamp_ns, 'nav': self._nav(now),
                'detections': (self.telemetry.fresh('detections', now) or {}).get('items', [])}
        with io.open(os.path.join(d, stem + '.json'), 'w', encoding='utf-8') as f:
            json.dump(meta, f, default=str, indent=1)
        return True, f'saved {stem}.jpg ({frame.bgr.shape[1]}x{frame.bgr.shape[0]}) in {d}', {'file': stem + '.jpg'}

    # ------------------------------------------------------------------------ missions
    def _op_mission_get(self, a, c):
        m = self.catalogue.get(str(a.get('id', '')))
        if m is None:
            return False, f'no mission {a.get("id")!r}', None
        go, items = self.preflight(m)
        return True, '', {'mission': m.to_dict(), 'preflight': [it.__dict__ for it in items], 'go': go,
                          'ticks': self.ticks.get(m.id, {})}

    def preflight(self, m: msn.Mission):
        tiles = {t.id: t.to_dict() for t in self.tiles()}
        extra = []
        if self.run and self._last_mission_state in ('RUNNING', 'WAITING_RUN_START'):
            extra.append(msn.PreflightItem('idle', 'No other run active', 'fail', f'{self.run["run_id"]} is {self._last_mission_state}'))
        free = self.recorder.free_gb()
        if m.record.get('auto') and free is not None and free < self.recorder.min_free_gb:
            extra.append(msn.PreflightItem('disk', 'Disk space for the recording', 'fail', f'{free:.1f} GB free'))
        return msn.preflight(m, tiles, self.ticks.get(m.id, {}), self.backend.mission_ready(), extra)

    def _op_mission_select(self, a, c):
        mid = str(a.get('id', ''))
        if mid and self.catalogue.get(mid) is None:
            return False, f'no mission {mid!r}', None
        self.selected_mission = mid
        self._course_key = None
        return True, f'selected {mid}' if mid else 'no mission selected', None

    def _op_checklist_tick(self, a, c):
        mid, key = str(a.get('mission', '')), str(a.get('key', ''))
        m = self.catalogue.get(mid)
        if m is None or not key.startswith('check') or not key[5:].isdigit() or int(key[5:]) >= len(m.checklist):
            return False, 'no such checklist item', None
        self.ticks.setdefault(mid, {})[key] = bool(a.get('value'))
        return True, f'{"ticked" if a.get("value") else "unticked"}: {m.checklist[int(key[5:])]}', self.ticks[mid]

    # ------------------------------------------------------------------------ hold (T-413, C-022)
    def _op_hold_start(self, a, c):
        """Hold the boat where it is now. Refused in competition mode (the mission decides), while a
        mission runs, and while another task moves the boat; auto-hold steps aside by itself."""
        if self.authority.competition_mode:
            return False, 'competition mode: the console starts no hold (handbook 5.3; the mission decides)', None
        busy = self.vehicle.busy() if self.vehicle else ''
        if busy:
            return False, f'{busy} is running in the Vehicle view: wait for it to end', None
        now = self.backend.now_ns()
        state = (self.telemetry.fresh('mission', now) or {}).get('state', 'IDLE')
        if state in ('RUNNING', 'WAITING_RUN_START'):
            return False, f'a mission is {state.lower().replace("_", " ")}: abort it before holding from the console', None
        others = hld.movers(self.telemetry.fresh('features', now), self.motion)
        if others:
            return False, f'{", ".join(others)} is moving the boat: stop it first (the console never fights a task)', None
        req, why = hld.HoldRequest.parse(a, self.hold.max_s)
        if req is None:
            return False, why, None
        return self.hold.start(req) + (self.hold.status(),)

    # ------------------------------------------------------------------------ vehicle panel
    def _veh(self, fn):
        if self.vehicle is None:
            return False, 'the Vehicle panel is unavailable on this console (asv_common not found)', None
        return fn(self.vehicle)

    def _vehicle_ctx(self, now: Optional[int] = None) -> Dict[str, Any]:
        now = self.backend.now_ns() if now is None else now
        T = self.telemetry
        gate = T.fresh('control.gate', now) or {}
        return {'autonomous': self.authority.autonomous, 'why': self.authority.autonomous_why,
                'competition': self.authority.competition_mode, 'holding': self.hold.active,
                'movers': hld.movers(T.fresh('features', now), self.motion),
                'mission_state': (T.fresh('mission', now) or {}).get('state', 'IDLE'),
                # ENGAGING counts too: the gate is then waiting for the boat to be armed (T-203), and a
                # spin test arms it
                'gate_active': bool(gate.get('active')) or gate.get('state') in ('ENGAGING', 'ENGAGED'),
                'gate_state': gate.get('state', '')}

    def _op_vehicle_watch(self, a, c):
        if self.vehicle is None:
            return False, 'the Vehicle panel is unavailable on this console (asv_common not found)', None
        if self.authority.run_lock:
            return False, 'RUN LOCK: no link to the Pixhawk from the console during a run', None
        ctx = self._vehicle_ctx()
        ok, why = self.vehicle.watch(ctx)
        return True, '' if ok else why, self.vehicle.frame(ctx)

    def _op_vehicle_spin(self, a, c):
        try:
            pct = float(a.get('pct', self.cfg['spin_default_pct']))
            secs = float(a.get('seconds', self.cfg['spin_default_s']))
        except (TypeError, ValueError):
            return False, 'pct and seconds must be numbers', None
        return self._veh(lambda v: v.spin_start(self._vehicle_ctx(), str(a.get('corner', '')), pct, secs) + (None,))

    def _op_sim_rc(self, a, c):
        try:
            return self.backend.sim_rc(int(a.get('channel')), int(a.get('pwm'))) + (None,)
        except (TypeError, ValueError):
            return False, 'channel and pwm must be whole numbers', None

    def _op_sim_push(self, a, c):
        ok, why = self.backend.push_ready()
        if not ok:
            return False, why, None
        try:
            force, seconds = float(a.get('force_n', 40.0)), float(a.get('seconds', 2.0))
            toward = a.get('toward_deg')                   # compass direction the push moves the boat to
            moment = float(a.get('moment_nm', 0.0))
        except (TypeError, ValueError):
            return False, 'force_n, seconds, toward_deg and moment_nm must be numbers', None
        if not (0.0 <= force <= 400.0 and 0.2 <= seconds <= 30.0 and abs(moment) <= 100.0):
            return False, 'push: force 0-400 N, 0.2-30 s, moment up to 100 N m', None
        fx = fy = 0.0
        if toward is not None and force > 0:
            yaw = math.radians(90.0 - float(toward))       # compass -> ENU
            fx, fy = force * math.cos(yaw), force * math.sin(yaw)
        ok, msg = self.backend.push(fx, fy, moment, seconds)
        return ok, msg, None

    def _op_mission_start(self, a, c):
        if self.hold.active:
            return False, 'the console is holding the boat: release the hold first', None
        busy = self.vehicle.busy() if self.vehicle else ''
        if busy:
            return False, f'{busy} is running in the Vehicle view: wait for it to end', None
        m = self.catalogue.get(str(a.get('mission', '')))
        if m is None:
            return False, f'no mission {a.get("mission")!r}', None
        values, errors = msn.resolve_overrides(m, a.get('overrides') or {})
        if errors:
            return False, 'parameters refused: ' + '; '.join(errors), None
        go, items = self.preflight(m)
        failing = [f'{it.label}: {it.detail or it.state}' for it in items if it.state not in ('pass', 'warn')]
        force = str(a.get('force_reason', '')).strip()
        hard = [it for it in items if it.state == 'fail' and it.id in ('manifest', 'executive', 'idle', 'disk')]
        if hard:
            return False, 'cannot start: ' + '; '.join(f'{it.label}: {it.detail}' for it in hard), None
        if not go:
            if self.authority.competition_mode:
                return False, 'preflight not passed (no override in competition mode): ' + '; '.join(failing), None
            if len(force) < 8:
                return False, 'preflight not passed: ' + '; '.join(failing) + '. Give a reason (8+ characters) to start anyway.', None
        run_id = msn.make_run_id(m.id)
        g = msn.goal(m, values, run_id, self.catalogue.tree_path(m.tree), self.catalogue.course_path(m.course),
                     bool(a.get('wait_for_run_start', m.kind == 'competition')))
        ok, msg = self.backend.mission_start(g)
        if not ok:
            return False, msg, None
        h = self.authority.holder()
        self.run = {'run_id': run_id, 'mission': m.id, 'title': m.title, 'params': values, 'started': time.time(),
                    'who': h.name if h else '?', 'forced': force if not go else '', 'auto_record': bool(m.record.get('auto')),
                    'record_preset': m.record.get('preset', 'full'), 'budget_s': m.budget_s,
                    'overrides': {k: v for k, v in values.items() if m.param(k) and m.param(k).default != v}}
        self.selected_mission = m.id
        self._course_key = None
        self.ticks.pop(m.id, None)          # a checklist is good for one run
        try:
            os.makedirs(os.path.join(self.data_dir, 'runs'), exist_ok=True)
            with io.open(os.path.join(self.data_dir, 'runs', run_id + '.json'), 'w', encoding='utf-8') as f:
                json.dump({'goal': g, 'run': self.run, 'preflight': [it.__dict__ for it in items]}, f, indent=1, default=str)
        except OSError as e:
            self.log(30, 'console', f'run file not written: {e}')
        return True, f'{msg} (run {run_id})' + (f'; preflight overridden: {force}' if not go else ''), {'run_id': run_id}

    # ------------------------------------------------------------------------ misc
    def _op_record_start(self, a, c):
        h = self.authority.holder()
        return self.recorder.start(str(a.get('label', ''))[:40], str(a.get('preset', 'full')), h.name if h else '?') + (None,)

    def _op_video_start(self, a, c):
        h = self.authority.holder()
        meta: Dict[str, Any] = {'run': (self.run or {}).get('run_id'), 'mission': (self.run or {}).get('mission')}
        ok, _, rows = self.backend.param_list(self.cfg['camera_node'], timeout=2.0)
        if ok:   # the camera settings the video was shot with (training contract, like a dataset profile)
            meta['camera'] = {r.name: r.value for r in rows if r.name.startswith('rgb.')}
        w, f = a.get('width'), a.get('fps')
        return self.video.start(self.backend, a.get('duration_s', 60), str(a.get('label', ''))[:40], h.name if h else '?',
                                str(a.get('mode', 'auto')), int(w) if w else None, float(f) if f else None, meta) + (None,)

    def _op_note(self, a, c):
        text = str(a.get('text', '')).strip()[:500]
        if not text:
            return False, 'empty note', None
        h = self.authority.holder()
        self.log(20, 'operator', f'{h.name if h else "?"}: {text}')
        self.recorder.note({'note': text})
        return True, 'noted', None

    def _op_sim_fault(self, a, c):
        name = str(a.get('name', ''))
        if name not in ('gnss_heading', 'clock', 'camera', 'imu', 'estop'):
            return False, f'no simulated fault {name!r}', None
        self.backend.fault(name, bool(a.get('on')))
        return True, f'simulated fault {name} {"on" if a.get("on") else "off"}', dict(self.backend.faults)

    def _op_datum_reset(self, a, c):
        self.datum = Datum()
        self.trail.clear()
        self._course_key = None
        return True, 'map datum cleared: the next good fix becomes the origin', None


def load_course(path: str) -> Optional[Dict[str, Any]]:
    try:
        with io.open(path, encoding='utf-8') as f:
            raw = yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return None
    c = raw.get('course') or {}
    return {'name': c.get('name', os.path.basename(path)), 'note': c.get('note', ''),
            'datum': c.get('datum'), 'geofence': [list(p) for p in c.get('geofence') or []],
            'hints': {str(k): dict(v) for k, v in (c.get('hints') or {}).items() if isinstance(v, dict)},
            'marks': [dict(m) for m in c.get('marks') or [] if isinstance(m, dict)]}
