"""A simulated boat for the console: no ROS, no hardware. For laptops, demos and tests.

It is a Backend (backend.py) that speaks in exactly the telemetry layouts the ROS converters
produce (ros/convert.py), so every console view, verdict and rule runs against it unchanged.
What it models, and how little:

  * kinematics: the boat follows the waypoints of each task at the mission's cruise speed,
    turns at a bounded rate, and rocks in waves (roll/pitch sinusoids plus noise)
  * sensors: UM982 fix/heading/Doppler with noise and the C-005 validity rule, VN-200
    attitude/rates/magnetometer, camera status, MAVROS state and battery, diagnostics
  * camera: a pinhole rendering (fx from the OAK-D LR's 80 deg HFOV) of sky, water, and the
    course's buoys and dock from the boat's pose and attitude; detections are the projected
    boxes with range noise and a confidence that falls with distance; a depth image from the
    water plane and the buoys. The camera's runtime parameters act on the picture (manual
    exposure, ISO, white balance), so the camera panel can be tried for real
  * parameter servers: nodes declared with the same names, types, ranges and read-only flags
    as the real drivers (vn200_node, um982_node, depthai_ros_driver_v3 per oak.yaml), plus the
    planned control and perception nodes with the starting values of C-008
  * a mission executive: RunMission goals, WAITING_RUN_START, task by task, abort
  * hold and push (T-413, sim_hold.py): the boat's own guidance, controller and boat model,
    when their ROS-free cores import; auto-hold with the real policy (off at start)

Fault injection (for practising the operator's side): `fault(name, on)` with names
'gnss_heading', 'camera', 'imu', 'clock', 'estop'.
"""
import math
import os
import random
import subprocess
import sys
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np
import yaml

from .backend import Backend, Frame
from .params import ParamRow, check
from .sim_hold import SimDynamics, SimHoldPort

R_EARTH = 6378137.0
CAM_W, CAM_H = 1280, 800
HFOV_DEG = 80.1
CAM_HEIGHT = 0.6
CAM_TILT_DEG = 4.0               # pitched down
FX = (CAM_W / 2) / math.tan(math.radians(HFOV_DEG / 2))


def P(name, type_, value, desc='', lo=None, hi=None, step=None, ro=False):
    return ParamRow(name=name, type=type_, value=value, read_only=ro, lo=lo, hi=hi, step=step, description=desc)


def sim_nodes() -> Dict[str, Dict[str, ParamRow]]:
    """Parameter servers of the simulated boat, named and typed as the real nodes."""
    oak = [
        P('driver.i_usb_speed', 'string', 'SUPER_PLUS', 'USB speed requested', ro=True),
        P('driver.i_device_id', 'string', '', 'Pin one camera', ro=True),
        P('pipeline_gen.i_pipeline_type', 'string', 'RGBD', 'Pipeline', ro=True),
        P('rgb.i_width', 'integer', 1920, 'Colour width (init)', 640, 1920),
        P('rgb.i_height', 'integer', 1200, 'Colour height (init)', 400, 1200),
        P('rgb.i_fps', 'double', 30.0, 'Colour frame rate (init: restart the camera)', 1.0, 60.0),
        P('rgb.i_low_bandwidth_bitrate', 'integer', 20000, 'H.265 bitrate kbit/s (init)', 1000, 60000),
        P('rgb.r_set_man_exposure', 'bool', False, 'Use r_exposure and r_iso instead of auto-exposure'),
        P('rgb.r_exposure', 'integer', 1000, 'Manual exposure, us', 1, 33000),
        P('rgb.r_iso', 'integer', 800, 'Manual ISO', 100, 1600),
        P('rgb.r_set_auto_exposure_limit', 'bool', True, 'Cap the auto-exposure time'),
        P('rgb.r_auto_exposure_limit', 'integer', 3000, 'Auto-exposure cap, us', 1, 33000),
        P('rgb.r_set_man_whitebalance', 'bool', False, 'Use r_whitebalance instead of auto white balance'),
        # no rgb.r_whitebalance (nor r_focus): depthai_ros_driver_v3 declares them only when
        # their switch is true at start, and oak.yaml starts with auto white balance (Jetson,
        # 2026-11-30). The simulator lacks them for the same reason the camera does.
        P('rgb.r_set_sharpness', 'bool', False, 'Use r_sharpness'),
        P('rgb.r_sharpness', 'integer', 1, 'Sharpness', 0, 4),
        P('rgb.r_set_luma_denoise', 'bool', False, 'Use r_luma_denoise'),
        P('rgb.r_luma_denoise', 'integer', 1, 'Luma denoise', 0, 4),
        P('rgb.r_set_chroma_denoise', 'bool', False, 'Use r_chroma_denoise'),
        P('rgb.r_chroma_denoise', 'integer', 1, 'Chroma denoise', 0, 4),
        P('rgb.r_set_auto_exp_region', 'bool', True, 'Meter a region (horizon_ae keeps it on the water)'),
        P('rgb.r_auto_exp_region_start_x', 'integer', 0, 'AE region x, sensor px', 0, 1919),
        P('rgb.r_auto_exp_region_start_y', 'integer', 380, 'AE region y, sensor px', 0, 1199),
        P('rgb.r_auto_exp_region_width', 'integer', 1920, 'AE region width', 1, 1920),
        P('rgb.r_auto_exp_region_height', 'integer', 500, 'AE region height', 1, 1200),
        P('stereo.i_fps', 'double', 10.0, 'Stereo frame rate (init; C-012)', 1.0, 30.0),
        P('stereo.i_subpixel', 'bool', True, 'Subpixel disparity (init)'),
        P('stereo.i_lr_check', 'bool', True, 'Left-right check (init)'),
        P('stereo.i_extended_disp', 'bool', False, 'Extended disparity: min depth ~0.6 m (init)'),
        P('stereo.i_threshold_filter_max_range', 'integer', 30000, 'Depth cut-off, mm (init)', 1000, 60000),
        P('stereo.r_confidence_threshold', 'integer', 15, 'Stereo confidence threshold', 0, 255),
        P('stereo.r_edge_threshold', 'integer', 10, 'Edge threshold', 0, 255),
    ]
    vn = [
        P('port', 'string', '/dev/asv/vn200', 'Serial device (udev symlink)', ro=True),
        P('baud', 'integer', 921600, 'Baud rate', ro=True),
        P('async_port', 'integer', 0, '0 = detect the port the cable is on', ro=True),
        P('rate_divisors.fast', 'integer', 4, '800 Hz / N for attitude+IMU', ro=True),
        P('outputs.magnetometer', 'bool', True, 'Publish /vn200/mag', ro=True),
        P('ins.scenario', 'integer', 2, '0 AHRS, 1 INS with baro, 2 INS without baro', ro=True),
        P('trust_yaw', 'bool', False, 'D-004: yaw logged, not fused', ro=True),
        P('stale_timeout_s', 'double', 0.25, 'No data for this long = stale', ro=True),
    ]
    um = [
        P('port', 'string', '/dev/asv/um982', 'Serial device', ro=True),
        P('baud', 'integer', 115200, 'Baud rate', ro=True),
        P('rates.position_hz', 'double', 10.0, 'BESTNAVB rate', ro=True),
        P('rates.heading_hz', 'double', 10.0, 'UNIHEADINGB rate', ro=True),
        P('baseline_m', 'double', 1.0, 'Tape-measured baseline (GUESS until T-103 step 4)', ro=True),
        P('baseline_tolerance_m', 'double', 0.05, 'Heading valid only within this of the baseline', ro=True),
        P('max_heading_stddev_deg', 'double', 1.0, 'Heading with a larger sigma is not valid', ro=True),
        P('disciplined_threshold_ms', 'double', 20.0, 'Host clock disciplined below this', ro=True),
    ]
    ae = [
        P('enabled', 'bool', True, 'Keep the AE region on the water band'),
        P('elev_top_deg', 'double', 3.0, 'Band top above the horizon', -10.0, 20.0),
        P('elev_bottom_deg', 'double', -14.0, 'Band bottom below the horizon', -45.0, 0.0),
        P('window_s', 'double', 3.0, 'Union over a wave cycle', 0.5, 10.0),
        P('deadband_px', 'integer', 24, 'Ignore smaller changes', 0, 200),
    ]
    det = [
        P('conf_threshold', 'double', 0.25, 'Detections below this are dropped (R4: low threshold, tracker confirms)', 0.05, 0.95),
        P('nms_iou', 'double', 0.5, 'Non-maximum suppression IoU', 0.1, 0.9),
        P('horizon_tiles', 'integer', 3, 'Tiles across the horizon band (D-010)', 1, 6),
        P('band_top_deg', 'double', 4.0, 'Tiled band above the horizon', 0.0, 20.0),
        P('band_bottom_deg', 'double', -12.0, 'Tiled band below the horizon', -40.0, 0.0),
        P('engine', 'string', 'yolo_rb27_fp16.engine', 'TensorRT engine file', ro=True),
    ]
    dp = [
        P('kp_pos', 'double', 0.7, 'Position gain, 1/s (C-008, GUESS model)', 0.0, 3.0, 0.05),
        P('kv', 'double', 1.8, 'Velocity gain', 0.0, 6.0, 0.05),
        P('kpsi', 'double', 1.5, 'Heading gain', 0.0, 6.0, 0.05),
        P('kr', 'double', 4.0, 'Yaw-rate gain', 0.0, 10.0, 0.1),
        P('dob_wc', 'double', 0.8, 'Disturbance observer bandwidth, rad/s', 0.0, 5.0, 0.05),
        P('wf_sig_lf', 'double', 0.4, 'Wave filter LF sigma (SMOOTH preset)', 0.05, 2.0, 0.05),
        P('wave_filter', 'string', 'SMOOTH', 'SMOOTH or STIFF (bypass)'),
        P('max_speed_mps', 'double', 1.5, 'Speed cap', 0.1, 3.0, 0.1),
        P('weathervane', 'bool', False, 'Turn the bow into the disturbance when holding (C-008: off)'),
    ]
    trk = [
        P('gate_sigma', 'double', 3.0, 'Mahalanobis gate', 1.0, 6.0),
        P('confirm_hits', 'integer', 4, 'Detections before a track is confirmed (R4)', 1, 20),
        P('drop_misses_in_view', 'integer', 15, 'Misses in view before a track is dropped', 1, 100),
        P('frame', 'string', 'odom', 'Tracker frame (Q-013: odom)', ro=True),
    ]
    gate = [
        P('override_rate_hz', 'double', 50.0, 'RC override rate (D-002)', 10.0, 100.0),
        P('stale_command_s', 'double', 0.2, 'Neutral after this', 0.05, 1.0),
    ]
    mk = lambda rows: {r.name: r for r in rows}  # noqa: E731
    return {'/oak': mk(oak), '/vn200/vn200': mk(vn), '/um982/um982': mk(um), '/oak_horizon_ae': mk(ae),
            '/detector': mk(det), '/control/dp_controller': mk(dp), '/tracker': mk(trk), '/control/actuator_gate': mk(gate)}


class Mark:
    __slots__ = ('e', 'n', 'cls', 'colour', 'r', 'h', 'top', 'task', 'shape')

    def __init__(self, e, n, cls, colour, r=0.15, h=0.4, top=None, task='', shape='cyl'):
        self.e, self.n, self.cls, self.colour, self.r, self.h, self.top, self.task, self.shape = e, n, cls, colour, r, h, top, task, shape


COLOURS = {'red': (40, 30, 205), 'green': (60, 150, 30), 'black': (25, 25, 25), 'yellow': (20, 200, 235),
           'white': (225, 225, 225), 'beige': (150, 185, 205), 'blue': (180, 90, 30), 'grey': (120, 120, 120)}
SIZES = {'surmark': (0.23, 1.0), 'a0': (0.10, 0.20), 'a2': (0.18, 0.30), 'indicator': (0.23, 0.30),
         'mark': (0.23, 0.45), 'dock': (0.25, 0.35), 'vessel': (0.5, 0.5)}


class SimBackend(Backend):
    name = 'simulator'
    simulated = True

    def __init__(self, course_file: Optional[str] = None, seed: int = 7, realtime: float = 1.0):
        self.rng = random.Random(seed)
        self.nrng = np.random.default_rng(seed)
        self.realtime = realtime
        self.app = None
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self.t0 = time.time()
        self.course = self._load_course(course_file)
        self.lat0, self.lon0 = self.course['datum']
        self.marks: List[Mark] = self.course['marks']
        self.paths: Dict[str, List[Tuple[float, float]]] = self.course['paths']
        # boat state (ENU metres, yaw ENU rad)
        s = self.course['start']
        self.e, self.n, self.yaw = s[0], s[1], math.radians(s[2])
        self.u = self.v = self.r = 0.0
        self.roll = self.pitch = 0.0
        self.battery_v = 16.4
        self.nodes = sim_nodes()
        self.faults: Dict[str, bool] = {}
        self.cam_down_until = 0.0
        self.seq = 0
        self._frame: Optional[Frame] = None
        self._depth: Optional[Frame] = None
        self._frame_t = 0.0
        self._lease = {'colour': 0.0, 'depth': 0.0}
        self.mission: Dict[str, Any] = {'state': 'IDLE'}
        self._mission_plan: List[Dict[str, Any]] = []
        self.tracks: Dict[int, Dict[str, Any]] = {}
        self._next_track = 1
        self.diag: Dict[str, Dict[str, Any]] = {}
        self.estop = False
        self.dyn = SimDynamics(self)
        self._hold_port = SimHoldPort(self.dyn)

    # ------------------------------------------------------------------ course
    def _load_course(self, path: Optional[str]) -> Dict[str, Any]:
        raw = {}
        if path and os.path.exists(path):
            with open(path, encoding='utf-8') as f:
                raw = (yaml.safe_load(f) or {}).get('course') or {}
        datum = raw.get('datum') or {'lat': 27.37310, 'lon': -82.44850}
        marks = []
        for m in raw.get('marks') or []:
            kind = m.get('kind', 'a0')
            r, h = SIZES.get(kind, (0.15, 0.3))
            marks.append(Mark(float(m['e']), float(m['n']), m.get('cls', kind), m.get('colour', 'red'), r, h,
                              m.get('top'), m.get('task', ''), 'box' if kind in ('dock',) else 'cyl'))
        paths = {str(k): [tuple(map(float, p)) for p in v] for k, v in (raw.get('sim_paths') or {}).items()}
        start = raw.get('sim_start') or [0.0, -8.0, 90.0]
        return {'datum': (datum['lat'], datum['lon']), 'marks': marks, 'paths': paths, 'start': start}

    def geo(self, e, n):
        lat = self.lat0 + math.degrees(n / R_EARTH)
        lon = self.lon0 + math.degrees(e / (R_EARTH * math.cos(math.radians(self.lat0))))
        return lat, lon

    # ------------------------------------------------------------------ Backend
    def now_ns(self) -> int:
        return time.time_ns()

    def start(self, app) -> None:
        self.app = app
        threading.Thread(target=self._run, name='sim', daemon=True).start()
        app.log(20, 'sim', 'simulated boat started: no hardware, no ROS')

    def stop(self) -> None:
        self._stop.set()

    def graph_nodes(self) -> List[str]:
        nodes = list(self.nodes) + ['/oak_monitor', '/attitude_tf', '/robot_state_publisher', '/console']
        if self.cam_down_until > time.time():
            nodes = [n for n in nodes if n != '/oak']
        return sorted(nodes)

    def param_list(self, node, timeout=3.0):
        with self._lock:
            rows = self.nodes.get(node)
            if rows is None:
                return False, f'{node} is not running', []
            return True, '', [ParamRow(**{k: getattr(r, k) for k in ('name', 'type', 'value', 'read_only', 'lo', 'hi',
                                                                     'step', 'description')}) for r in rows.values()]

    def param_set(self, node, values, timeout=3.0):
        out = []
        with self._lock:
            rows = self.nodes.get(node)
            for k, v in values.items():
                r = (rows or {}).get(k)
                if r is None:
                    out.append({'name': k, 'ok': False, 'reason': 'parameter not declared'})
                    continue
                ok, why, typed = check(r, v)
                if ok:
                    r.value = typed
                out.append({'name': k, 'ok': ok, 'reason': why})
        if self.app:
            done = [f'{x["name"]}={values[x["name"]]}' for x in out if x['ok']]
            if done:
                self.app.log(20, node.lstrip('/'), 'parameter change: ' + ', '.join(done))
        return out

    def pv(self, node, name, default=None):
        r = self.nodes.get(node, {}).get(name)
        return r.value if r else default

    def colour(self) -> Optional[Frame]:
        self._lease['colour'] = time.time()
        return self._frame if time.time() > self.cam_down_until else None

    def depth_mm(self) -> Optional[Frame]:
        self._lease['depth'] = time.time()
        return self._depth if time.time() > self.cam_down_until else None

    def image_lease(self, kind):
        self._lease[kind] = time.time()

    def camera_restart(self, node, timeout=30.0):
        self.cam_down_until = time.time() + 6.0
        self.app.log(30, 'oak', 'camera stopping (stop_camera), pipeline rebuild with the new i_ parameters')
        return True, 'camera restarting: ~6 s without frames (sim; the real OAK takes 10-20 s)'

    def mission_ready(self) -> bool:
        return True

    def mission_start(self, goal):
        with self._lock:
            if self.mission.get('state') in ('RUNNING', 'WAITING_RUN_START'):
                return False, 'a mission is already active'
            plan = []
            for t in goal['tasks']:
                path = self.paths.get(t['id']) or self.paths.get(t.get('skill', '')) or []
                plan.append({'id': t['id'], 'name': t['name'], 'tier': t['tier'], 'skill': t.get('skill', ''),
                             'path': list(path), 'state': 'PENDING', 'detail': ''})
            self._mission_plan = plan
            self.mission = {'state': 'WAITING_RUN_START' if goal.get('wait_for_run_start') else 'RUNNING',
                            'mission': goal['mission'], 'run_id': goal['run_id'], 'task': '', 'node': '',
                            'elapsed_s': 0.0, 'budget_s': goal.get('budget_s', 0), 'message': '',
                            'params': goal.get('params', {}), 'started': time.time(), 'tasks': []}
        self.app.log(20, 'mission_executive', f'goal accepted: {goal["mission"]} ({goal["run_id"]})')
        return True, 'goal accepted' + (' (waiting for RunStart)' if goal.get('wait_for_run_start') else '')

    def mission_release(self):
        with self._lock:
            if self.mission.get('state') != 'WAITING_RUN_START':
                return False, 'no mission is waiting for RunStart'
            self.mission['state'] = 'RUNNING'
            self.mission['started'] = time.time()
        return True, 'released without RoboCommand (bench)'

    def mission_abort(self):
        with self._lock:
            if self.mission.get('state') not in ('RUNNING', 'WAITING_RUN_START'):
                return False, 'no mission to abort'
            self.mission['state'] = 'ABORTED'
            self.mission['message'] = 'aborted by the operator: holding position'
            for t in self._mission_plan:
                if t['state'] == 'RUNNING':
                    t['state'] = 'ABORTED'
        self.app.log(30, 'mission_executive', 'abort: SafeHold')
        return True, 'abort sent: the boat holds position'

    # ------------------------------------------------------------------ hold (T-413)
    def hold_port(self):
        return self._hold_port

    def auto_hold_set(self, on: bool):
        return self.dyn.auto_set(on)

    def push_ready(self):
        ok, why = self.dyn.available()
        if ok and self.dyn.mission_running():
            return False, 'a mission is running: the simulator moves the boat kinematically during missions'
        return ok, why

    def push(self, fx, fy, mz, seconds):
        try:
            self.dyn.push(fx, fy, mz, seconds)
        except Exception as e:  # noqa: BLE001  HoldRefused, or the cores missing
            return False, str(e)
        return True, f'pushing {math.hypot(fx, fy):.0f} N' + (f', {mz:.0f} N m' if mz else '') + f' for {seconds:.0f} s'

    def fault(self, name: str, on: bool) -> None:
        self.faults[name] = on
        if name == 'estop':
            self.estop = on

    @property
    def record_runner(self):
        def run(cmd):
            out = cmd[cmd.index('-o') + 1]
            script = ('import os,signal,sys,time\n'
                      'o=sys.argv[1];os.makedirs(o,exist_ok=True)\n'
                      'signal.signal(signal.SIGINT,lambda *a:sys.exit(0))\n'
                      'f=open(os.path.join(o,"sim_0.mcap"),"ab")\n'
                      'print("[sim] recording to",o,flush=True)\n'
                      'while True:\n f.write(os.urandom(200000));f.flush();time.sleep(1)\n')
            return subprocess.Popen([sys.executable, '-c', script, out], stdout=subprocess.PIPE,
                                    stderr=subprocess.STDOUT, text=True, start_new_session=True)
        return run

    # ------------------------------------------------------------------ simulation loop
    def _run(self):
        dt = 0.02
        k = 0
        last = time.time()
        while not self._stop.is_set():
            now = time.time()
            step = min(0.1, now - last) * self.realtime
            last = now
            self._step(step, now)
            if k % 1 == 0:
                self._pub_fast(now)
            if k % 5 == 0:
                self._pub_10hz(now)
                self.dyn.publish(self.app.put)
                self._render_if_leased(now)
            if k % 10 == 0:
                self.dyn.auto_tick()
            if k % 25 == 0:
                self._pub_2hz(now)
            if k % 50 == 0:
                self._pub_1hz(now)
            k += 1
            time.sleep(max(0.0, dt - (time.time() - now)))

    def _target(self):
        m = self.mission
        if m.get('state') != 'RUNNING':
            return None, None
        for t in self._mission_plan:
            if t['state'] in ('PENDING', 'RUNNING'):
                if t['state'] == 'PENDING':
                    t['state'] = 'RUNNING'
                    t['t0'] = time.time()
                    t['i'] = 0
                    if t['skill'] == 'StationKeep':
                        t['path'] = [(self.e, self.n)]
                    elif t['skill'] == 'SquarePath' and not t['path']:
                        e0, n0 = self.e, self.n
                        t['path'] = [(e0 + 10, n0), (e0 + 10, n0 + 10), (e0, n0 + 10), (e0, n0)]
                    self.app.log(20, 'mission_executive', f'task {t["id"]} ({t["name"]}) started')
                return t, None
        return None, None

    def _step(self, dt, now):
        with self._lock:
            m = self.mission
            if m.get('state') == 'RUNNING':
                m['elapsed_s'] = now - m['started']
            task, _ = self._target()
            speed_cmd = float((m.get('params') or {}).get('cruise_speed_mps', 1.0) or 1.0)
            goal = None
            if task is not None:
                m['task'] = task['name']
                path = task['path']
                if task['skill'] == 'StationKeep':
                    goal = path[0]
                    if now - task['t0'] > float((m.get('params') or {}).get('hold_s', 30)):
                        self._finish(task, 'held')
                elif task['i'] < len(path):
                    goal = path[task['i']]
                    m['node'] = f'{task["skill"] or "NavigateTo"} wp {task["i"] + 1}/{len(path)}'
                    if math.hypot(goal[0] - self.e, goal[1] - self.n) < 1.2:
                        task['i'] += 1
                else:
                    self._finish(task, 'done')
                if self.faults.get('estop'):
                    goal = None
            elif m.get('state') == 'RUNNING':
                m['state'] = 'SUCCEEDED'
                m['task'] = ''
                m['message'] = 'all tasks done'
                self.app.log(20, 'mission_executive', f'mission {m["mission"]} SUCCEEDED in {m["elapsed_s"]:.0f} s')
            m['tasks'] = [{k: t[k] for k in ('id', 'name', 'tier', 'state', 'detail')} for t in self._mission_plan]
        if goal is not None and self.dyn.loop is not None:
            self.dyn.drop('a mission took over the simulated boat')
        elif self.dyn.step(dt):          # hold / push: the real cores move the boat (sim_hold.py)
            self._waves(now, dt)
            return
        # guidance + crude dynamics in the body frame
        if goal is not None and not self.estop:
            de, dn = goal[0] - self.e, goal[1] - self.n
            dist = math.hypot(de, dn)
            want_yaw = math.atan2(dn, de) if dist > 0.8 else self.yaw
            dyaw = (want_yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi
            r_cmd = max(-0.5, min(0.5, 1.5 * dyaw))
            u_cmd = min(speed_cmd, 0.6 * dist) * max(0.0, math.cos(dyaw))
        else:
            r_cmd, u_cmd = 0.0, 0.0
        self.r += (r_cmd - self.r) * min(1.0, dt * 2.0)
        self.u += (u_cmd - self.u) * min(1.0, dt * 0.8)
        self.yaw = (self.yaw + self.r * dt + math.pi) % (2 * math.pi) - math.pi
        drift_e, drift_n = 0.05 * math.sin(now / 37.0), 0.04 * math.cos(now / 29.0)
        self.e += (self.u * math.cos(self.yaw) + drift_e) * dt
        self.n += (self.u * math.sin(self.yaw) + drift_n) * dt
        self._waves(now, dt)

    def _waves(self, now, dt):
        t = now - self.t0
        self.roll = 4.0 * math.sin(2 * math.pi * t / 3.1) + 1.5 * math.sin(2 * math.pi * t / 5.3 + 1) + self.nrng.normal(0, 0.15)
        self.pitch = 2.2 * math.sin(2 * math.pi * t / 4.3 + 0.5) + self.nrng.normal(0, 0.1)
        self.battery_v = max(13.0, self.battery_v - dt * (0.0004 + 0.002 * abs(self.u)))

    def _finish(self, task, detail):
        task['state'] = 'SUCCEEDED'
        task['detail'] = detail
        self.app.log(20, 'mission_executive', f'task {task["id"]} SUCCEEDED ({detail})')

    # ------------------------------------------------------------------ telemetry
    def _compass(self):
        return (90.0 - math.degrees(self.yaw)) % 360.0

    def _pub_fast(self, now):
        if self.faults.get('imu'):
            return
        put = self.app.put
        put('imu', {'roll_deg': self.roll, 'pitch_deg': self.pitch, 'yaw_deg': (self._compass() + 2.5) % 360,
                    'gx': self.nrng.normal(0, 0.3), 'gy': self.nrng.normal(0, 0.3), 'gz': math.degrees(self.r) + self.nrng.normal(0, 0.2),
                    'ax': self.nrng.normal(0, 0.15), 'ay': self.nrng.normal(0, 0.15), 'az': 9.81 + self.nrng.normal(0, 0.05)})

    def _pub_10hz(self, now):
        put = self.app.put
        sig = 0.8
        lat, lon = self.geo(self.e + self.nrng.normal(0, sig * 0.4), self.n + self.nrng.normal(0, sig * 0.4))
        put('gnss.fix', {'lat': lat, 'lon': lon, 'alt': -24.5 + self.nrng.normal(0, 0.3), 'status': 0,
                         'sig_e': sig, 'sig_n': sig * 1.1, 'sig_u': 1.8})
        valid = not self.faults.get('gnss_heading')
        put('gnss.heading', {'heading_deg': (self._compass() + self.nrng.normal(0, 0.12)) % 360,
                             'yaw_enu': self.yaw, 'pitch_deg': self.pitch * 0.1, 'sd_deg': 0.14 if valid else 4.0,
                             'baseline_m': 1.003 if valid else 0.93, 'valid': valid,
                             'reason': '' if valid else 'solution NARROW_FLOAT, not NARROW_INT', 'sol_type': 50 if valid else 34,
                             'sats': 22})
        ve, vn = self.u * math.cos(self.yaw), self.u * math.sin(self.yaw)
        why = 'dual-antenna heading' if valid else 'solution NARROW_FLOAT, not NARROW_INT'
        put('nav.state', {
            'level': 0 if valid else 1, 'message': 'position UM982, heading UM982' if valid else
            f'heading on the VN-200, not the selected UM982 ({why})', 'lat': lat, 'lon': lon, 'sig': sig * 1.1,
            'hdg': (self._compass() + (0.0 if valid else 2.5)) % 360, 'hdg_sd': 0.14 if valid else 0.6, 'sog': math.hypot(ve, vn),
            'cog': (90 - math.degrees(math.atan2(vn, ve))) % 360, 'pos_src': 'um982', 'pos_sel': 'um982',
            'hdg_src': 'um982' if valid else 'vn200', 'hdg_sel': 'um982', 'pos_fallback': False, 'hdg_fallback': not valid,
            'pos_diff': 0.7, 'hdg_diff': 2.5 if valid else None,
            'pos': [{'name': 'vn200', 'quality': 2, 'reason': 'fix, sigma 1.6 m'}, {'name': 'um982', 'quality': 2, 'reason': 'fix, sigma 0.9 m'}],
            'hdgs': [{'name': 'vn200', 'quality': 2, 'reason': 'INS tracking, yaw sigma 0.6 deg'},
                     {'name': 'um982', 'quality': 2 if valid else 0, 'reason': why}]})
        put('gnss.vel', {'ve': ve, 'vn': vn, 'vu': 0.0, 'speed': math.hypot(ve, vn) + abs(self.nrng.normal(0, 0.02)),
                         'course_deg': (90 - math.degrees(math.atan2(vn, ve))) % 360})
        b = 44.0
        put('imu.mag', {'bx': b * math.cos(self.yaw), 'by': b * math.sin(self.yaw), 'bz': -30.0, 'b_ut': 53.2 + self.nrng.normal(0, 0.4),
                        'heading_deg': (self._compass() + 6.0 * math.sin(now / 7) + self.nrng.normal(0, 1.0)) % 360})
        dets = self._detections()
        put('detections', {'items': dets})
        self._update_tracks(dets)

    def _pub_2hz(self, now):
        put = self.app.put
        heading_ok = not self.faults.get('gnss_heading')
        clock = 35.0 if self.faults.get('clock') else 0.18 + self.nrng.normal(0, 0.05)
        put('gnss.status', {'link': 2, 'position_status': 0, 'position_type': 16, 'velocity_type': 8,
                            'sats_tracked': 31, 'sats_used': 23, 'lat_sd': 0.8, 'lon_sd': 0.88, 'hgt_sd': 1.8,
                            'diff_age': 0.0, 'heading_valid': heading_ok, 'heading_type': 50 if heading_ok else 34,
                            'baseline_m': 1.003 if heading_ok else 0.93, 'baseline_expected_m': 1.0,
                            'heading_sd_deg': 0.14, 'heading_invalid_reason': '' if heading_ok else 'solution NARROW_FLOAT, not NARROW_INT',
                            'pos_hz': 10.0, 'hdg_hz': 10.0, 'time_fine': True, 'host_minus_gnss_ms': clock,
                            'stamps_at_epoch': True, 'time_feed_ok': True, 'crc_errors': 0, 'reconnects': 0,
                            'model': 'UM982 (sim)', 'firmware': 'R4.10Build25623'})
        if not self.faults.get('imu'):
            put('imu.status', {'link': 2, 'ins_mode': 2, 'imu_hz': 200.0, 'gravity_deg': 0.12, 'temp_c': 37.5,
                               'crc_errors': 0, 'reconnects': 0, 'gnss_fix': 3, 'gnss_sats': 17, 'yaw_sd': 0.6,
                               'clock_ppm': -9.4, 'host_minus_gnss_ms': clock, 'imu_error': False,
                               'mag_pres_error': False, 'gnss_error': False})
        with self._lock:
            mission = dict(self.mission)
        if mission.get('state') != 'IDLE':
            put('mission', mission)
        down = time.time() < self.cam_down_until or self.faults.get('camera')
        rgb_rate = 0.0 if down else float(self.pv('/oak', 'rgb.i_fps', 30.0))
        put('cam.status', {'level': 2 if down else 0, 'link': 3 if down else 1, 'restarts': 0, 'outages': 0,
                           'message': 'restarting' if down else 'streaming: rgb 30 Hz, stereo 10 Hz',
                           'chip_c': 48.0 + 3 * math.sin(now / 60), 'streams': [
                               {'name': 'rgb', 'rate_hz': rgb_rate, 'expected_hz': 30.0, 'age_p50_ms': 41.0, 'age_p95_ms': 55.0},
                               {'name': 'stereo', 'rate_hz': 0.0 if down else 9.9, 'expected_hz': 10.0, 'age_p50_ms': 234.0,
                                'age_p95_ms': 260.0}]})
        holding = self.dyn.goal is not None          # a hold drives the thrusters like a mission does
        armed = mission.get('state') == 'RUNNING' or holding
        put('mav.state', {'connected': True, 'armed': armed, 'mode': 'MANUAL', 'guided': False})
        put('mav.battery', {'voltage': self.battery_v, 'current': 4.0 + 18.0 * abs(self.u), 'percent': None})
        put('safety.estop', {'engaged': self.estop, 'source': 'wireless' if self.estop else ''})
        put('control.gate', {'active': armed and not self.estop, 'latched': False, 'reason': '' if armed else 'no autonomy',
                             'source': ('dp_controller (' + self.dyn.goal['holder'] + ')') if holding else
                             ('dp_controller' if armed else '')})
        put('tracks', {'items': list(self.tracks.values())})
        put('loc.health', {'state': 'OK' if heading_ok else 'DEGRADED', 'detail': 'position and heading (sim)'})

    def _pub_1hz(self, now):
        cam_ok = time.time() > self.cam_down_until and not self.faults.get('camera')
        items = {
            'vn200: link': (0, 'streaming 200 Hz, 0 CRC errors'),
            'um982: heading': (0 if not self.faults.get('gnss_heading') else 2,
                               'NARROW_INT, baseline 1.003 m' if not self.faults.get('gnss_heading') else 'NARROW_FLOAT'),
            'um982: time': (0 if not self.faults.get('clock') else 1, 'PPS locked' if not self.faults.get('clock') else 'SHM only, 35 ms'),
            'oak: sys_logger': (0 if cam_ok else 2, 'chip 48 C, css 31 %' if cam_ok else 'device not responding'),
            'oak_monitor: streams': (0 if cam_ok else 2, 'rgb 30.0 Hz, stereo 9.9 Hz' if cam_ok else 'stale'),
            'attitude_tf': (0, 'publishing base_footprint -> base_link'),
        }
        self.app.put('diag', {k: {'name': k, 'level': lv, 'message': msg, 't': now, 'values': {}} for k, (lv, msg) in items.items()})
        if self.rng.random() < 0.04:
            self.app.log(20, 'oak_horizon_ae', f'AE region rows {380 + self.rng.randint(-40, 40)}-{880 + self.rng.randint(-40, 40)}')

    # ------------------------------------------------------------------ camera model
    def _rot_level_from_cam(self):
        """R mapping camera optical vectors into the yaw-aligned level frame (x fwd, y left, z up)."""
        tilt = math.radians(CAM_TILT_DEG)
        # optical (x right, y down, z fwd) -> body FLU
        o2b = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        ct, st = math.cos(tilt), math.sin(tilt)
        mount = np.array([[ct, 0, st], [0, 1, 0], [-st, 0, ct]], float)      # pitched down
        ph, th = math.radians(self.roll), math.radians(self.pitch)
        rx = np.array([[1, 0, 0], [0, math.cos(ph), -math.sin(ph)], [0, math.sin(ph), math.cos(ph)]])
        ry = np.array([[math.cos(th), 0, math.sin(th)], [0, 1, 0], [-math.sin(th), 0, math.cos(th)]])
        return ry @ rx @ mount @ o2b

    def _project(self, R_lc, pts_level):
        """level-frame points (N,3) relative to the camera -> pixel (N,2) and optical depth (N,)."""
        cam = pts_level @ R_lc            # = (R_lc^T p) row-wise
        z = cam[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            u = CAM_W / 2 + FX * cam[:, 0] / z
            v = CAM_H / 2 + FX * cam[:, 1] / z
        return np.stack([u, v], 1), z

    def _visible_marks(self, R_lc):
        out = []
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for mk in self.marks:
            de, dn = mk.e - self.e, mk.n - self.n
            fwd, left = de * c + dn * s, -de * s + dn * c
            if fwd < 0.8 or math.hypot(fwd, left) > 60:
                continue
            pts = np.array([[fwd, left, -CAM_HEIGHT], [fwd, left, mk.h - CAM_HEIGHT]])
            px, z = self._project(R_lc, pts)
            if np.any(z <= 0.5):
                continue
            w = FX * 2 * mk.r / z[0]
            x0 = px[0, 0] - w / 2
            if x0 > CAM_W or x0 + w < 0:
                continue
            out.append((mk, px, z[0], w, math.hypot(fwd, left), math.degrees(math.atan2(left, fwd))))
        out.sort(key=lambda x: -x[2])
        return out

    def _render_if_leased(self, now):
        if now - max(self._lease.values()) > 3.0 or now < self.cam_down_until or self.faults.get('camera'):
            return
        if now - self._frame_t < 0.095:
            return
        self._frame_t = now
        R = self._rot_level_from_cam()
        self.seq += 1
        stamp = self.now_ns()
        self._frame = Frame(self.seq, stamp, self._render_colour(R))
        if now - self._lease['depth'] < 3.0:
            self._depth = Frame(self.seq, stamp, self._render_depth(R))

    def _horizon(self, R):
        dirs = []
        for b in (-70, 70):
            dirs.append([1000 * math.cos(math.radians(b)), 1000 * math.sin(math.radians(b)), -CAM_HEIGHT])
        px, _ = self._project(R, np.array(dirs))
        (u0, v0), (u1, v1) = px
        k = (v1 - v0) / (u1 - u0)
        return v0 + k * (0 - u0), v0 + k * (CAM_W - u0)

    def _render_colour(self, R) -> np.ndarray:
        img = np.empty((CAM_H, CAM_W, 3), np.float32)
        yl, yr = self._horizon(R)
        rows = np.arange(CAM_H, dtype=np.float32)[:, None]
        cols = np.arange(CAM_W, dtype=np.float32)[None, :]
        hz = yl + (yr - yl) * cols / CAM_W
        sky = (rows < hz)
        dist = np.abs(rows - hz) / CAM_H
        # sky: pale near the horizon, deeper blue above; water: grey-green, darker near the boat
        img[..., 0] = np.where(sky, 0.92 - 0.25 * dist, 0.42 - 0.18 * dist)
        img[..., 1] = np.where(sky, 0.84 - 0.30 * dist, 0.40 - 0.16 * dist)
        img[..., 2] = np.where(sky, 0.74 - 0.40 * dist, 0.30 - 0.12 * dist)
        img = (img * 255).astype(np.uint8)
        # far shore
        yl_i, yr_i = int(yl), int(yr)
        shore = np.array([[0, yl_i], [CAM_W, yr_i], [CAM_W, yr_i - 14], [CAM_W * 0.6, (yl_i + yr_i) / 2 - 22],
                          [CAM_W * 0.25, yl_i - 10], [0, yl_i - 16]], np.int32)
        cv2.fillPoly(img, [shore], (70, 95, 75))
        # waves: short dark streaks below the horizon
        for i in range(70):
            x = self.rng.random() * CAM_W
            y0 = yl + (yr - yl) * x / CAM_W
            y = y0 + (self.rng.random() ** 2) * (CAM_H - y0)
            ln = 4 + 30 * (y - y0) / CAM_H
            cv2.line(img, (int(x), int(y)), (int(x + ln), int(y)), (90, 95, 80), 1)
        for mk, px, z, w, rng_m, brg in self._visible_marks(R):
            col = COLOURS.get(mk.colour, (200, 200, 200))
            (ub, vb), (ut, vt) = px
            x0, x1 = int(ub - w / 2), int(ub + w / 2 + 1)
            if mk.shape == 'box':
                cv2.rectangle(img, (x0, int(vt)), (x1, int(vb)), col, -1)
                cv2.rectangle(img, (x0, int(vt)), (x1, int(vb)), (60, 80, 90), 1)
            else:
                cv2.rectangle(img, (x0, int(vt)), (x1, int(vb)), col, -1)
                cv2.ellipse(img, (int(ub), int(vt)), (max(1, int(w / 2)), max(1, int(w / 6))), 0, 0, 360,
                            tuple(min(255, c + 40) for c in col), -1)
                cv2.line(img, (x0, int(vb)), (x1, int(vb)), (200, 210, 210), 1)
            if mk.top:
                th = max(2, int(w * 0.9))
                tc = COLOURS.get(mk.top, (200, 200, 200))
                cv2.rectangle(img, (int(ub - w / 4), int(vt) - th), (int(ub + w / 4) + 1, int(vt)), tc, -1)
                cv2.rectangle(img, (int(ub - w / 4), int(vt) - th - 2), (int(ub + w / 4) + 1, int(vt) - th), (235, 235, 235), -1)
        # camera settings act on the picture
        f = img.astype(np.float32)
        if self.pv('/oak', 'rgb.r_set_man_exposure', False):
            gain = (self.pv('/oak', 'rgb.r_exposure', 1000) / 2500.0) * (self.pv('/oak', 'rgb.r_iso', 800) / 400.0)
            f *= gain
            noise = 1.5 * self.pv('/oak', 'rgb.r_iso', 800) / 400.0
        else:
            cap = self.pv('/oak', 'rgb.r_auto_exposure_limit', 3000) if self.pv('/oak', 'rgb.r_set_auto_exposure_limit', True) else 33000
            target = min(1.0, cap / 1500.0)
            f *= 0.85 + 0.25 * target
            noise = 2.0
        if self.pv('/oak', 'rgb.r_set_man_whitebalance', False):
            k = (self.pv('/oak', 'rgb.r_whitebalance', 5500) - 5500) / 4000.0
            f[..., 0] *= 1.0 + 0.35 * k
            f[..., 2] *= 1.0 - 0.35 * k
        f += self.nrng.normal(0, noise, f.shape[:2])[..., None]
        return np.clip(f, 0, 255).astype(np.uint8)

    def _render_depth(self, R) -> np.ndarray:
        w, h = CAM_W // 4, CAM_H // 4
        u = (np.arange(w) + 0.5) * 4
        v = (np.arange(h) + 0.5) * 4
        uu, vv = np.meshgrid(u, v)
        rays = np.stack([(uu - CAM_W / 2) / FX, (vv - CAM_H / 2) / FX, np.ones_like(uu)], -1)   # optical
        lev = rays @ R.T
        down = lev[..., 2] < -1e-3
        t = np.where(down, CAM_HEIGHT / np.maximum(1e-3, -lev[..., 2]), 0.0)
        depth = t                                          # optical z of the hit (rays have z = 1)
        depth[(depth > 30.0) | ~down] = 0.0
        for mk, px, z, wd, rng_m, brg in self._visible_marks(R):
            (ub, vb), (ut, vt) = px
            x0, x1 = int((ub - wd / 2) / 4), int((ub + wd / 2) / 4) + 1
            y0, y1 = int(vt / 4), int(vb / 4) + 1
            depth[max(0, y0):max(0, y1), max(0, x0):max(0, x1)] = z
        noise = self.nrng.normal(0, 1, depth.shape) * (depth ** 2) * 0.0022
        out = np.where(depth > 0, (depth + noise) * 1000.0, 0)
        return np.clip(out, 0, 65535).astype(np.uint16)

    def _detections(self) -> List[Dict[str, Any]]:
        if time.time() < self.cam_down_until or self.faults.get('camera'):
            return []
        thr = float(self.pv('/detector', 'conf_threshold', 0.25))
        R = self._rot_level_from_cam()
        out = []
        for mk, px, z, w, rng_m, brg in self._visible_marks(R):
            (ub, vb), (ut, vt) = px
            hpx = vb - vt
            if w < 3 or hpx < 3 or z > 45:
                continue
            conf = max(0.05, min(0.98, 1.05 - z / 40.0 + self.nrng.normal(0, 0.06)))
            if conf < thr:
                continue
            x0, y0 = (ub - w / 2) / CAM_W, vt / CAM_H
            cls = mk.cls if not mk.top else f'{mk.cls}+{mk.top}'
            out.append({'cls': cls, 'conf': round(conf, 2), 'x': round(x0, 4), 'y': round(y0, 4),
                        'w': round(w / CAM_W, 4), 'h': round(hpx / CAM_H, 4),
                        'range_m': round(z + self.nrng.normal(0, 0.0025 * z * z + 0.02), 2),
                        'bearing_deg': round(-brg, 1), 'colour': mk.top or mk.colour})
        return out

    def _update_tracks(self, dets):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        for d in dets:
            b = math.radians(-d['bearing_deg'])
            fwd, left = d['range_m'] * math.cos(b), d['range_m'] * math.sin(b)
            e = self.e + fwd * c - left * s
            n = self.n + fwd * s + left * c
            best, best_d = None, 1.0 + 0.12 * d['range_m']      # gate grows with range noise
            for t in self.tracks.values():
                dd = math.hypot(t['e'] - e, t['n'] - n)
                if dd < best_d and (t['cls'] == d['cls'] or dd < 0.5):
                    best, best_d = t, dd
            if best is None:
                tid = self._next_track
                self._next_track += 1
                self.tracks[tid] = {'id': tid, 'cls': d['cls'], 'e': e, 'n': n, 'sd': 1.0, 'conf': d['conf'],
                                    'hits': 1, 'confirmed': False, 'colour': d.get('colour')}
            else:
                k = 0.6 / (1.0 + 0.02 * d['range_m'] ** 2) / (1 + 0.05 * best['hits'])
                best['e'] += k * (e - best['e'])
                best['n'] += k * (n - best['n'])
                best['hits'] += 1
                best['sd'] = max(0.08, best['sd'] * 0.97)
                best['conf'] = round(0.8 * best['conf'] + 0.2 * d['conf'], 2)
                best['confirmed'] = best['hits'] >= int(self.pv('/tracker', 'confirm_hits', 4))
        for t in self.tracks.values():
            t['e'], t['n'], t['sd'] = round(t['e'], 2), round(t['n'], 2), round(t['sd'], 2)
