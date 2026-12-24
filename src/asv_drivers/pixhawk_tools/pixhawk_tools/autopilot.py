"""autopilot: one MAVLink link to the Pixhawk for setup work (the console's Vehicle panel, T-414).

A thread owns the connection (MavIO): it sends our heartbeat, keeps the newest HEARTBEAT,
RC_CHANNELS, SERVO_OUTPUT_RAW and STATUSTEXT, and runs one job at a time (read or write
parameters, reboot, motor test). Callers on other threads use the blocking methods below; jobs
run on the link thread in order, and `motor_stop` jumps the queue.

Where it connects (`candidates`), same rules as pixhawk_probe: MAVROS's tools endpoint
(udpout:127.0.0.1:<mavros_tools_port>) when MAVROS runs, which is the normal boat; else the USB
port itself when nobody holds it (MAVROS stopped, e.g. after practice_mode.py). One tool at a
time on the tools endpoint: it answers whoever sent last (pitfall 25), so the probe and this
link must not run together. Message rates are left to pixhawk_monitor through MAVROS; only on
a port of its own does this link ask for RC_CHANNELS and SERVO_OUTPUT_RAW.

ArduPilot facts it relies on [SITL, Rover 4.7.3]: a motor test arms the vehicle and runs for the
autopilot's own timeout (30 s at most) even if the console dies; a disarm does NOT stop it, a
second motor test command with timeout 0 does; motor tests are accepted while armed (so the
caller must refuse that). No ROS.
"""

import heapq
import itertools
import os
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from . import devices
from .core import ids

MAV_CMD_DO_MOTOR_TEST = 209
MOTOR_TEST_THROTTLE_PERCENT = 0
MSG_SERVO_OUTPUT_RAW, MSG_RC_CHANNELS, MSG_SYS_STATUS, MSG_AUTOPILOT_VERSION = 36, 65, 1, 148
RESULT = {0: 'accepted', 1: 'temporarily rejected', 2: 'denied', 3: 'unsupported', 4: 'failed', 5: 'in progress',
          6: 'cancelled'}


class LinkError(RuntimeError):
    pass


def candidates(url: str = 'auto', baseline_path: Optional[str] = None) -> List[Tuple[str, str, int]]:
    """[(transport, url, baud)] to try in order. 'auto': MAVROS's tools endpoint, then the USB
    port (if nobody holds it). Anything else is a pymavlink URL used as given."""
    if url and url != 'auto':
        dev, baud = url, 115200
        for sep in (',', ':'):
            if url.startswith('/dev/') and sep in url and url.rsplit(sep, 1)[1].isdigit():
                dev, baud = url.rsplit(sep, 1)[0], int(url.rsplit(sep, 1)[1])
        return [('usb' if dev.startswith('/dev/') else 'url', dev, baud)]
    tools_port, usb = 14561, '/dev/asv/pixhawk'
    try:
        from .core import params
        from .probe import default_baseline
        path = baseline_path or default_baseline()
        if path and os.path.exists(path):
            b = params.load_baseline(path)
            tools_port, usb = b.mavros_tools_port, b.usb_device
    except Exception:
        pass
    out = [('mavros', 'udpout:127.0.0.1:%d' % tools_port, 115200)]
    if os.path.exists(usb):
        out.append(('usb', usb, 115200))
    return out


class AutopilotLink:
    """Blocking jobs on a link thread. status() never blocks."""

    def __init__(self, url: str = 'auto', baseline_path: Optional[str] = None, sysid: int = ids.JETSON_SYSID,
                 compid: int = ids.CONSOLE_COMPID, log: Optional[Callable[[str], None]] = None,
                 connect_s: float = 4.0, io_factory=None):
        self.url_wanted = url
        self.baseline_path = baseline_path
        self.sysid, self.compid = sysid, compid
        self.log = log or (lambda msg: None)
        self.connect_s = connect_s
        self.io_factory = io_factory            # tests: (url, baud) -> MavIO
        self.io = None
        self.transport = ''
        self.url = ''
        self.baud = 115200
        self.error = ''
        self.busy = ''
        self.version: Dict[str, Any] = {}
        self._jobs: List[Tuple[int, int, Callable, Dict[str, Any]]] = []
        self._seq = itertools.count()
        self._cv = threading.Condition()
        self._stop = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._texts: List[Tuple[float, int, str]] = []
        self._text_n = 0

    # ------------------------------------------------------------------ life
    def start(self) -> 'AutopilotLink':
        if self._thread is None:
            self._thread = threading.Thread(target=self._run, name='autopilot-link', daemon=True)
            self._thread.start()
        return self

    def close(self) -> None:
        self._stop.set()
        with self._cv:
            self._cv.notify_all()
        if self._thread:
            self._thread.join(timeout=5.0)
        self._drop_io()

    @property
    def alive(self) -> bool:
        return self._thread is not None and self._thread.is_alive() and not self._stop.is_set()

    def _drop_io(self):
        if self.io is not None:
            try:
                self.io.close()
            except Exception:
                pass
        self.io = None

    def _make_io(self, url: str, baud: int):
        if self.io_factory:
            return self.io_factory(url, baud)
        from .mavio import MavIO                       # pymavlink only when actually connecting
        return MavIO(url, baud, self.sysid, self.compid)

    def _connect(self) -> bool:
        tried = []
        for transport, url, baud in candidates(self.url_wanted, self.baseline_path):
            if transport == 'usb':
                held = devices.holders(url)
                if held:
                    tried.append('%s is in use by %s' % (url, ', '.join(str(h) for h in held)))
                    continue
            try:
                io = self._make_io(url, baud)
            except Exception as e:
                tried.append('%s: %s' % (url, e))
                continue
            if io.wait_heartbeat(self.connect_s):
                self.io, self.transport, self.url, self.baud, self.error = io, transport, url, baud, ''
                self.log('autopilot link: %s (%s)' % (url, transport))
                self._after_connect()
                return True
            tried.append('%s: no heartbeat in %.0f s' % (url, self.connect_s))
            try:
                io.close()
            except Exception:
                pass
        self.error = ('no autopilot: ' + '; '.join(tried) + '. Is MAVROS running (mavros.launch.py)? '
                      'Is pixhawk_probe using the tools endpoint at the same time?')
        return False

    def _after_connect(self):
        if self.transport != 'mavros':        # a port of our own: ask for what the panel shows
            for mid, hz in ((MSG_RC_CHANNELS, 10.0), (MSG_SERVO_OUTPUT_RAW, 10.0), (MSG_SYS_STATUS, 1.0)):
                try:
                    self.io.set_interval(mid, hz)
                except Exception:
                    pass
        try:
            v = self.io.request_message(MSG_AUTOPILOT_VERSION, timeout=1.5)
            if v is not None:
                self.version = {'firmware': ids.version_string(v.flight_sw_version),
                                'board': ids.board_name(v.board_version),
                                'uid': '%x' % int(getattr(v, 'uid', 0) or 0)}
        except Exception:
            pass

    def _run(self):
        while not self._stop.is_set():
            if self.io is None:
                if not self._connect():
                    self._stop.wait(2.0)
                    continue
            job = None
            with self._cv:
                if self._jobs:
                    job = heapq.heappop(self._jobs)
            if job is None:
                try:
                    self.io.pump(0.05)
                    self._collect_texts()
                except Exception as e:
                    self.error = 'link error: %s' % e
                    self._drop_io()
                continue
            _, _, fn, box = job
            self.busy = box.get('name', '')
            try:
                box['result'] = fn(self.io)
            except Exception as e:
                box['error'] = e
            finally:
                self.busy = ''
                self._collect_texts()
                with self._cv:
                    box['done'] = True
                    self._cv.notify_all()

    def _collect_texts(self):
        io = self.io
        if io is None:
            return
        new = io.statustext[self._text_n:]
        if new:
            self._texts.extend((time.time(), sev, txt) for _, sev, txt in new)
            del self._texts[:-60]
            self._text_n = len(io.statustext)
        if len(io.statustext) > 400:
            del io.statustext[:300]
            self._text_n = len(io.statustext)

    def call(self, name: str, fn: Callable, timeout: float, priority: bool = False):
        """Run fn(io) on the link thread; raise LinkError if not connected or it times out."""
        if not self.alive:
            raise LinkError('autopilot link not started')
        if self.io is None:
            raise LinkError(self.error or 'connecting to the autopilot')
        box: Dict[str, Any] = {'name': name}
        with self._cv:
            heapq.heappush(self._jobs, (0 if priority else 1, next(self._seq), fn, box))
            end = time.monotonic() + timeout
            while not box.get('done'):
                left = end - time.monotonic()
                if left <= 0:
                    raise LinkError('%s: no answer in %.0f s' % (name, timeout))
                self._cv.wait(min(left, 0.2))
        if 'error' in box:
            raise LinkError('%s: %s' % (name, box['error']))
        return box.get('result')

    # ------------------------------------------------------------------ status (never blocks)
    def status(self) -> Dict[str, Any]:
        io = self.io
        now = time.monotonic()
        st: Dict[str, Any] = {'connected': False, 'transport': self.transport, 'url': self.url, 'error': self.error,
                              'busy': self.busy, 'version': dict(self.version),
                              'texts': [{'t': t, 'severity': sev, 'text': txt} for t, sev, txt in self._texts[-20:]]}
        if io is None or io.last_hb is None:
            return st
        hb, hb_t = io.last_hb, io.last_hb_t
        st.update(connected=(now - hb_t) < 3.0, hb_age=round(now - hb_t, 2),
                  armed=bool(hb.base_mode & ids.MAV_MODE_FLAG_SAFETY_ARMED),
                  mode=ids.rover_mode_name(hb.custom_mode),
                  vehicle_type={ids.MAV_TYPE_SURFACE_BOAT: 'boat', ids.MAV_TYPE_GROUND_ROVER: 'rover'}.get(int(hb.type),
                                                                                                    'type %d' % int(hb.type)),
                  ardupilot=int(hb.autopilot) == ids.MAV_AUTOPILOT_ARDUPILOTMEGA)
        rc = io.latest.get('RC_CHANNELS')
        if rc is not None:
            st['rc'] = {'chancount': int(rc.chancount), 'rssi': int(rc.rssi),
                        'values': [int(getattr(rc, 'chan%d_raw' % i)) for i in range(1, 17)],
                        'age': round(now - io.latest_t.get('RC_CHANNELS', now), 2)}
        so = io.latest.get('SERVO_OUTPUT_RAW')
        if so is not None:
            st['servo'] = {'values': [int(getattr(so, 'servo%d_raw' % i, 0) or 0) for i in range(1, 17)],
                           'age': round(now - io.latest_t.get('SERVO_OUTPUT_RAW', now), 2)}
        return st

    def texts_since(self, t: float) -> List[str]:
        return [txt for tt, _, txt in self._texts if tt >= t]

    # ------------------------------------------------------------------ jobs
    def read_params(self, names: List[str], timeout: float = 30.0) -> Tuple[Dict[str, float], List[str]]:
        return self.call('read parameters', lambda io: io.get_params(names), timeout)

    def write_params(self, items: List[Tuple[str, float]], progress: Optional[Callable[[int, int, str], None]] = None,
                     timeout: float = 60.0) -> List[Tuple[str, float, Optional[float]]]:
        """[(name, wanted, read back)]: each written and read back (PARAM_VALUE answer)."""
        def job(io):
            out = []
            for i, (name, value) in enumerate(items):
                if progress:
                    progress(i, len(items), name)
                out.append((name, float(value), io.set_param(name, value)))
            return out
        return self.call('write parameters', job, timeout)

    def reboot(self, wait_s: float = 45.0) -> Tuple[bool, str]:
        """Reboot (refused by ArduPilot while armed) and wait until it is back."""
        def job(io):
            res = io.command(ids.MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, [1, 0, 0, 0, 0, 0, 0], timeout=1.5, retries=2)
            if res not in (0, None):
                return False, 'reboot refused: %s' % RESULT.get(res, res)
            t0 = io.clock()
            if self.transport == 'mavros' or self.transport == 'url' and self.url.startswith('udp'):
                boots = io.reboots_seen
                hb0 = io.last_hb_t
                gap = [False]

                def back():
                    if io.reboots_seen > boots:
                        return True
                    if io.last_hb_t is not None and hb0 is not None and io.clock() - io.last_hb_t > 1.5:
                        gap[0] = True
                    return gap[0] and io.last_hb_t is not None and io.clock() - io.last_hb_t < 0.5
                if not io.pump(wait_s, until=back):
                    return False, 'no heartbeat %.0f s after the reboot' % wait_s
                if not self.transport == 'mavros':
                    self._after_connect()
                return True, 'back after %.1f s' % (io.clock() - t0)
            # a port of our own (USB, TCP): the device or server goes away and comes back
            self._drop_io()
            time.sleep(3.0)
            end = time.monotonic() + wait_s
            while time.monotonic() < end:
                try:
                    nio = self._make_io(self.url, self.baud)
                    if nio.wait_heartbeat(5.0):
                        self.io, self._text_n = nio, 0
                        self._after_connect()
                        return True, 'back after %.1f s' % (time.monotonic() - end + wait_s + 3.0)
                    nio.close()
                except Exception:
                    time.sleep(1.0)
            return False, 'no heartbeat %.0f s after the reboot' % wait_s
        return self.call('reboot', job, wait_s + 15.0)

    def motor_test(self, motor: int, percent: float, seconds: float) -> Tuple[bool, str]:
        """MAV_CMD_DO_MOTOR_TEST: motor 1-4 (OmniX motor number), throttle percent, the
        autopilot's own timeout. Returns at the ACK; the test runs on the autopilot."""
        def job(io):
            t0 = time.time()
            res = io.command(MAV_CMD_DO_MOTOR_TEST, [int(motor), MOTOR_TEST_THROTTLE_PERCENT, float(percent),
                                                     float(seconds), 0, 0, 0], timeout=1.5, retries=2)
            if res == 0:
                return True, 'running'
            io.pump(0.4)
            self._collect_texts()
            why = '; '.join(t for t in self.texts_since(t0 - 0.2) if 'otor' in t or 'Arm' in t or 'PreArm' in t)
            return False, 'motor test %s%s' % ('not answered' if res is None else RESULT.get(res, res),
                                               (': ' + why) if why else '')
        return self.call('motor test', job, 8.0)

    def motor_stop(self, motor: int) -> Tuple[bool, str]:
        """Stop a running motor test now: the same command with timeout 0 [SITL]."""
        def job(io):
            res = io.command(MAV_CMD_DO_MOTOR_TEST, [int(motor), MOTOR_TEST_THROTTLE_PERCENT, 0, 0, 0, 0, 0],
                             timeout=0.8, retries=3)
            return res == 0, 'stop %s' % ('not answered' if res is None else RESULT.get(res, res))
        return self.call('motor stop', job, 5.0, priority=True)
