"""A simulated Pixhawk for the Vehicle panel on the laptop simulator (T-414). No MAVLink.

It answers the VehiclePort calls the panel makes (status, read and write parameters, reboot,
motor test, stop) with the behaviour of ArduPilot Rover 4.7.3 that the real link sees [SITL]:
a motor test arms for its own time and then disarms, a second test while one runs leaves the
first motor running too, a disarm does not stop a test, outputs follow asv_common.vehicle's
model. Its parameters start as the saved boat parameters (outputs 3-6 = motors 1-4).

The hull behind it is wired WRONG on purpose, so the panel's fix-the-wiring path can be
practised: the two front ESCs are swapped (output 3 drives the front LEFT thruster, output 6
the front RIGHT) and the rear left thruster pushes backward for a forward command. `hull_view()`
says which thruster you would see spinning and which way: on the real boat the operator's eyes
do that. A simulated transmitter (`set_rc`) lets Detect be tried.
"""
import threading
import time
from typing import Any, Dict, List, Optional, Tuple

from .vehicle import model

HULL = {3: ('front_left', 1), 4: ('rear_right', 1), 5: ('rear_left', -1), 6: ('front_right', 1)}


def boat_params(V) -> Dict[str, float]:
    """The Pixhawk as saved on 24 December (PLAN.md 1.4), as far as the panel reads it."""
    p: Dict[str, float] = {'FRAME_CLASS': 2, 'FRAME_TYPE': 2, 'PILOT_STEER_TYPE': 0, 'MANUAL_STR_EXPO': 0,
                           'RCMAP_ROLL': 1, 'RCMAP_PITCH': 2, 'RCMAP_THROTTLE': 3, 'RCMAP_YAW': 4, 'MODE_CH': 8,
                           'RC_OPTIONS': 36}
    for n in range(1, 17):
        p['SERVO%d_FUNCTION' % n] = 0
        p['SERVO%d_REVERSED' % n] = 0
        p['SERVO%d_MIN' % n], p['SERVO%d_TRIM' % n], p['SERVO%d_MAX' % n] = 1100, 1500, 1900
        p['RC%d_OPTION' % n] = 0
        p['RC%d_REVERSED' % n] = 0
        p['RC%d_MIN' % n], p['RC%d_TRIM' % n], p['RC%d_MAX' % n] = 1000, 1500, 2000
        p['RC%d_DZ' % n] = 30 if n in (1, 3, 4) else 0
    p.update({'SERVO3_FUNCTION': 33, 'SERVO4_FUNCTION': 34, 'SERVO5_FUNCTION': 35, 'SERVO6_FUNCTION': 36,
              'RC5_OPTION': 153, 'RC6_OPTION': 46})
    return p


class SimAutopilot:
    """A VehiclePort for the laptop simulator. Thread-safe; blocking calls take simulated time."""

    def __init__(self, reboot_s: float = 2.5, latency_s: float = 0.02, clock=time.monotonic):
        self.V = model()
        self.params = boat_params(self.V)
        self.saved = dict(self.params)            # the board keeps params across reboots, not running state
        self.reboot_s = reboot_s
        self.latency_s = latency_s
        self.clock = clock
        self._lock = threading.RLock()
        self.open = False
        self.down_until = 0.0
        self.armed = False
        self.mtest: Optional[Dict[str, Any]] = None
        self.rc = [1500, 1500, 1500, 1500, 1000, 1900, 1500, 1500] + [0] * 8   # FS-i6, 8 channels over i-BUS
        self.texts: List[Dict[str, Any]] = []

    # ------------------------------------------------------------------ port
    def start(self):
        with self._lock:
            self.open = True
        return self

    def close(self):
        with self._lock:
            self.open = False

    def _text(self, s: str, sev: int = 6):
        self.texts.append({'t': time.time(), 'severity': sev, 'text': s})
        del self.texts[:-40]

    def _tick(self):
        now = self.clock()
        if self.mtest and now >= self.mtest['until']:
            self.mtest = None
            self.armed = False
            self._text('Throttle disarmed')

    def _up(self) -> bool:
        return self.open and self.clock() >= self.down_until

    def outputs(self) -> List[int]:
        V = self.V
        mt = self.mtest
        if mt is None:
            return V.predict_outputs(self.params, self.rc, False)
        out = V.predict_outputs(self.params, self.rc, False, motor_test=(mt['motor'], mt['pct']))
        for m, pct in mt['stale'].items():
            more = V.predict_outputs(self.params, self.rc, False, motor_test=(m, pct))
            out = [b if int(self.params.get('SERVO%d_FUNCTION' % (i + 1), 0)) == 32 + m else a
                   for i, (a, b) in enumerate(zip(out, more))]
        return out

    def status(self) -> Dict[str, Any]:
        with self._lock:
            self._tick()
            st: Dict[str, Any] = {'connected': self._up(), 'transport': 'sim', 'url': 'simulated Pixhawk', 'error': '',
                                  'busy': '', 'version': {'firmware': '4.7.3', 'board': 'simulated CUAV V6X'},
                                  'texts': list(self.texts[-20:])}
            if not self._up():
                st['error'] = 'rebooting' if self.open else 'closed'
                return st
            st.update(hb_age=0.2, armed=self.armed, mode='MANUAL', vehicle_type='boat', ardupilot=True,
                      rc={'chancount': 8, 'rssi': 255, 'values': list(self.rc), 'age': 0.05},
                      servo={'values': self.outputs(), 'age': 0.05})
            return st

    def _need_up(self, what: str):
        if not self._up():
            raise RuntimeError('%s: the simulated Pixhawk is %s' % (what, 'rebooting' if self.open else 'closed'))

    def read_params(self, names: List[str], timeout: float = 30.0) -> Tuple[Dict[str, float], List[str]]:
        time.sleep(self.latency_s * (1 + len(names) / 40))
        with self._lock:
            self._need_up('read parameters')
            return ({n: float(self.params[n]) for n in names if n in self.params},
                    [n for n in names if n not in self.params])

    def write_params(self, items, progress=None, timeout: float = 60.0):
        out = []
        for i, (name, value) in enumerate(items):
            if progress:
                progress(i, len(items), name)
            time.sleep(self.latency_s)
            with self._lock:
                self._need_up('write parameters')
                if name in self.params:
                    self.params[name] = float(value)
                    self.saved[name] = float(value)
                    out.append((name, float(value), float(value)))
                else:
                    out.append((name, float(value), None))
        return out

    def reboot(self, wait_s: float = 45.0) -> Tuple[bool, str]:
        with self._lock:
            self._need_up('reboot')
            self._tick()
            if self.armed:
                return False, 'reboot refused: denied (armed)'
            self.down_until = self.clock() + self.reboot_s
            self.mtest = None
            self.params = dict(self.saved)
        time.sleep(self.reboot_s + 0.1)
        with self._lock:
            self._text('ArduRover V4.7.3 (sim)')
        return True, 'back after %.1f s' % self.reboot_s

    def motor_test(self, motor: int, percent: float, seconds: float) -> Tuple[bool, str]:
        time.sleep(self.latency_s)
        with self._lock:
            self._need_up('motor test')
            self._tick()
            now = self.clock()
            if self.mtest is None:
                if not 1 <= int(motor) <= 4:
                    self._text('Motor Test: invalid motor (%d)' % int(motor), 2)
                    return False, 'motor test failed: Motor Test: invalid motor (%d)' % int(motor)
                if percent > 100:
                    self._text('Motor Test: percentage (%d) too high' % int(percent), 2)
                    return False, 'motor test failed: Motor Test: percentage too high'
                if not self.armed:
                    self.armed = True
                    self._text('Throttle armed')
            stale = dict(self.mtest['stale']) if self.mtest else {}
            if self.mtest and self.mtest['motor'] != int(motor):
                stale[self.mtest['motor']] = self.mtest['pct']
            stale.pop(int(motor), None)
            self.mtest = {'motor': int(motor), 'pct': float(percent), 'until': now + min(float(seconds), 30.0), 'stale': stale}
            return True, 'running'

    def motor_stop(self, motor: int) -> Tuple[bool, str]:
        with self._lock:
            if self.mtest:
                self.mtest['until'] = self.clock()
                self._tick()
            return True, 'stop accepted'

    # ------------------------------------------------------------------ simulator only
    def set_rc(self, channel: int, pwm: int) -> Tuple[bool, str]:
        with self._lock:
            if not 1 <= channel <= 8:
                return False, 'the simulated receiver has channels 1-8'
            self.rc[channel - 1] = max(1000, min(2000, int(pwm)))
            return True, ''

    def hull_view(self) -> Dict[str, Any]:
        """What you would see on this (miswired) simulated hull: thrusters spinning and pushing."""
        with self._lock:
            out = self.outputs() if self._up() else [0] * 16
            spinning = []
            for o, (corner, natural) in HULL.items():
                pwm, trim = out[o - 1], int(self.params.get('SERVO%d_TRIM' % o, 1500))
                if pwm and abs(pwm - trim) > 25:            # the ESC dead band
                    spinning.append({'corner': corner, 'push': 'forward' if (pwm - trim) * natural > 0 else 'backward',
                                     'output': o})
            return {'spinning': spinning, 'rc': list(self.rc[:8]),
                    'note': 'Simulator: the hull is wired wrong on purpose (front ESCs swapped, rear left backwards)'}
