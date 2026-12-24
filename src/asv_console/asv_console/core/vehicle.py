"""Vehicle panel (T-414, D-027, C-023): the console's motor and controller configuration. ROS-free.

Apon, 2026-12-25: "the numbering and channel mixing have been mixed up before and the boat
navigated wrongly, so this panel must be the only place this mapping is set". It lets the
operator:

  * see and set each thruster's output pin, direction and label next to the OmniX top view
    (the motor number follows from the corner: asv_common.vehicle)
  * spin one thruster at a time at low throttle (ArduPilot's Motor Test) and say what moved;
    the solver turns four answers into the corrected wiring
  * map and reverse the transmitter's functions (turn, forward, sideways, mode, takeover, arm)
    with live stick values, or learn a channel by moving the stick ("Detect")
  * save, load and reset configurations, and Apply one: write the Pixhawk's parameters, reboot,
    read back; only then does it become the active mapping (~/asv_data/vehicle/active.yaml)
    that every other program reads

The mapping model lives in asv_common.vehicle; the MAVLink link is a VehiclePort (duck-typed,
like hold.HoldPort): pixhawk_tools.autopilot.AutopilotLink on the boat, sim_vehicle.SimAutopilot
on the laptop simulator. The port is opened while a browser watches the view (vehicle_watch)
and closed 20 s after, so pixhawk_probe and practice_mode.py can have the link back.

Safety rules (C-023), all enforced here whatever the page shows:
  * a spin needs: the control lease, practice mode, a disarmed boat, no mission, no gate, no
    console hold, no task holding a motion feature, the operator's "thrusters clear" tick
    (10 min), the mapping read from the Pixhawk just before, throttle <= spin_max_pct and
    time <= spin_max_s; one at a time, timed on our own clock (a second test sent while one
    runs leaves BOTH motors running [SITL]); the Pixhawk stops it by itself at the end of its
    time even if this console dies
  * Apply needs a disarmed boat, no autonomy, no hold, practice mode, a valid configuration,
    and the operator's word that thruster power is off (outputs twitch during a reboot)
  * nothing at all while the boat is autonomous: the link stays closed
"""
import os
import queue
import re
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

MAPPING_READ_S = 600.0        # a mapping read older than this is not trusted for Compare
CLEAR_S = 600.0               # "thrusters clear" tick lasts this long
SPIN_GAP_S = 0.8              # after a spin's own end time before the next may start [SITL: 0.6 s]
WATCH_S = 20.0                # link stays open this long after the view stops asking
NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9 _.-]{0,39}$')


def model():
    """asv_common.vehicle, from the workspace or the sibling source tree."""
    try:
        from asv_common import vehicle as V          # noqa: PLC0415
        return V
    except ImportError:
        import sys
        src = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', 'asv_common'))
        if os.path.isdir(os.path.join(src, 'asv_common')) and src not in sys.path:
            sys.path.append(src)
        from asv_common import vehicle as V          # noqa: PLC0415
        return V


class VehicleSetup:

    def __init__(self, port_factory: Callable[[], Any], directory: str = '', log: Callable[[int, str], None] = None,
                 spin_default_pct: float = 10.0, spin_max_pct: float = 20.0, spin_default_s: float = 2.0,
                 spin_max_s: float = 5.0, clock: Callable[[], float] = time.monotonic):
        self.V = model()
        self.port_factory = port_factory
        self.dir = directory or self.V.vehicle_dir()
        self.log = log or (lambda level, msg: None)
        self.limits = {'pct_min': 5.0, 'pct_default': float(spin_default_pct), 'pct_max': float(spin_max_pct),
                       's_min': 0.5, 's_default': float(spin_default_s), 's_max': float(spin_max_s)}
        self.clock = clock
        self._lock = threading.RLock()
        self.port = None
        self.port_error = ''
        self.watch_until = 0.0
        self.closed_why = ''
        self.active, self.active_src, self.active_problems = self.V.load_active(self.dir)
        self.draft = self.active.copy()
        self.pixhawk: Optional[Dict[str, Any]] = None       # last full read
        self.mapping: Optional[Dict[str, Any]] = None       # outputs' functions/directions read before the last spin
        self.job: Dict[str, Any] = {}
        self.spin: Optional[Dict[str, Any]] = None
        self.pending: Optional[Dict[str, Any]] = None       # a finished spin waiting for the operator's answer
        self.obs: Dict[str, Any] = {}                       # tested corner -> Observation (mapping under test)
        self.obs_key = ''
        self.detector = None
        self.detect: Dict[str, Any] = {}
        self.clear_until = 0.0
        self._last_end = 0.0
        self.notes: List[str] = list(self.active_problems)
        self._q: 'queue.Queue' = queue.Queue()
        self._stop = threading.Event()
        self._worker = threading.Thread(target=self._work, name='vehicle-setup', daemon=True)
        self._worker.start()

    # ================================================================== link
    def watch(self, ctx: Dict[str, Any]) -> Tuple[bool, str]:
        """A browser shows the view: keep (or open) the link."""
        with self._lock:
            if ctx.get('autonomous'):
                self.closed_why = 'the boat is autonomous (%s): setup waits until the run ends' % (ctx.get('why') or 'run')
                self._close_port()
                return False, self.closed_why
            self.watch_until = self.clock() + WATCH_S
            self.closed_why = ''
            if self.port is None:
                try:
                    self.port = self.port_factory()
                    if self.port is None:
                        self.port_error = 'this console has no autopilot link'
                    else:
                        self.port.start()
                        self.port_error = ''
                        self.log(20, 'vehicle panel: autopilot link opened')
                except Exception as e:                       # pymavlink missing, bad URL
                    self.port, self.port_error = None, str(e)
            return self.port is not None, self.port_error

    def _close_port(self):
        if self.port is not None:
            busy = self.job.get('running')
            if busy:
                return
            try:
                self.port.close()
            except Exception:
                pass
            self.port = None
            self.log(20, 'vehicle panel: autopilot link closed')

    def tick(self, ctx: Dict[str, Any]) -> None:
        """From the console loop: close an unwatched link, end a spin, feed the detector."""
        now = self.clock()
        with self._lock:
            if self.port is not None and (now > self.watch_until or ctx.get('autonomous')):
                if not self.spin:
                    self._close_port()
            sp = self.spin
            if sp:
                st = self._link()
                vals = (st.get('servo') or {}).get('values') or []
                for i, v in enumerate(vals):
                    if v and abs(v - sp['trim']) > abs(sp['peak'].get(i + 1, sp['trim']) - sp['trim']):
                        sp['peak'][i + 1] = v
                if now >= sp['end_t']:
                    self.spin = None
                    self.pending = dict(sp, finished=time.time())
                    moved = sorted(o for o, v in sp['peak'].items() if abs(v - sp['trim']) >= 10)
                    sp['moved'] = moved
                    self.pending['moved'] = moved
            if self.detector is not None and not self.detector.result and not self.detector.failed:
                rc = (self._link().get('rc') or {})
                if rc.get('values') and (rc.get('age') is None or rc['age'] < 1.0):
                    res = self.detector.feed(rc['values'], now)
                    if res:
                        self._detected(res)
                elif now - self.detector.t0 > 3.0:
                    self.detector.failed = 'no live RC values from the Pixhawk'
                if self.detector is not None and self.detector.failed:
                    self.detect.update(state='failed', text=self.detector.failed)
                    self.detector = None

    def _link(self) -> Dict[str, Any]:
        if self.port is None:
            return {'connected': False, 'error': self.closed_why or self.port_error or 'closed'}
        try:
            return self.port.status()
        except Exception as e:
            return {'connected': False, 'error': str(e)}

    def shutdown(self):
        self._stop.set()
        self._q.put(None)
        with self._lock:
            if self.spin and self.port is not None:
                try:
                    self.port.motor_stop(self.spin['motor'])
                except Exception:
                    pass
            if self.port is not None:
                try:
                    self.port.close()
                except Exception:
                    pass
                self.port = None

    # ================================================================== jobs
    def _work(self):
        while not self._stop.is_set():
            item = self._q.get()
            if item is None:
                return
            kind, fn = item
            try:
                ok, msg = fn()
            except Exception as e:                             # the worker must survive any job
                ok, msg = False, '%s failed: %s' % (kind, e)
            with self._lock:
                self.job.update(running=False, ok=ok, msg=msg, done=time.time())
            self.log(20 if ok else 30, 'vehicle panel: %s: %s' % (kind, msg))

    def _submit(self, kind: str, fn: Callable[[], Tuple[bool, str]]) -> Tuple[bool, str]:
        with self._lock:
            if self.job.get('running'):
                return False, '%s is still running' % self.job.get('kind')
            self.job = {'kind': kind, 'running': True, 'step': 'starting', 'started': time.time(), 'ok': None, 'msg': ''}
        self._q.put((kind, fn))
        return True, kind + ' started'

    def _step(self, text: str, i: int = 0, n: int = 0):
        with self._lock:
            self.job.update(step=text, i=i, n=n)

    def _read_all(self, cfg) -> Tuple[Dict[str, float], List[str]]:
        V = self.V
        self._step('reading the mapping from the Pixhawk')
        values, refused = self.port.read_params(V.params_to_read())
        missing = [n for n in V.params_to_read() if n not in values and n not in refused]
        if missing:
            values2, refused2 = self.port.read_params(missing)
            values.update(values2)
            refused += refused2
        self._step('reading ranges')
        more, refused3 = self.port.read_params(V.params_to_read(cfg, values))
        values.update(more)
        return values, refused + refused3

    def _identity_problem(self, st: Dict[str, Any]) -> str:
        if not st.get('connected'):
            return 'no autopilot: ' + (st.get('error') or 'not connected')
        if st.get('ardupilot') is False:
            return 'the autopilot is not ArduPilot'
        if st.get('vehicle_type') not in ('boat', 'rover'):
            return 'the autopilot is not ArduPilot Rover (%s)' % st.get('vehicle_type')
        return ''

    # ------------------------------------------------------------------ read
    def read(self, ctx: Dict[str, Any]) -> Tuple[bool, str]:
        with self._lock:
            why = self._guard_link(ctx)
            if why:
                return False, why
            cfg = self.draft.copy()

        def job():
            values, refused = self._read_all(cfg)
            self._store_read(values, refused)
            p = self.pixhawk
            if p['refused']:
                return False, 'the Pixhawk does not have %s: Rover 4.7?' % ', '.join(p['refused'][:5])
            return True, ('the Pixhawk matches the active mapping' if p['matches_active'] else
                          'the Pixhawk differs from the active mapping: %d parameter(s)' % len(p['plan_active'].writes))
        return self._submit('read', job)

    def _store_read(self, values: Dict[str, float], refused: List[str]) -> None:
        V = self.V
        with self._lock:
            mapping, problems = V.from_params(values, self.active)
            self.pixhawk = {'t': time.time(), 'mono': self.clock(), 'values': values, 'refused': refused,
                            'mapping': mapping, 'problems': problems,
                            'plan_active': V.plan(self.active, values),
                            'matches_active': V.plan(self.active, values).matches,
                            'version': dict(self._link().get('version') or {})}
            self._remember_mapping(values)

    def _remember_mapping(self, values: Dict[str, float]):
        """The outputs' motor functions and directions as read: what a spin tests against."""
        key = []
        motors = {}
        for n in range(1, self.V.NUM_OUT + 1):
            f = int(values.get('SERVO%d_FUNCTION' % n, 0) or 0)
            if 33 <= f <= 36:
                rev = bool(int(values.get('SERVO%d_REVERSED' % n, 0) or 0))
                motors.setdefault(f - 32, []).append((n, rev))
                key.append((n, f, rev))
        k = repr(sorted(key))
        self.mapping = {'t': self.clock(), 'motors': motors, 'key': k,
                        'trim': {n: int(values.get('SERVO%d_TRIM' % n, 1500) or 1500) for n in range(1, 17)}}
        if k != self.obs_key:                       # the mapping under test changed: answers are void
            self.obs, self.obs_key = {}, k

    # ------------------------------------------------------------------ guards
    def _guard_link(self, ctx) -> str:
        if ctx.get('autonomous'):
            return 'the boat is autonomous (%s): no setup during a run' % (ctx.get('why') or 'run')
        if self.port is None:
            return 'the autopilot link is closed: open the Vehicle view (%s)' % (self.port_error or 'not watched')
        if self.job.get('running'):
            return '%s is still running' % self.job.get('kind')
        why = self._identity_problem(self._link())
        return why

    def _guard_motion(self, ctx, what: str) -> str:
        why = self._guard_link(ctx)
        if why:
            return why
        if ctx.get('competition'):
            return 'competition mode: switch to practice mode for %s (and back afterwards)' % what
        if ctx.get('holding'):
            return 'the console is holding the boat: release the hold first'
        if ctx.get('movers'):
            return '%s is moving the boat: stop it first' % ', '.join(ctx['movers'])
        if ctx.get('mission_state') in ('RUNNING', 'WAITING_RUN_START'):
            return 'a mission is %s' % ctx['mission_state'].lower().replace('_', ' ')
        if ctx.get('gate_active'):
            return ('the actuator gate is %s: disengage it first (channel 6 low, or `ros2 run asv_control gate '
                    'disengage`)' % (ctx.get('gate_state') or 'engaged').lower())
        if self.spin:
            return 'a spin is running'
        st = self._link()
        if st.get('armed'):
            return 'the Pixhawk is ARMED: disarm it first (a motor test or a reboot must not take over a driven boat)'
        return ''

    def guards(self, ctx) -> Dict[str, Dict[str, Any]]:
        with self._lock:
            out = {}
            why = self._guard_link(ctx)
            out['read'] = {'ok': not why, 'why': why}
            why = self._guard_motion(ctx, 'a spin test')
            if not why and self.pending:
                why = 'say what the last spin did first'
            if not why and self.clock() < self._next_spin_t():
                why = 'the last spin is still ending'
            out['spin'] = {'ok': not why, 'why': why}
            why = self._guard_motion(ctx, 'Apply')
            if not why:
                errs = self.V.errors(self.V.validate(self.draft, self._chancount()))
                if errs:
                    why = 'fix first: ' + errs[0].text
            out['apply'] = {'ok': not why, 'why': why}
            return out

    def _next_spin_t(self) -> float:
        return self._last_end + SPIN_GAP_S

    def busy(self) -> str:
        """What the panel is doing to the Pixhawk now ('' if nothing): other console operations
        that would move the boat wait for it."""
        with self._lock:
            if self.spin:
                return 'a spin test'
            if self.job.get('running'):
                return 'a vehicle panel %s' % self.job.get('kind')
            return ''

    def _chancount(self) -> int:
        rc = self._link().get('rc') or {}
        return int(rc.get('chancount') or 0)

    # ------------------------------------------------------------------ apply
    def apply(self, ctx: Dict[str, Any], power_off: bool) -> Tuple[bool, str]:
        V = self.V
        with self._lock:
            why = self._guard_motion(ctx, 'Apply')
            if why:
                return False, why
            if not power_off:
                return False, 'tick "thruster power is off": outputs twitch while the Pixhawk reboots'
            problems = V.validate(self.draft, self._chancount())
            errs = V.errors(problems)
            if errs:
                return False, 'not applied: ' + '; '.join(p.text for p in errs)
            cfg = self.draft.copy()
            prev = self.active.copy()

        def job():
            values, refused = self._read_all(cfg)
            if refused:
                return False, 'the Pixhawk does not have %s: is it ArduPilot Rover 4.7?' % ', '.join(refused[:5])
            plan = V.plan(cfg, values)
            if plan.missing:
                return False, 'no answer for %s: try again' % ', '.join(plan.missing[:6])
            changes = []
            if plan.writes:
                n = len(plan.writes)

                def progress(i, total, name):
                    self._step('writing %s (%d of %d)' % (name, i + 1, total), i + 1, total)
                results = self.port.write_params([(w.name, w.new) for w in plan.writes], progress)
                bad = [(name, want, got) for name, want, got in results if got is None or abs(got - want) > 1e-3 * max(1, abs(want))]
                if bad:
                    self._store_read(*self._read_all(cfg))
                    return False, ('the Pixhawk did not take %s: the mapping is HALF written, Apply again or Take the '
                                   'Pixhawk\'s' % ', '.join('%s (%s instead of %g)' % (b[0], b[2], b[1]) for b in bad))
                changes = [w.name for w in plan.writes]
                self._step('rebooting the Pixhawk (%d changes written)' % n)
                ok, msg = self.port.reboot(45.0)
                if not ok:
                    return False, 'written, but %s: check the Pixhawk and Read again' % msg
                end = time.monotonic() + 20
                while time.monotonic() < end and not self._link().get('connected'):
                    time.sleep(0.2)
            self._step('reading back')
            values, refused = self._read_all(cfg)
            check = V.plan(cfg, values)
            if not check.matches:
                self._store_read(values, refused)
                return False, 'read back differs: %s' % ', '.join(check.changed() + check.missing)
            st = self._link()
            new = V.with_calibration(cfg, values)
            for c in V.CORNERS:              # a spin confirmed a corner only for its own output and direction
                same = c in prev.thrusters and V.thruster_key(prev, c) == V.thruster_key(new, c)
                new.thrusters[c].verified = prev.thrusters[c].verified if same else ''
            new.applied = {'at': V.stamp(), 'fingerprint': V.fingerprint(new), 'changes': changes,
                           'firmware': (st.get('version') or {}).get('firmware', ''),
                           'board': (st.get('version') or {}).get('board', '')}
            self._archive(prev)
            V.save(new, V.active_path(self.dir))
            with self._lock:
                self.active, self.active_src, self.active_problems = new, V.active_path(self.dir), []
                keep = {c: t.label for c, t in cfg.thrusters.items()}
                self.draft = new.copy()
                for c, label in keep.items():
                    self.draft.thrusters[c].label = label
                self.notes = []
            self._store_read(values, [])
            return True, ('applied: %d parameter(s) written, Pixhawk rebooted and read back; %s'
                          % (len(changes), 'spin each thruster to confirm the wiring' if changes else 'nothing needed changing'))
        return self._submit('apply', job)

    def _archive(self, prev) -> None:
        V = self.V
        if not prev.applied:
            return
        d = os.path.join(self.dir, 'history')
        try:
            V.save(prev, os.path.join(d, time.strftime('%Y%m%d-%H%M%S') + '.yaml'))
            files = sorted(f for f in os.listdir(d) if f.endswith('.yaml'))
            for f in files[:-30]:
                os.unlink(os.path.join(d, f))
        except OSError as e:
            self.log(30, 'vehicle panel: history not written: %s' % e)

    # ------------------------------------------------------------------ spin
    def clear(self, on: bool) -> Tuple[bool, str]:
        with self._lock:
            self.clear_until = self.clock() + CLEAR_S if on else 0.0
        return True, ('thrusters clear for %d min' % (CLEAR_S / 60)) if on else 'clear tick removed'

    def spin_start(self, ctx: Dict[str, Any], corner: str, pct: float, seconds: float) -> Tuple[bool, str]:
        V = self.V
        with self._lock:
            if corner not in V.CORNERS:
                return False, 'which thruster? (%s)' % ', '.join(V.CORNERS)
            why = self.guards(ctx)['spin']['why']
            if why:
                return False, why
            if self.clock() > self.clear_until:
                return False, 'tick "thrusters clear" first: props free, hands and lines away'
            L = self.limits
            if not (L['pct_min'] <= pct <= L['pct_max']):
                return False, 'throttle %g %%: allowed %g-%g %%' % (pct, L['pct_min'], L['pct_max'])
            if not (L['s_min'] <= seconds <= L['s_max']):
                return False, 'time %g s: allowed %g-%g s' % (seconds, L['s_min'], L['s_max'])
            motor = V.MOTOR_OF[corner]

        def job():
            self._step('reading the outputs\' functions')
            names = ['SERVO%d_FUNCTION' % n for n in range(1, 17)] + ['SERVO%d_REVERSED' % n for n in range(1, 17)] \
                + ['SERVO%d_TRIM' % n for n in range(1, 17)]
            values, refused = self.port.read_params(names)
            if len(values) < 48:
                return False, 'the Pixhawk did not answer for %d output parameters: try again' % (48 - len(values))
            with self._lock:
                self._remember_mapping(values)
                outs = self.mapping['motors'].get(motor, [])
            if len(outs) != 1:
                return False, ('Motor%d (%s) is on %s: Apply a mapping first' %
                               (motor, V.CORNER_TEXT[corner], 'no output' if not outs else 'outputs ' + ', '.join(str(o) for o, _ in outs)))
            out, rev = outs[0]
            st = self._link()
            if st.get('armed'):
                return False, 'the Pixhawk is ARMED: not spinning'
            self._step('spinning %s (Motor%d, output %d)' % (V.CORNER_TEXT[corner], motor, out))
            t_start = self.clock()
            ok, msg = self.port.motor_test(motor, pct, seconds)
            if not ok:
                return False, msg + self._spin_hint(msg)
            with self._lock:
                self._last_end = t_start + seconds
                self.spin = {'corner': corner, 'motor': motor, 'output': out, 'reversed': rev, 'pct': pct,
                             'seconds': seconds, 'start_t': t_start, 'end_t': t_start + seconds, 'peak': {},
                             'trim': self.mapping['trim'].get(out, 1500), 'started': time.time(), 'key': self.mapping['key']}
            return True, '%s: Motor%d on output %d at %g %% for %g s' % (V.CORNER_TEXT[corner], motor, out, pct, seconds)
        return self._submit('spin', job)

    @staticmethod
    def _spin_hint(msg: str) -> str:
        m = msg.lower()
        if 'safety' in m:
            return ' (press the safety switch, or set BRD_SAFETY_DEFLT 0)'
        if 'rc not calibrated' in m:
            return ' (do the radio calibration first)'
        if 'prearm' in m or 'arm' in m:
            return ' (the Pixhawk refused to arm: see its message above)'
        return ''

    def spin_stop(self) -> Tuple[bool, str]:
        """Stop now: bypasses the job queue (the link puts it first)."""
        with self._lock:
            sp = self.spin or {}
            motor = sp.get('motor')
            port = self.port
        if port is None:
            return False, 'no autopilot link'
        if motor is None:
            motor = 1
        try:
            ok, msg = port.motor_stop(motor)
        except Exception as e:
            return False, 'stop failed: %s: cut thruster power' % e
        with self._lock:
            if self.spin:
                self.spin['end_t'] = self.clock()
                self._last_end = self.clock()
        return ok, msg

    def observe(self, seen: str, push: str) -> Tuple[bool, str]:
        """The operator's answer for the last spin: which thruster moved, which way the water went."""
        V = self.V
        with self._lock:
            p = self.pending
            if not p:
                return False, 'no spin waiting for an answer'
            if seen == 'skip':
                self.pending = None
                return True, 'answer skipped'
            if seen not in V.CORNERS + ('none',):
                return False, 'seen: a corner or none'
            if push not in ('forward', 'backward', 'unknown'):
                return False, 'push: forward, backward or unknown'
            o = V.Observation(p['corner'], p['output'], p['reversed'], None if seen == 'none' else seen,
                              {'forward': 1, 'backward': -1, 'unknown': 0}[push] if seen != 'none' else 0,
                              max(p['peak'].values(), key=lambda v: abs(v - p['trim'])) if p['peak'] else None, time.time())
            if p['key'] == self.obs_key:
                self.obs[p['corner']] = o
            self.pending = None
            text = V.observation_text(o)
            good = o.seen == o.tested and o.push > 0
            if good and self._pixhawk_is_active_for(p):
                self.active.thrusters[p['corner']].verified = '%s, %g %% %g s: %s pushed forward' % (
                    V.stamp(), p['pct'], p['seconds'], V.CORNER_TEXT[p['corner']])
                self.draft.thrusters[p['corner']].verified = self.active.thrusters[p['corner']].verified
                try:
                    V.save(self.active, V.active_path(self.dir))
                except OSError as e:
                    return False, 'answer kept, but the active file was not written: %s' % e
                return True, text + ': confirmed'
            return True, text

    def _pixhawk_is_active_for(self, p) -> bool:
        """The spin tested the active mapping for this corner (an applied, unchanged one)."""
        t = self.active.thrusters.get(p['corner'])
        return bool(self.active.applied) and t is not None and t.output == p['output'] and bool(t.reversed) == bool(p['reversed'])

    def solution(self):
        V = self.V
        outs = [o for m in (self.mapping or {}).get('motors', {}).values() for o, _ in m]
        return V.solve(self.obs.values(), outputs=outs)

    def use_fix(self) -> Tuple[bool, str]:
        V = self.V
        with self._lock:
            sol = self.solution()
            if not sol.thrusters:
                return False, 'no spin answers yet'
            if sol.problems:
                return False, 'answers disagree: ' + sol.problems[0]
            self.draft = V.apply_solution(self.draft, sol)
            moved = [c for c in sol.thrusters if c in self.active.thrusters and
                     (self.active.thrusters[c].output, bool(self.active.thrusters[c].reversed)) !=
                     (sol.thrusters[c].output, bool(sol.thrusters[c].reversed))]
            unknown = [V.CORNER_TEXT[c] for c, k in sol.direction_known.items() if not k]
            msg = 'the fix is in the editor (%s): Apply it, then spin again to confirm' % (
                ', '.join(V.CORNER_TEXT[c] for c in moved) or 'no change')
            if unknown:
                msg += '; direction not seen for ' + ', '.join(unknown)
            return True, msg

    def forget_answers(self) -> Tuple[bool, str]:
        with self._lock:
            self.obs, self.pending = {}, None
        return True, 'spin answers cleared'

    # ------------------------------------------------------------------ editing
    def edit(self, path: str, value: Any) -> Tuple[bool, str]:
        V = self.V
        with self._lock:
            d = self.draft
            parts = str(path).split('.')
            try:
                if parts[0] == 'thruster' and len(parts) == 3 and parts[1] in V.CORNERS:
                    c, field = parts[1], parts[2]
                    t = d.thrusters[c]
                    if field == 'output':
                        o = int(value)
                        if not 1 <= o <= V.NUM_OUT:
                            return False, 'output 1-%d' % V.NUM_OUT
                        other = next((k for k, x in d.thrusters.items() if k != c and x.output == o), None)
                        msg = '%s on output %d' % (V.CORNER_TEXT[c], o)
                        if other:
                            d.thrusters[other].output, d.thrusters[other].verified = t.output, ''
                            msg += ' (%s takes output %d)' % (V.CORNER_TEXT[other], t.output)
                        t.output, t.verified = o, ''
                        return True, msg
                    if field == 'reversed':
                        t.reversed, t.verified = _bool(value), ''
                        return True, '%s %s' % (V.CORNER_TEXT[c], 'reversed' if t.reversed else 'normal')
                    if field == 'label':
                        t.label = str(value or '')[:16]
                        return True, ''
                elif parts[0] == 'rc' and len(parts) == 3 and parts[1] in V.RC_FUNCTIONS:
                    f, field = parts[1], parts[2]
                    ch = d.rc[f]
                    if field == 'channel':
                        n = int(value)
                        if not 0 <= n <= V.NUM_RC:
                            return False, 'channel 0-%d' % V.NUM_RC
                        if n == 0 and f in V.STICKS + ('takeover',):
                            return False, '%s needs a channel' % V.RC_TITLE[f]
                        other = next((k for k, x in d.rc.items() if k != f and n and x.channel == n), None)
                        msg = '%s on channel %d' % (V.RC_TITLE[f], n) if n else '%s: none' % V.RC_TITLE[f]
                        if other:
                            if ch.channel == 0 and other in V.STICKS + ('takeover',):
                                return False, 'channel %d is %s' % (n, V.RC_TITLE[other])
                            d.rc[other] = V.Channel(ch.channel, d.rc[other].reversed if other in V.STICKS else False)
                            msg += ' (%s takes channel %d)' % (V.RC_TITLE[other], ch.channel) if ch.channel else \
                                ' (%s: none)' % V.RC_TITLE[other]
                        ch.channel = n
                        return True, msg
                    if field == 'reversed':
                        if f not in V.STICKS:
                            return False, 'reverse %s on the transmitter (control_switch.lua reads it raw)' % V.RC_TITLE[f]
                        ch.reversed = _bool(value)
                        return True, '%s %s' % (V.RC_TITLE[f], 'reversed' if ch.reversed else 'normal')
                elif parts[0] == 'pwm' and len(parts) == 2 and parts[1] in ('min', 'trim', 'max'):
                    v = int(value)
                    if not 800 <= v <= 2200:
                        return False, 'PWM 800-2200'
                    setattr(d.pwm, parts[1], v)
                    d.pwm.source = 'TEAM'
                    for t in d.thrusters.values():
                        t.verified = ''
                    return True, ''
                elif parts[0] == 'note':
                    d.note = str(value or '')[:200]
                    return True, ''
            except (TypeError, ValueError):
                return False, 'not a valid value for %s' % path
            return False, 'unknown field %s' % path

    def take_pixhawk(self) -> Tuple[bool, str]:
        with self._lock:
            if not self.pixhawk:
                return False, 'Read the Pixhawk first'
            self.draft = self.pixhawk['mapping'].copy()
            probs = self.pixhawk['problems']
        return True, 'the Pixhawk\'s mapping is in the editor' + ('; ' + '; '.join(probs) if probs else '')

    def detect_start(self, function: str) -> Tuple[bool, str]:
        V = self.V
        with self._lock:
            if function not in V.RC_FUNCTIONS:
                return False, 'which function?'
            rc = self._link().get('rc') or {}
            if not rc.get('values') or not any(rc['values']):
                return False, 'no live RC values: is the transmitter on and the Pixhawk linked?'
            self.detector = V.Detector(function, rc['values'], self.clock())
            self.detect = {'function': function, 'state': 'waiting', 'text': V.Detector.PROMPT[function],
                           'title': V.RC_TITLE[function]}
            return True, V.Detector.PROMPT[function]

    def detect_cancel(self) -> Tuple[bool, str]:
        with self._lock:
            self.detector, self.detect = None, {}
        return True, ''

    def _detected(self, res) -> None:
        V = self.V
        f = res.function
        before = self.draft.rc[f].channel
        ok, msg = self.edit('rc.%s.channel' % f, res.channel)
        if f in V.STICKS and ok:
            self.draft.rc[f].reversed = bool(res.reversed)
        self.detect.update(state='done', channel=res.channel, reversed=res.reversed, text=res.note,
                           changed=msg if before != res.channel else 'unchanged')
        self.detector = None

    # ------------------------------------------------------------------ files
    def _saved_dir(self) -> str:
        return os.path.join(self.dir, 'saved')

    def save(self, name: str, overwrite: bool = False) -> Tuple[bool, str]:
        V = self.V
        name = str(name or '').strip()
        if not NAME_RE.match(name):
            return False, 'name: letters, digits, space, - _ . (up to 40)'
        path = os.path.join(self._saved_dir(), name + '.yaml')
        if os.path.exists(path) and not overwrite:
            return False, '%s exists: save with overwrite' % name
        with self._lock:
            cfg = self.draft.copy()
        cfg.name, cfg.saved = name, V.stamp()
        try:
            V.save(cfg, path)
        except OSError as e:
            return False, 'not saved: %s' % e
        return True, 'saved as %s' % name

    def load(self, name: str) -> Tuple[bool, str]:
        V = self.V
        name = str(name or '')
        if name.startswith('history/'):
            path = os.path.join(self.dir, 'history', os.path.basename(name[8:]))
        else:
            if not NAME_RE.match(name):
                return False, 'no configuration %r' % name
            path = os.path.join(self._saved_dir(), name + '.yaml')
        cfg, problems = V.load(path)
        if cfg is None:
            return False, 'cannot load %s: %s' % (name, '; '.join(problems))
        with self._lock:
            self.draft = cfg
        return True, '%s is in the editor: Apply to put it on the Pixhawk' % name

    def reset(self) -> Tuple[bool, str]:
        V = self.V
        cfg, src = V.default_config()
        with self._lock:
            keep = {c: t.label for c, t in self.draft.thrusters.items()}
            self.draft = cfg
            for c, label in keep.items():
                if not cfg.thrusters[c].label:
                    cfg.thrusters[c].label = label
        return True, 'design default in the editor (%s): Apply to put it on the Pixhawk' % os.path.basename(src)

    def revert(self) -> Tuple[bool, str]:
        with self._lock:
            self.draft = self.active.copy()
        return True, 'editor back to the active mapping'

    def delete(self, name: str) -> Tuple[bool, str]:
        name = str(name or '')
        if not NAME_RE.match(name):
            return False, 'no configuration %r' % name
        path = os.path.join(self._saved_dir(), name + '.yaml')
        if not os.path.exists(path):
            return False, 'no configuration %r' % name
        os.unlink(path)
        return True, 'deleted %s' % name

    def saved(self) -> List[Dict[str, Any]]:
        V = self.V
        out = []
        for sub, prefix in (('saved', ''), ('history', 'history/')):
            d = os.path.join(self.dir, sub)
            try:
                files = sorted((f for f in os.listdir(d) if f.endswith('.yaml')), reverse=(sub == 'history'))
            except OSError:
                continue
            for f in files[:30]:
                cfg, _ = V.load(os.path.join(d, f))
                out.append({'name': prefix + f[:-5], 'kind': sub, 'ok': cfg is not None,
                            'saved': cfg.saved if cfg else '', 'applied': (cfg.applied or {}).get('at', '') if cfg else '',
                            'fingerprint': V.fingerprint(cfg) if cfg else '', 'note': cfg.note if cfg else ''})
        return out

    # ================================================================== the page
    def frame(self, ctx: Dict[str, Any]) -> Dict[str, Any]:
        V = self.V
        with self._lock:
            st = self._link()
            d = self.draft
            chancount = int((st.get('rc') or {}).get('chancount') or 0)
            problems = V.validate(d, chancount)
            draft = V.to_dict(d)
            draft['fingerprint'] = V.fingerprint(d)
            draft['problems'] = [{'level': p.level, 'where': p.where, 'text': p.text} for p in problems]
            draft['motor'] = {c: V.MOTOR_OF[c] for c in V.CORNERS}
            draft['dirty'] = V.fingerprint(d) != V.fingerprint(self.active)
            active = {'fingerprint': V.fingerprint(self.active), 'applied': dict(self.active.applied),
                      'src': self.active_src, 'problems': list(self.active_problems),
                      'verified': {c: t.verified for c, t in self.active.thrusters.items()},
                      'outputs': {c: [t.output, bool(t.reversed)] for c, t in self.active.thrusters.items()}}
            px = None
            if self.pixhawk:
                p = self.pixhawk
                cur = V.plan(d, p['values'])
                expected = V.expected_params(d, p['values'])
                rows = []
                for name, (want, why) in sorted(expected.items(), key=lambda kv: _param_order(kv[0])):
                    have = p['values'].get(name)
                    rows.append({'name': name, 'pixhawk': have, 'want': want, 'why': why,
                                 'same': have is not None and abs(have - want) < 1e-3 * max(1, abs(want))})
                px = {'t': p['t'], 'age_s': round(self.clock() - p['mono'], 1), 'mapping': V.to_dict(p['mapping'])['vehicle'],
                      'problems': p['problems'], 'refused': p['refused'], 'rows': rows,
                      'matches_draft': cur.matches, 'matches_active': p['matches_active'], 'notes': cur.notes,
                      'differs': len(cur.writes), 'version': p['version']}
            live = self._live(st, d)
            sol = self.solution()
            frame = {
                't': time.time(), 'link': {k: st.get(k) for k in ('connected', 'transport', 'url', 'error', 'busy', 'hb_age',
                                                                 'armed', 'mode', 'vehicle_type', 'version')},
                'open': self.port is not None, 'closed_why': self.closed_why or self.port_error,
                'texts': (st.get('texts') or [])[-8:],
                'guards': self.guards(ctx), 'draft': draft, 'active': active, 'pixhawk': px, 'live': live,
                'job': dict(self.job), 'spin': _spin_view(self.spin, self.clock()), 'pending': _spin_view(self.pending, self.clock()),
                'answers': [{'tested': o.tested, 'output': o.output, 'seen': o.seen, 'push': o.push,
                             'text': V.observation_text(o)} for o in self.obs.values()],
                'solution': {'lines': sol.lines, 'problems': sol.problems, 'complete': sol.complete,
                             'all_match': sol.all_match,
                             'thrusters': {c: [t.output, bool(t.reversed), sol.direction_known.get(c, False)]
                                           for c, t in sol.thrusters.items()}},
                'detect': dict(self.detect), 'clear_s': max(0.0, round(self.clear_until - self.clock())),
                'limits': dict(self.limits), 'notes': list(self.notes),
                'competition': bool(ctx.get('competition')), 'dir': self.dir,
                'tables': {'corners': list(V.CORNERS), 'corner_text': V.CORNER_TEXT, 'functions': list(V.RC_FUNCTIONS),
                           'titles': V.RC_TITLE, 'ardupilot': V.RC_ARDUPILOT, 'sticks': list(V.STICKS),
                           'factors': {c: list(m[1:]) for c, m in V.OMNIX_MOTORS.items()}},
            }
            if hasattr(self.port, 'hull_view'):
                frame['sim'] = self.port.hull_view()
            return frame

    def _live(self, st: Dict[str, Any], d) -> Dict[str, Any]:
        V = self.V
        rc = st.get('rc') or {}
        servo = st.get('servo') or {}
        vals = rc.get('values') or []
        funcs = {}
        for f in V.RC_FUNCTIONS:
            n = d.rc[f].channel
            pwm = vals[n - 1] if n and n <= len(vals) else None
            item = {'channel': n, 'pwm': pwm}
            if f in V.STICKS:
                cal = d.rc_calibration.get(n) or V.Calibration(1100, 1500, 1900, 30)
                item['value'] = round(V.stick_norm(pwm, cal, d.rc[f].reversed), 3) if pwm else None
            elif f == 'mode':
                item['slot'] = V.mode_slot(pwm)
            else:
                pos = V.switch_position(pwm)
                item['position'] = pos
                item['meaning'] = V.SWITCH_MEANING[f].get(pos, pos)
            funcs[f] = item
        out = {'rc': vals, 'chancount': rc.get('chancount'), 'rc_age': rc.get('age'), 'rssi': rc.get('rssi'),
               'servo': servo.get('values') or [], 'servo_age': servo.get('age'), 'functions': funcs,
               'armed': st.get('armed'), 'mode': st.get('mode')}
        if self.pixhawk and vals and servo.get('values') and st.get('armed') and st.get('mode') == 'MANUAL' and not self.spin:
            want = V.predict_outputs(self.pixhawk['values'], vals, True)
            got = servo['values']
            out['check'] = [{'output': n + 1, 'want': want[n], 'got': got[n],
                             'ok': abs(want[n] - got[n]) <= 15 or (want[n] - 1500) * (got[n] - 1500) > 0}
                            for n in range(16) if want[n]]
        return out


def _bool(v) -> bool:
    if isinstance(v, bool):
        return v
    if isinstance(v, str) and v.lower() in ('true', '1', 'yes', 'on'):
        return True
    if isinstance(v, str) and v.lower() in ('false', '0', 'no', 'off', ''):
        return False
    if isinstance(v, (int, float)):
        return bool(v)
    raise ValueError(v)


def _param_order(name: str):
    m = re.match(r'([A-Z_]+?)(\d+)_(.*)', name)
    if m:
        return (1 if m.group(1) == 'SERVO' else 2, int(m.group(2)), m.group(3))
    return (0, 0, name)


def _spin_view(sp: Optional[Dict[str, Any]], now: float) -> Optional[Dict[str, Any]]:
    if not sp:
        return None
    out = {k: sp.get(k) for k in ('corner', 'motor', 'output', 'reversed', 'pct', 'seconds', 'started', 'moved', 'trim')}
    out['left_s'] = max(0.0, round(sp['end_t'] - now, 1))
    out['peak'] = {str(k): v for k, v in sp.get('peak', {}).items()}
    return out
