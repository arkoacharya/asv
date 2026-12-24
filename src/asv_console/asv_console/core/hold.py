"""Console hold (T-413, C-022): the operator's "Hold here" and "Release" buttons. ROS-free.

The console asks the boat to hold where it is (position, heading or both) the way a mission
task does (D-022): it leases the station_keep features as holder `console` and sends one
HoldPosition goal with use_current. It never sends setpoints or thrust, and the actuator gate
stays the only writer of /mavros/rc/override. Guidance does the holding (margin, heading lock,
re-anchor: asv_guidance README), so a console hold behaves exactly as a mission's hold will.

    runner = ConsoleHold(port)          # port: what the backend gives (HoldPort)
    runner.start(HoldRequest(...))      # returns at once; the worker leases, then sends the goal
    runner.stop('released by the operator')
    runner.tick()                       # from the console loop: the time limit
    runner.status()                     # for the page

Pressing Hold while holding re-anchors: a new goal under the same lease at the boat's position
now (guidance replaces the old goal). The goal ending on its own (time limit, another task's
goal replacing it, guidance failing) releases the lease, so the console never keeps features
running for a hold that no longer exists.

Link loss does not stop a hold: autonomy never depends on the Wi-Fi (console README). A hold
started from the console ends after `max_s` at the latest, so a forgotten one cannot run all
afternoon. The stop that never depends on this console is the RC takeover switch and the
wireless e-stop.
"""
import queue
import threading
import time
from dataclasses import asdict, dataclass
from typing import Any, Callable, Dict, Optional, Tuple

HOLDER = 'console'
IDLE, STARTING, HOLDING, STOPPING, FAILED = 'idle', 'starting', 'holding', 'stopping', 'failed'
MARGIN_MIN, MARGIN_MAX = 0.3, 20.0


class HoldRefused(RuntimeError):
    """The boat said no (feature unavailable, no odometry, action server missing). str() says why."""


@dataclass
class HoldRequest:
    position: bool = True
    heading: bool = True
    margin_m: float = 0.0        # 0 = guidance's hold_margin (1.0 m)
    heading_lock: bool = True    # allow the automatic heading lock once settled (needs heading)
    stiff: bool = False          # Reference.FILTER_STIFF: answer every wave (costs thrust)
    duration_s: float = 0.0      # 0 = until released, never longer than the runner's max_s

    @classmethod
    def parse(cls, a: Dict[str, Any], max_s: float) -> Tuple[Optional['HoldRequest'], str]:
        def flag(k, d):
            v = a.get(k, d)
            if not isinstance(v, bool):
                raise ValueError(f'{k} must be true or false')
            return v
        try:
            pos, hdg = flag('position', True), flag('heading', True)
            lock, stiff = flag('heading_lock', True), flag('stiff', False)
            margin = float(a.get('margin_m', 0.0) or 0.0)
            dur = float(a.get('duration_s', 0.0) or 0.0)
        except (TypeError, ValueError) as e:
            return None, str(e)
        if not (pos or hdg):
            return None, 'hold needs position, heading or both'
        if margin != 0.0 and not MARGIN_MIN <= margin <= MARGIN_MAX:
            return None, f'margin must be {MARGIN_MIN}-{MARGIN_MAX:.0f} m (or 0 for the default)'
        if not 0.0 <= dur <= max_s:
            return None, f'time limit must be 0-{max_s:.0f} s'
        return cls(pos, hdg, margin, lock and hdg, stiff, dur), ''

    def describe(self) -> str:
        what = ' + '.join(w for w, on in (('position', self.position), ('heading', self.heading)) if on)
        bits = [what]
        if self.position:
            bits.append(f'margin {self.margin_m:.1f} m' if self.margin_m else 'default margin')
        if self.heading:
            bits.append('lock ' + ('on' if self.heading_lock else 'off'))
        if self.stiff:
            bits.append('stiff')
        return ', '.join(bits)


class HoldPort:
    """What a backend gives the runner. Blocking calls, made on the runner's worker thread."""

    def acquire(self, holder: str) -> Any:
        """Lease the station_keep features; a handle for release(). Raise HoldRefused."""
        raise NotImplementedError

    def send(self, req: HoldRequest, on_feedback: Callable[[Dict[str, Any]], None],
             on_done: Callable[[str, Dict[str, Any]], None]) -> Any:
        """Send one hold goal at the boat's current pose; a handle for cancel(). on_done(outcome,
        result) once it ends: outcome done | canceled | replaced | aborted. Raise HoldRefused."""
        raise NotImplementedError

    def cancel(self, goal: Any) -> None:
        raise NotImplementedError

    def release(self, lease: Any) -> None:
        raise NotImplementedError


OUTCOME_TEXT = {'done': 'the hold time ended', 'replaced': 'another goal replaced the hold',
                'aborted': 'guidance aborted the hold', 'canceled': 'the hold was cancelled',
                'shutdown': 'guidance shut down'}


class ConsoleHold:

    def __init__(self, port: Optional[HoldPort], max_s: float = 900.0,
                 clock: Callable[[], float] = time.monotonic, log: Optional[Callable[[int, str], None]] = None):
        self.port = port
        self.max_s = float(max_s)
        self.clock = clock
        self.log = log or (lambda level, msg: None)
        self._lock = threading.Lock()
        self.state, self.reason = IDLE, ''
        self.since = time.time()
        self.started = 0.0           # clock() when the current goal was accepted
        self.req: Optional[HoldRequest] = None
        self.feedback: Dict[str, Any] = {}
        self.result: Dict[str, Any] = {}
        self._lease = None
        self._goal = None
        self._sent_gen = -1          # generation of the newest goal sent: its result is the one to show
        self._gen = 0                # bumps on every start/stop: a stale job or callback sees it changed
        self._jobs: 'queue.Queue' = queue.Queue()
        self._worker = threading.Thread(target=self._work, name='console-hold', daemon=True)
        self._worker.start()

    # ------------------------------------------------------------------ requests (any thread)
    @property
    def active(self) -> bool:
        with self._lock:
            return self.state in (STARTING, HOLDING)

    def start(self, req: HoldRequest) -> Tuple[bool, str]:
        if self.port is None:
            return False, 'this backend cannot hold'
        with self._lock:
            if self.state == STOPPING:
                return False, 'still releasing the last hold: try again in a moment'
            if self.state == STARTING:
                return False, 'already starting a hold'
            again = self.state == HOLDING
            self._gen += 1
            self._set(STARTING, ('re-anchoring here: ' if again else 'leasing station_keep: ') + req.describe())
            self.req = req
            self._jobs.put(('start', self._gen, req))
        return True, ('re-anchoring at the boat\'s position now' if again else 'hold requested: ') + (
            '' if again else req.describe())

    def stop(self, why: str = 'released by the operator') -> Tuple[bool, str]:
        with self._lock:
            if self.state in (IDLE, FAILED) and self._lease is None and self._goal is None:
                return False, 'no console hold to release'
            self._gen += 1
            self._set(STOPPING, why)
            self._jobs.put(('stop', self._gen, why))
        return True, why

    def tick(self) -> None:
        """Time limit: the request's, else max_s."""
        with self._lock:
            if self.state != HOLDING or self.req is None:
                return
            limit = self.req.duration_s or self.max_s
            over = self.clock() - self.started >= limit
        if over:
            self.stop(f'time limit reached ({limit:.0f} s)')

    def shutdown(self) -> None:
        self.stop('console shutting down')
        self._jobs.put(None)
        self._worker.join(5.0)

    def status(self) -> Dict[str, Any]:
        with self._lock:
            req = self.req
            limit = (req.duration_s or self.max_s) if req else self.max_s
            elapsed = self.clock() - self.started if self.state == HOLDING else 0.0
            return {'state': self.state, 'reason': self.reason, 'since': self.since, 'holder': HOLDER,
                    'request': asdict(req) if req else None, 'describe': req.describe() if req else '',
                    'elapsed_s': round(elapsed, 1), 'limit_s': limit, 'max_s': self.max_s,
                    'feedback': dict(self.feedback), 'result': dict(self.result), 'can': self.port is not None}

    # ------------------------------------------------------------------ worker
    def _set(self, state: str, reason: str) -> None:
        if state != self.state or reason != self.reason:
            self.state, self.reason, self.since = state, reason, time.time()

    def _work(self) -> None:
        while True:
            job = self._jobs.get()
            if job is None:
                return
            try:
                if job[0] == 'start':
                    self._do_start(job[1], job[2])
                elif job[0] == 'stop':
                    self._do_stop(job[1], job[2])
                elif job[0] == 'ended':
                    self._do_ended(*job[1:])
            except Exception as e:  # noqa: BLE001  the worker must never die
                self._fail(f'{job[0]} failed: {e!r}')

    def _fail(self, why: str) -> None:
        self.log(40, f'hold: {why}')
        self._drop()
        with self._lock:
            self._set(FAILED, why)

    def _drop(self) -> None:
        """Cancel our goal and release our lease (worker thread)."""
        with self._lock:
            goal, lease = self._goal, self._lease
            self._goal = self._lease = None
        if goal is not None:
            self.port.cancel(goal)
        if lease is not None:
            self.port.release(lease)

    def _current(self, gen: int) -> bool:
        with self._lock:
            return gen == self._gen

    def _do_start(self, gen: int, req: HoldRequest) -> None:
        if not self._current(gen):
            return                                    # a stop (or a newer start) came first
        if self._lease is None:
            try:
                lease = self.port.acquire(HOLDER)
            except HoldRefused as e:
                with self._lock:
                    if gen == self._gen:
                        self._set(FAILED, f'refused: {e}')
                self.log(30, f'hold refused: {e}')
                return
            with self._lock:
                self._lease = lease
            if not self._current(gen):
                return                                # stopped while leasing: the stop job releases
        # holding already (re-anchor): guidance replaces the old goal; its on_done carries the old
        # generation and is ignored

        def on_done(outcome: str, result: Dict[str, Any], _gen=gen):
            self._jobs.put(('ended', _gen, outcome, result))

        def on_feedback(fb: Dict[str, Any], _gen=gen):
            with self._lock:
                if _gen == self._gen:
                    self.feedback = fb

        try:
            goal = self.port.send(req, on_feedback, on_done)
        except HoldRefused as e:
            self.log(30, f'hold goal refused: {e}')
            self._drop()
            with self._lock:
                if gen == self._gen:
                    self._set(FAILED, f'refused: {e}')
            return
        with self._lock:
            self._goal, self._sent_gen = goal, gen
            if gen == self._gen:
                self.started = self.clock()
                self.feedback = {}
                self._set(HOLDING, req.describe())
        self.log(20, f'hold: {req.describe()}')

    def _do_stop(self, gen: int, why: str) -> None:
        self._drop()
        with self._lock:
            if gen == self._gen:
                self._set(IDLE, why)
        self.log(20, f'hold released: {why}')

    def _do_ended(self, gen: int, outcome: str, result: Dict[str, Any]) -> None:
        with self._lock:
            if gen == self._sent_gen:                 # the newest goal (also when we cancelled it)
                self.result = dict(result, outcome=outcome)
            mine = gen == self._gen and self.state == HOLDING
            if mine:
                self._goal = None                     # it has ended: nothing to cancel
        if not mine:
            return                                    # an old goal we replaced, or one we cancelled
        self._drop()
        text = OUTCOME_TEXT.get(outcome, outcome)
        with self._lock:
            if gen == self._gen:
                self._set(IDLE if outcome in ('done', 'replaced') else FAILED, text)
        self.log(20 if outcome == 'done' else 30, f'hold ended: {text}')


# ---------------------------------------------------------------------- what the page needs to know
FEATURE_STATES = ('unavailable', 'stopped', 'idle', 'starting', 'active', 'stopping', 'failed')
NEEDED = ('guidance', 'hold_fast', 'localization', 'actuator_gate')   # station_keep and what it needs
DEFAULT_MOTION = ('hold_fast', 'guidance', 'contact_lock', 'pump')


def holder_name(h: str) -> str:
    """'pass_gates#3' -> 'pass_gates'; 'dependency of guidance' -> '' (a feature, not a task)."""
    h = str(h or '')
    if h.startswith('dependency of '):
        return ''
    return h.split('#', 1)[0]


def movers(features: Optional[Dict[str, Any]], motion=DEFAULT_MOTION, ignore=(HOLDER, 'auto_hold')) -> list:
    """Tasks holding a motion feature, other than this console and auto-hold (it yields by itself)."""
    out = set()
    items = (features or {}).get('items') or {}
    for name in motion:
        for h in (items.get(name) or {}).get('holders') or []:
            n = holder_name(h)
            if n and n not in ignore:
                out.add(n)
    return sorted(out)


def motion_features(registry_file: str) -> tuple:
    """Names of the registry's motion features (features.yaml `motion: true`)."""
    try:
        import yaml                                    # noqa: PLC0415
        with open(registry_file, encoding='utf-8') as f:
            feats = (yaml.safe_load(f) or {}).get('features') or {}
        names = tuple(sorted(n for n, d in feats.items() if isinstance(d, dict) and d.get('motion')))
        return names or DEFAULT_MOTION
    except (OSError, ValueError, AttributeError, ImportError):
        return DEFAULT_MOTION


def readiness(odom: Optional[Dict], features: Optional[Dict], control: Optional[Dict], gate: Optional[Dict],
              competition: bool, mission_state: str) -> list:
    """Can a hold from the console move the boat, and where do its commands go: one line each,
    level ok | warn | bad, worded for the operator at the dock."""
    out = []

    def add(i, label, level, why):
        out.append({'id': i, 'label': label, 'level': level, 'why': why})

    if odom:
        add('odom', 'Odometry', 'ok', f'x {odom.get("x", 0):.1f}, y {odom.get("y", 0):.1f} m (odom)')
    else:
        add('odom', 'Odometry', 'bad', 'no /odometry/local: localization is not running (PLAN.md feature 1); '
            'guidance refuses a hold without it')
    profile = (features or {}).get('profile', '')
    if not features:
        add('features', 'Features', 'bad', 'no /system/features: the feature manager is not running')
    else:
        items = features.get('items') or {}
        bad = [(n, items[n]) for n in NEEDED if n in items and items[n].get('state') in ('unavailable', 'failed')]
        missing = [n for n in NEEDED if n not in items]
        if bad:
            n, f = bad[0]
            hint = ''
            if profile == 'boat' and 'below profile' in (f.get('reason') or ''):
                hint = ' (a shadow test runs with profile bench, which allows implemented features)'
            add('features', 'Features', 'bad', f'{n} {f.get("state")}: {f.get("reason") or f.get("status")}{hint}')
        elif missing:
            add('features', 'Features', 'bad', 'not in the registry: ' + ', '.join(missing))
        else:
            g = items.get('guidance') or {}
            add('features', 'Features', 'ok', f'profile {profile}: guidance {g.get("status", "?")}, '
                f'{g.get("state", "?")}' + (f' for {", ".join(g.get("holders") or [])}' if g.get('holders') else ''))
    if profile == 'sim':
        add('output', 'Thrusters', 'ok', 'simulated: the boat simulator takes the commands (profile sim)')
    elif control and control.get('shadow'):
        add('output', 'Thrusters', 'warn', 'SHADOW: the controller computes and logs commands; nothing is sent, '
            'the thrusters stay still')
    elif gate and gate.get('active'):
        add('output', 'Thrusters', 'ok', 'live: the actuator gate sends the commands to the autopilot')
    elif gate:
        add('output', 'Thrusters', 'warn', 'actuator gate not sending: ' + (gate.get('reason') or 'not engaged'))
    else:
        add('output', 'Thrusters', 'warn', 'no actuator gate (T-203): commands reach no thruster '
            '(the controller runs in shadow on the boat until it exists)')
    if competition:
        add('mode', 'Mode', 'bad', 'competition mode: the console starts no hold (the mission decides)')
    elif mission_state in ('RUNNING', 'WAITING_RUN_START'):
        add('mode', 'Mode', 'bad', f'a mission is {mission_state.lower().replace("_", " ")}: abort it first')
    else:
        add('mode', 'Mode', 'ok', 'practice mode: holds are logged in the audit log')
    return out
