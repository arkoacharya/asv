"""The laptop simulator's hold and push (T-413): the boat's own guidance, controller and boat model.

When the workspace's ROS-free cores import (asv_sim, asv_guidance, asv_control: a source
checkout or a sourced workspace), a hold or a push in the laptop simulator runs the same code
as the ROS stack does: `asv_sim.core.closed_loop.Loop` (reference generator + DP controller +
3-DOF boat in wind chop, GUESS hull numbers until T-401), and auto-hold runs the real
`asv_guidance.core.auto_hold` policy. Without the cores, hold and push are refused with the
reason; the rest of the simulator works as before.

The physics starts with the first hold or push and keeps running (the boat drifts in the
simulated current once released) until a mission starts: the simulator's missions move the
boat kinematically, as before.

Telemetry is put in the layouts of ros/convert.py: odom, guidance, control, control.cmd,
auto_hold, features. Events go through app.event like /system/events.
"""
import math
import os
import sys
import threading
import time
from typing import Any, Callable, Dict, Optional, Tuple

from .hold import HOLDER, HoldPort, HoldRefused, HoldRequest

_cores: Dict[str, Any] = {}


def cores() -> Tuple[Optional[Dict[str, Any]], str]:
    """The ROS-free cores, importing them from a sibling source checkout if need be."""
    if _cores:
        return _cores, ''
    try:
        from asv_sim.core.closed_loop import Loop                      # noqa: PLC0415
    except ImportError:
        src = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..'))
        for pkg in ('asv_sim', 'asv_guidance', 'asv_control', 'asv_common'):
            d = os.path.join(src, pkg)
            if os.path.isdir(os.path.join(d, pkg)) and d not in sys.path:
                sys.path.append(d)
    try:
        from asv_guidance.core import auto_hold                          # noqa: PLC0415
        from asv_guidance.core.reference import LOCKED                   # noqa: PLC0415
        from asv_sim.core.boat_model import Sea                          # noqa: PLC0415
        from asv_sim.core.closed_loop import Loop                        # noqa: PLC0415,F811
    except ImportError as e:
        return None, (f'the boat\'s guidance/controller cores are not importable ({e}): run from the '
                      'source tree or a sourced workspace')
    _cores.update(Loop=Loop, Sea=Sea, auto_hold=auto_hold, LOCKED=LOCKED)
    return _cores, ''


SEVERITY = {'hold.left_margin': 2, 'hold.regaining': 2, 'hold.overpowered': 3, 'hold.reanchored': 3}
LOCK_NAMES = {0: 'UNLOCKED', 1: 'LOCKED', 2: 'TURNING'}


class SimDynamics:
    """Owned by SimBackend; every method runs under its lock or from its loop thread."""

    def __init__(self, backend):
        self.b = backend
        self.lock = threading.RLock()
        self.loop = None
        self.t_target = 0.0
        self.goal: Optional[Dict[str, Any]] = None     # the running hold: holder, request, callbacks
        self.leases: Dict[str, int] = {}               # holder -> lease number (as 'holder#n')
        self._seq = 0
        self._next_fb = 0.0
        self.auto_enabled = False                      # laptop simulator: off until switched on
        self.auto_state = ('off', 'auto-hold disabled')
        self.auto_policy = None
        self.auto_goal = None

    # ------------------------------------------------------------------ state
    def available(self) -> Tuple[bool, str]:
        c, why = cores()
        return (c is not None), why

    def mission_running(self) -> bool:
        return self.b.mission.get('state') in ('RUNNING', 'WAITING_RUN_START')

    def ensure(self) -> None:
        if self.loop is None:
            c, why = cores()
            if c is None:
                raise HoldRefused(why)
            b = self.b
            self.loop = c['Loop'](sea=c['Sea'](), start=(b.e, b.n, b.yaw), seed=b.rng.randint(1, 10_000))
            self.t_target = 0.0

    def drop(self, why: str) -> None:
        """A mission takes over the simulated boat: the physics stops, holds end."""
        with self.lock:
            g, self.goal = self.goal, None
            self.loop = None
            self.leases.clear()
            self.auto_goal = None
        if g is not None:
            g['on_done']('aborted', {'message': why})

    # ------------------------------------------------------------------ holds (console port and auto-hold)
    def lease(self, holder: str) -> str:
        with self.lock:
            if self.mission_running():
                raise HoldRefused('a mission is moving the simulated boat')
            self.ensure()
            self._seq += 1
            self.leases[holder] = self._seq
            return f'{holder}#{self._seq}'

    def unlease(self, holder: str) -> None:
        with self.lock:
            self.leases.pop(holder, None)

    def start(self, holder: str, req: HoldRequest, on_feedback: Callable, on_done: Callable) -> Dict[str, Any]:
        with self.lock:
            if holder not in self.leases:
                raise HoldRefused('no lease on guidance')
            self.ensure()
            x, y, psi, *_ = self.loop.boat.odometry()
            self.loop.gen.hold(x, y, psi, wave_filter=1 if req.stiff else 0, heading_lock=req.heading_lock,
                               hold_position=req.position, hold_heading=req.heading, margin=req.margin_m)
            old = self.goal
            g = {'holder': holder, 'req': req, 'on_feedback': on_feedback, 'on_done': on_done,
                 't0': self.loop.t, 'n': 0, 'e2': 0.0, 'h2': 0.0, 'locked': 0.0}
            self.goal = g
        what = ' and '.join(w for w, on in ((f'position ({x:.2f}, {y:.2f})', req.position),
                                            (f'heading {(90 - math.degrees(psi)) % 360:.0f} deg compass (yaw {math.degrees(psi):.1f} ENU)', req.heading)) if on)
        self.b.app.event('/guidance/reference_generator', 'guidance.hold', 1, 'hold ' + what, task=holder)
        if old is not None:
            old['on_done']('replaced', self._result(old))
        return g

    def cancel(self, g: Dict[str, Any], outcome: str = 'canceled') -> None:
        with self.lock:
            if self.goal is not g:
                return
            self.goal = None
            if self.loop is not None:
                self.loop.gen.stop()
        g['on_done'](outcome, self._result(g))
        self.b.app.event('/guidance/reference_generator', 'guidance.goal_' + outcome, 1, f'{g["holder"]}: {outcome}',
                         task=g['holder'])

    def _result(self, g: Dict[str, Any]) -> Dict[str, Any]:
        n = max(1, g['n'])
        st = self.loop.st if self.loop is not None else None
        return {'position_rms': round(math.sqrt(g['e2'] / n), 3), 'heading_rms_deg': round(math.degrees(math.sqrt(g['h2'] / n)), 2),
                'time_locked_s': round(g['locked'], 1),
                'max_excursion': round(st.max_excursion, 2) if st else None,
                'time_outside_s': round(st.time_outside, 1) if st else None, 'excursions': st.excursions if st else 0}

    def push(self, fx: float, fy: float, mz: float, seconds: float) -> None:
        with self.lock:
            if self.mission_running():
                raise HoldRefused('a mission is running: the simulator moves the boat kinematically during missions')
            self.ensure()
            self.loop.boat.push(fx, fy, mz, seconds)
        self.b.app.event('/sim/boat', 'sim.push', 1, f'push {fx:.0f}, {fy:.0f} N, {mz:.1f} N m for {seconds:.1f} s')

    # ------------------------------------------------------------------ the loop (simulator thread)
    def step(self, dt: float) -> bool:
        """Advance the physics; True when it moved the boat (the kinematic model must not)."""
        with self.lock:
            if self.loop is None:
                return False
            loop = self.loop
            self.t_target += dt
            events = []
            while loop.t + loop.DT_P / 2 < self.t_target:
                if loop.step():
                    events.extend(loop.st.events)
                    self._account(loop)
            b = self.b
            x, y, psi, u, v, r = loop.boat.odometry()
            b.e, b.n, b.yaw, b.u, b.r = x, y, psi, math.hypot(u, v), r
            g = self.goal
            ended = None
            if g is not None:
                limit = g['req'].duration_s
                if limit and loop.t - g['t0'] >= limit:
                    ended = g
                elif loop.t >= self._next_fb:
                    self._next_fb = loop.t + 0.2
                    st = loop.st
                    if st is not None:
                        g['on_feedback']({'position_error': round(st.position_error, 3),
                                          'heading_error_deg': round(math.degrees(st.heading_error), 1),
                                          'locked': st.lock == self._c('LOCKED'), 'elapsed_s': round(loop.t - g['t0'], 1),
                                          'inside': st.inside_margin, 'overpowered': st.overpowered})
        for kind, msg in events:
            task = g['holder'] if g else ''
            self.b.app.event('/guidance/reference_generator', kind, SEVERITY.get(kind, 1), msg, task=task)
        if ended is not None:
            self.cancel(ended, 'done')
        return True

    def _c(self, name):
        return _cores.get(name)

    def _account(self, loop) -> None:
        g, st = self.goal, loop.st
        if g is None or st is None or st.mode != 'HOLD':
            return
        g['n'] += 1
        g['e2'] += st.position_error ** 2
        g['h2'] += st.heading_error ** 2
        if st.lock == self._c('LOCKED'):
            g['locked'] += loop.DT_C

    # ------------------------------------------------------------------ auto-hold (real policy)
    def auto_set(self, on: bool) -> Tuple[bool, str]:
        c, why = cores()
        if c is None:
            return False, why
        self.auto_enabled = bool(on)
        msg = f'auto-hold {"enabled" if on else "disabled"}'
        self.b.app.event('/guidance/auto_hold', 'auto_hold.' + ('enabled' if on else 'disabled'), 1, msg)
        return True, msg

    def auto_tick(self) -> None:
        """5 Hz, from the simulator thread: the policy decides, this acts at once (no ROS here)."""
        c = _cores
        if not c:
            return
        ah = c['auto_hold']
        if self.auto_policy is None:
            self.auto_policy = ah.AutoHoldPolicy(ah.AutoHoldConfig(enabled=False))
        with self.lock:
            others = [f'{h}#{n}' for h, n in self.leases.items() if h != ah.HOLDER]
            if self.mission_running():
                others.append('mission')
            have = ah.HOLDER in self.leases
            active = self.auto_goal is not None and self.goal is self.auto_goal
            foreign = self.goal is not None and not active
        d = self.auto_policy.step(ah.Inputs(t=time.monotonic(), enabled=self.auto_enabled, engaged=True, others=others,
                                            odom_ok=True, have_lease=have, goal_active=active, foreign_goal=foreign))
        try:
            if d.action == ah.ACQUIRE:
                self.lease(ah.HOLDER)
                d.action = ah.SEND_GOAL
            if d.action == ah.SEND_GOAL:
                self.auto_goal = self.start(ah.HOLDER, HoldRequest(True, True, 0.0, True, False, 0.0),
                                            lambda fb: None, lambda outcome, res: None)
            elif d.action == ah.RELEASE:
                g = self.auto_goal
                self.auto_goal = None
                if g is not None:
                    self.cancel(g)
                self.unlease(ah.HOLDER)
        except HoldRefused as e:
            self.auto_policy.refused(time.monotonic(), str(e))
        if d.changed:
            self.b.app.event('/guidance/auto_hold', 'auto_hold.' + d.state, 2 if d.state == 'blocked' else 1, d.reason)
        self.auto_state = (d.state, d.reason)

    # ------------------------------------------------------------------ telemetry (simulator thread, 10 Hz)
    def publish(self, put) -> None:
        with self.lock:
            loop = self.loop
            holders = {h: f'{h}#{n}' for h, n in self.leases.items()}
            g = self.goal
            st, out = (loop.st, loop.out) if loop is not None else (None, None)
            pose = loop.boat.odometry() if loop is not None else None
        b = self.b
        if pose is not None:
            x, y, psi, u, v, r = pose
        else:
            x, y, psi, u, v, r = b.e, b.n, b.yaw, b.u, 0.0, b.r
        put('odom', {'x': round(x, 3), 'y': round(y, 3), 'yaw': round(psi, 4), 'u': round(u, 3), 'v': round(v, 3),
                     'r': round(r, 4), 'frame': 'odom', 'e': round(x, 3), 'n': round(y, 3),
                     'yaw_deg': round((90.0 - math.degrees(psi)) % 360.0, 1)})
        active = g is not None and st is not None and st.mode == 'HOLD'
        if st is not None:
            tgt = st.target or (x, y, psi)
            put('guidance', {'mode': st.mode, 'goal_id': g['holder'] if g else '', 'lock': LOCK_NAMES.get(st.lock, '?'),
                             'lock_heading': round(st.lock_heading, 4), 'lock_reason': st.lock_reason,
                             'position_error': round(st.position_error, 3),
                             'heading_error_deg': round(math.degrees(st.heading_error), 1),
                             'margin': round(st.margin, 2), 'inside': st.inside_margin, 'overpowered': st.overpowered,
                             'max_excursion': round(st.max_excursion, 2), 'excursions': st.excursions,
                             'time_outside': round(st.time_outside, 1),
                             'target': {'x': round(float(tgt[0]), 3), 'y': round(float(tgt[1]), 3), 'yaw': round(float(tgt[2]), 4)},
                             'hold_position': st.hold_position, 'hold_heading': st.hold_heading,
                             'segment': 0, 'remaining': 0.0, 'cross_track': 0.0, 'speed_ref': 0.0})
        if active and out is not None:
            put('control', {'mode': 'HOLD', 'source': 'guidance', 'position_error': round(out.position_error, 3),
                            'heading_error_deg': round(math.degrees(out.heading_error), 1),
                            'disturbance': [round(out.disturbance[0], 1), round(out.disturbance[1], 1),
                                            round(out.disturbance[2], 2)],
                            'thrust_used': round(out.thrust_used, 3), 'saturated': bool(out.saturated), 'stale': False,
                            'locked': bool(out.heading_locked), 'wave_filter': 'STIFF' if g['req'].stiff else 'SMOOTH',
                            'shadow': False})
            put('control.cmd', {'surge': round(out.surge, 3), 'sway': round(out.sway, 3), 'yaw': round(out.yaw, 3),
                                'wrench': [round(out.wrench[0], 1), round(out.wrench[1], 1), round(out.wrench[2], 2)],
                                'saturated': bool(out.saturated), 'shadow': False, 'source': '/control/dp_controller'})
        ok = bool(_cores)
        why = '' if ok else (cores()[1])
        gd = {'id': 'T-407', 'state': ('active' if 'console' in holders or 'auto_hold' in holders else 'idle') if ok else 'unavailable',
              'status': 'sim-verified', 'reason': why, 'holders': sorted(holders.values()), 'health': 0}
        items = {'guidance': gd,
                 'hold_fast': dict(gd, id='F-01', holders=['dependency of guidance'] if holders else []),
                 'localization': {'id': 'T-301', 'state': 'active', 'status': 'sim', 'reason': 'simulated', 'holders': ['boot'], 'health': 0},
                 'actuator_gate': {'id': 'T-203', 'state': 'active', 'status': 'sim', 'reason': 'simulated', 'holders': ['boot'], 'health': 0},
                 'auto_hold': {'id': 'T-412', 'state': 'active' if ok else 'unavailable', 'status': 'sim-verified',
                               'reason': why, 'holders': ['boot'], 'health': 0}}
        put('features', {'profile': 'sim', 'items': items})
        if ok:
            state, reason = self.auto_state
            put('auto_hold', {'enabled': self.auto_enabled, 'engaged': True, 'state': state, 'reason': reason,
                              'holding': state == 'holding',
                              'yielded_to': [v for k, v in holders.items() if k != 'auto_hold']})


class SimHoldPort(HoldPort):
    """The console hold against the laptop simulator."""

    def __init__(self, dyn: SimDynamics):
        self.d = dyn

    def acquire(self, holder: str):
        return self.d.lease(holder)

    def send(self, req: HoldRequest, on_feedback, on_done):
        return self.d.start(HOLDER, req, on_feedback, on_done)

    def cancel(self, goal) -> None:
        self.d.cancel(goal)

    def release(self, lease) -> None:
        self.d.unlease(str(lease).split('#', 1)[0])
